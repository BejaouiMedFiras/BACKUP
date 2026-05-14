#!/usr/bin/env python3
"""
diff_drive_controller.py  —  v17.4  FINE-TUNED (backward trim 0.85, forward PID increased)
"""

import math, time, threading, sys, select, tty, termios, re
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist
from dynamixel_interfaces.msg import DynamixelCommand, DynamixelState
from std_srvs.srv import SetBool, Empty


# ============================================================================
# PHYSICAL PARAMETERS
# ============================================================================
WHEEL_RADIUS = 0.0325
WHEEL_BASE   = 0.20
MAX_EFFECTIVE_RPM = 280.0
RPM_TO_MPS   = (2 * math.pi * WHEEL_RADIUS) / 60.0
LEFT_SERVO_ID  = 1
RIGHT_SERVO_ID = 2

# Forward PID gains (increased for stronger correction)
KP_FORWARD = 6.0
KI_FORWARD = 2.5
KD_FORWARD = 0.1
PID_CLAMP = 150.0

# Backward static trim – reduce left side to compensate right drift
BACKWARD_LEFT_TRIM = 0.7   # start 0.9 → 0.85 → 0.8 if still drifts right

# Timing
CONTROL_HZ  = 20.0
DIAG_HZ     =  1.0
TIMEOUT_S   = 10.0
PROFILE_ACCEL_RPM_S2 = 800.0

# Pivot duration
PIVOT_90_DURATION_S = 0.90

TURN_PROFILES = {'a': 620.0, 'b': 620.0, 'c': 620.0, 'd': 310.0, 'e': 150.0}
DEFAULT_PROFILE = 'e'
_PROFILE_MAP = {1: 'a', 2: 'b', 3: 'c', 4: 'd', 5: 'e'}

# ============================================================================
# HELPERS
# ============================================================================
def mps_to_rpm(v):
    return v / RPM_TO_MPS

def _clamp(v, lo, hi):
    return max(lo, min(hi, v))

# ============================================================================
# SIMPLE PID
# ============================================================================
class SimplePID:
    def __init__(self, kp, ki, kd, clamp):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.clamp = clamp
        self.integral = 0.0
        self.prev_error = 0.0
        self.last_time = None

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0
        self.last_time = None

    def update(self, error, dt):
        if dt <= 0:
            return 0.0
        self.integral += error * dt
        self.integral = _clamp(self.integral, -self.clamp, self.clamp)
        derivative = (error - self.prev_error) / dt if self.last_time is not None else 0.0
        self.prev_error = error
        self.last_time = time.time()
        out = self.kp * error + self.ki * self.integral + self.kd * derivative
        return _clamp(out, -self.clamp, self.clamp)

# ============================================================================
# DYNAMIXEL COMMANDS
# ============================================================================
def _vcmd(sid, rpm_a, rpm_b):
    c = DynamixelCommand()
    c.servo_id = sid
    c.operating_mode = -1
    c.torque_enable = -1
    c.goal_velocity = float(rpm_a)
    c.goal_velocity_b = float(rpm_b)
    c.goal_position = float('nan')
    c.goal_current = float('nan')
    c.goal_pwm = float('nan')
    c.profile_velocity = float('nan')
    c.profile_acceleration = float('nan')
    return c

def _icmd(sid):
    c = DynamixelCommand()
    c.servo_id = sid
    c.operating_mode = 1
    c.torque_enable = 0
    c.goal_velocity = 0.0
    c.goal_velocity_b = 0.0
    c.goal_position = float('nan')
    c.goal_current = float('nan')
    c.goal_pwm = float('nan')
    c.profile_velocity = float('nan')
    c.profile_acceleration = float(PROFILE_ACCEL_RPM_S2)
    return c

# ============================================================================
# TELEOP KEYBOARD (optional)
# ============================================================================
_HELP = """
╔══════════════════════════════════════════════════════════════════════╗
║   TÉLÉOP v17.4  —  FORWARD PID + BACKWARD STATIC TRIM (0.85)       ║
╚══════════════════════════════════════════════════════════════════════╝
"""
def _gkey(settings):
    tty.setraw(sys.stdin.fileno())
    r, _, _ = select.select([sys.stdin], [], [], 0.1)
    k = sys.stdin.read(1) if r else ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return k

class TeleopKeyboard(Node):
    def __init__(self):
        super().__init__('teleop_keyboard')
        self.pub = self.create_publisher(Twist, '/cmd_vel_teleop', 10)
        self._lin = 0.50
        self._prof = DEFAULT_PROFILE
        print(_HELP)

    def run(self):
        settings = termios.tcgetattr(sys.stdin)
        try:
            while rclpy.ok():
                k = _gkey(settings)
                if not k:
                    continue
                if k == 'k':
                    self._tx(0.0, 0.0); print('STOP')
                elif k == 'i':
                    self._tx(-self._lin, 0.0)
                    print(f'AVANCE {self._lin:.2f}m/s (PID)')
                elif k == ',':
                    self._tx(self._lin, 0.0)
                    print(f'RECULE {self._lin:.2f}m/s (trim={BACKWARD_LEFT_TRIM})')
                elif k == 'j':
                    self._tx(0.0, 1.0); time.sleep(PIVOT_90_DURATION_S); self._tx(0.0,0.0)
                elif k == 'l':
                    self._tx(0.0, -1.0); time.sleep(PIVOT_90_DURATION_S); self._tx(0.0,0.0)
                elif k == '+':
                    self._lin = _clamp(self._lin + 0.05, 0.05, 1.50)
                elif k == '-':
                    self._lin = _clamp(self._lin - 0.05, 0.05, 1.50)
                elif k == '\x03':
                    break
        finally:
            self._tx(0.0, 0.0)
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    def _tx(self, lin, ang):
        tw = Twist(); tw.linear.x = lin; tw.angular.z = ang; self.pub.publish(tw)

# ============================================================================
# MAIN CONTROLLER
# ============================================================================
class DiffDriveController(Node):
    def __init__(self):
        super().__init__('diff_drive_controller')
        self._sp_fl = self._sp_rl = 0.0
        self._sp_fr = self._sp_rr = 0.0
        self._meas_fl = self._meas_rl = 0.0
        self._meas_fr = self._meas_rr = 0.0
        self._cmd_fl = self._cmd_rl = 0.0
        self._cmd_fr = self._cmd_rr = 0.0
        self._lbl = 'ATTENTE'
        self._lock = threading.Lock()
        self._initialized = False
        self._running = False
        self._last_t = self.get_clock().now()
        self._t0 = time.monotonic()
        self._st_l = 0.0
        self._st_r = 0.0
        self._is_pivot = False
        self._pivot_active = False
        self._pivot_end_time = 0.0
        self._forward_active = False

        self._forward_pid = SimplePID(KP_FORWARD, KI_FORWARD, KD_FORWARD, PID_CLAMP)

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub_l = self.create_publisher(DynamixelCommand, f'/servo{LEFT_SERVO_ID}/command', 10)
        self.pub_r = self.create_publisher(DynamixelCommand, f'/servo{RIGHT_SERVO_ID}/command', 10)
        self.tor_l = self.create_client(SetBool, f'/servo{LEFT_SERVO_ID}/set_torque')
        self.tor_r = self.create_client(SetBool, f'/servo{RIGHT_SERVO_ID}/set_torque')
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)
        self.create_subscription(Twist, '/cmd_vel_teleop', self._on_cmd, 10)
        self.create_subscription(DynamixelState, f'/servo{LEFT_SERVO_ID}/state', self._on_st_l, qos)
        self.create_subscription(DynamixelState, f'/servo{RIGHT_SERVO_ID}/state', self._on_st_r, qos)
        self.create_service(Empty, '/reset_pid', self._on_reset)

        self.create_timer(1.0, self._init_motors)
        self.create_timer(0.1, self._watchdog)
        self.create_timer(1.0 / CONTROL_HZ, self._control_loop)
        self.create_timer(1.0 / DIAG_HZ, self._print_diag)

        print('\033[1m\033[36m'
              '╔══════════════════════════════════════════════════════════════════╗\n'
              '║  diff_drive v17.4  —  FINE-TUNED                                 ║\n'
              '║  Forward PID: Kp={:.1f} Ki={:.1f} Kd={:.1f} clamp={:.0f}          ║\n'
              '║  Backward left trim = {:.2f}                                      ║\n'
              '╚══════════════════════════════════════════════════════════════════╝\033[0m'
              .format(KP_FORWARD, KI_FORWARD, KD_FORWARD, PID_CLAMP, BACKWARD_LEFT_TRIM))

    def _on_reset(self, req, res):
        self._forward_pid.reset()
        return res

    def _on_st_l(self, msg):
        with self._lock:
            self._meas_fl = msg.present_velocity
            self._meas_rl = msg.present_velocity_b
            self._st_l = time.monotonic()

    def _on_st_r(self, msg):
        with self._lock:
            self._meas_fr = msg.present_velocity
            self._meas_rr = msg.present_velocity_b
            self._st_r = time.monotonic()

    def _on_cmd(self, msg: Twist):
        if not self._initialized:
            return
        self._last_t = self.get_clock().now()

        v = -msg.linear.x
        w = msg.angular.z
        self._cmd_v = v   # store for later if needed
        if abs(v) < 0.01 and abs(w) < 0.01:
            with self._lock:
                self._sp_fl = self._sp_rl = 0.0
                self._sp_fr = self._sp_rr = 0.0
                self._pivot_active = False
                self._is_pivot = False
                self._lbl = 'STOP'
            self._forward_pid.reset()
            return

        # Pivot
        if 0.5 <= abs(w) <= 5.5 and abs(v) < 0.05:
            idx = int(round(abs(w)))
            prof_key = _PROFILE_MAP.get(idx, DEFAULT_PROFILE)
            rpm_ext = TURN_PROFILES[prof_key]
            if w > 0:
                sp_fl = sp_rl = +rpm_ext
                sp_fr = sp_rr = +rpm_ext
                label = f'GAUCHE [{prof_key.upper()}] ±{rpm_ext:.0f}rpm'
            else:
                sp_fl = sp_rl = -rpm_ext
                sp_fr = sp_rr = -rpm_ext
                label = f'DROIT [{prof_key.upper()}] ±{rpm_ext:.0f}rpm'
            with self._lock:
                self._sp_fl, self._sp_rl = sp_fl, sp_rl
                self._sp_fr, self._sp_rr = sp_fr, sp_rr
                self._lbl = label
                self._is_pivot = True
                self._pivot_active = True
                self._pivot_end_time = time.monotonic() + PIVOT_90_DURATION_S
            self._forward_pid.reset()
            return

        # Straight line
        v_left = v - w * WHEEL_BASE / 2.0
        v_right = v + w * WHEEL_BASE / 2.0
        rpm_left = _clamp(mps_to_rpm(v_left), -MAX_EFFECTIVE_RPM, MAX_EFFECTIVE_RPM)
        rpm_right = _clamp(mps_to_rpm(v_right), -MAX_EFFECTIVE_RPM, MAX_EFFECTIVE_RPM)

        base_fl = base_rl = -rpm_left
        base_fr = base_rr = +rpm_right

        if v > 0:   # Forward
            with self._lock:
                self._sp_fl, self._sp_rl = base_fl, base_rl
                self._sp_fr, self._sp_rr = base_fr, base_rr
                self._pivot_active = False
                self._is_pivot = False
                self._lbl = f'AVANCE (PID) v={v:.3f}m/s  S1={base_fl:+.0f}  S2={base_fr:+.0f}rpm'
                self._forward_active = True
        else:       # Backward (v < 0)
            trimmed_fl = base_fl * BACKWARD_LEFT_TRIM
            trimmed_rl = base_rl * BACKWARD_LEFT_TRIM
            with self._lock:
                self._sp_fl, self._sp_rl = trimmed_fl, trimmed_rl
                self._sp_fr, self._sp_rr = base_fr, base_rr
                self._pivot_active = False
                self._is_pivot = False
                self._lbl = f'RECULE (trim) v={abs(v):.3f}m/s  S1={trimmed_fl:+.0f}  S2={base_fr:+.0f}rpm'
                self._forward_active = False

        if not self._running:
            self._set_torque(True)
            self._running = True

    def _control_loop(self):
        if not self._initialized or not self._running:
            return
        dt = 1.0 / CONTROL_HZ

        with self._lock:
            if self._pivot_active and time.monotonic() >= self._pivot_end_time:
                self._sp_fl = self._sp_rl = 0.0
                self._sp_fr = self._sp_rr = 0.0
                self._pivot_active = False
                self._is_pivot = False
                self._lbl = 'PIVOT TERMINÉ → STOP'
                self.get_logger().info('Pivot terminé')

        with self._lock:
            if self._is_pivot or not self._forward_active:
                # Open-loop for backward or pivot
                cmd_fl, cmd_rl = self._sp_fl, self._sp_rl
                cmd_fr, cmd_rr = self._sp_fr, self._sp_rr
                self.pub_l.publish(_vcmd(LEFT_SERVO_ID, cmd_fl, cmd_rl))
                self.pub_r.publish(_vcmd(RIGHT_SERVO_ID, cmd_fr, cmd_rr))
                return

            # Forward with PID
            base_fl = self._sp_fl
            base_rl = self._sp_rl
            base_fr = self._sp_fr
            base_rr = self._sp_rr
            m_fl, m_rl = self._meas_fl, self._meas_rl
            m_fr, m_rr = self._meas_fr, self._meas_rr

        left_phys = -(m_fl + m_rl) / 2.0
        right_phys = (m_fr + m_rr) / 2.0
        error = left_phys - right_phys

        correction = self._forward_pid.update(error, dt)

        cmd_fr = _clamp(base_fr + correction, -MAX_EFFECTIVE_RPM, MAX_EFFECTIVE_RPM)
        cmd_rr = _clamp(base_rr + correction, -MAX_EFFECTIVE_RPM, MAX_EFFECTIVE_RPM)
        cmd_fl = base_fl
        cmd_rl = base_rl

        with self._lock:
            self._cmd_fl, self._cmd_rl = cmd_fl, cmd_rl
            self._cmd_fr, self._cmd_rr = cmd_fr, cmd_rr
            self._cross_corr = correction

        self.pub_l.publish(_vcmd(LEFT_SERVO_ID, cmd_fl, cmd_rl))
        self.pub_r.publish(_vcmd(RIGHT_SERVO_ID, cmd_fr, cmd_rr))

    def _init_motors(self):
        if self._initialized:
            return
        if not (self.tor_l.wait_for_service(0.05) and self.tor_r.wait_for_service(0.05)):
            return
        for sid, pub in [(LEFT_SERVO_ID, self.pub_l), (RIGHT_SERVO_ID, self.pub_r)]:
            pub.publish(_icmd(sid))
        time.sleep(0.4)
        self._set_torque(True)
        self._initialized = True
        self._running = True
        self.get_logger().info('Moteurs initialisés v17.4')

    def _set_torque(self, en: bool):
        for c in (self.tor_l, self.tor_r):
            req = SetBool.Request()
            req.data = en
            c.call_async(req)
        if not en:
            self._forward_pid.reset()

    def _watchdog(self):
        if not self._initialized:
            return
        elapsed = (self.get_clock().now() - self._last_t).nanoseconds / 1e9
        if elapsed > TIMEOUT_S and self._running:
            with self._lock:
                self._sp_fl = self._sp_rl = 0.0
                self._sp_fr = self._sp_rr = 0.0
                self._pivot_active = False
                self._is_pivot = False
                self._lbl = 'WATCHDOG — STOP'
            self.pub_l.publish(_vcmd(LEFT_SERVO_ID, 0.0, 0.0))
            self.pub_r.publish(_vcmd(RIGHT_SERVO_ID, 0.0, 0.0))
            self._set_torque(False)
            self._running = False

    def _print_diag(self):
        now = time.monotonic()
        t = now - self._t0
        with self._lock:
            sp_fl, sp_rl = self._sp_fl, self._sp_rl
            sp_fr, sp_rr = self._sp_fr, self._sp_rr
            m_fl, m_rl = self._meas_fl, self._meas_rl
            m_fr, m_rr = self._meas_fr, self._meas_rr
            cmd_fl, cmd_rl = self._cmd_fl, self._cmd_rl
            cmd_fr, cmd_rr = self._cmd_fr, self._cmd_rr
            lbl = self._lbl
            corr = getattr(self, '_cross_corr', 0.0)

        print(f'\n[{time.strftime("%H:%M:%S")}] v17.4  t={t:6.2f}s  {lbl}')
        print(f'Left  (S1): SP FL={sp_fl:+6.1f} RL={sp_rl:+6.1f} | meas {m_fl:+6.1f} {m_rl:+6.1f} | cmd {cmd_fl:+6.1f} {cmd_rl:+6.1f}')
        print(f'Right (S2): SP FR={sp_fr:+6.1f} RR={sp_rr:+6.1f} | meas {m_fr:+6.1f} {m_rr:+6.1f} | cmd {cmd_fr:+6.1f} {cmd_rr:+6.1f}')
        print(f'Forward PID correction: {corr:+6.1f} rpm  |  Backward left trim = {BACKWARD_LEFT_TRIM}')
        print('-' * 70)

    def destroy_node(self):
        try:
            self.pub_l.publish(_vcmd(LEFT_SERVO_ID, 0.0, 0.0))
            self.pub_r.publish(_vcmd(RIGHT_SERVO_ID, 0.0, 0.0))
            self._set_torque(False)
        except Exception:
            pass
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    if '--teleop' in (args or sys.argv):
        node = TeleopKeyboard()
        node.run()
        node.destroy_node()
        rclpy.shutdown()
        return
    node = DiffDriveController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '_main_':
    main()
