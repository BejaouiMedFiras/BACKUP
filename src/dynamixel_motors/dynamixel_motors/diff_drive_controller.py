"""
diff_drive_controller.py  —  v10.0
4-MOTOR  CROSS-COUPLED PID  (permanent drift fix)

═══════════════════════════════════════════════════════════════════════════
WHY ALL PREVIOUS FIXES FAILED
─────────────────────────────
v9.x tried to fix drift by scaling either the setpoint or the final cmd.
Both approaches fail for the same reason:

  The PID loop FIGHTS the scale.

  • Scale on setpoint  → PID compensates by increasing its output → no effect
  • Scale on cmd-out   → PID sees an error, increases integrator to undo it
                       → scale effect is partially or fully cancelled

  Additionally, FR/RR scale=0.88 only worked forward because the hardware
  asymmetry (right wheels physically faster) happened to be ~12% forward.
  Going backward the asymmetry is different (different friction/back-EMF
  regime), so a fixed scalar cannot work in both directions simultaneously.

═══════════════════════════════════════════════════════════════════════════
THE FIX  —  CROSS-COUPLED (MASTER/SLAVE) PID
─────────────────────────────────────────────
In straight-line mode the robot MUST keep left and right at the same speed.
We enforce this directly:

  1. Each side has its own PID tracking its own setpoint (normal).
  2. A CROSS-COUPLING PID watches the speed error between left and right:
         cross_err = meas_left_avg - meas_right_avg
     (positive → left is faster, right is lagging)
  3. The cross correction is ADDED to the right command and SUBTRACTED
     from the left command:
         cmd_FL -= cross_corr / 2
         cmd_RL -= cross_corr / 2
         cmd_FR += cross_corr / 2
         cmd_RR += cross_corr / 2

This works regardless of direction (forward/backward) and regardless of
whether the individual PIDs are saturated, because it acts on the
instantaneous speed measurements, not on setpoints or scaled outputs.

Pivot mode: cross-coupling disabled (wheels deliberately run at same cmd
in opposite physical directions — coupling would fight the turn).

═══════════════════════════════════════════════════════════════════════════
PARAMETERS TO TUNE (if needed)
───────────────────────────────
  Kp_x / Ki_x / Kd_x  : cross-coupling PID gains (start conservative)
  CROSS_CLAMP          : max correction in RPM (prevents over-correction)

  If robot still drifts slightly:
    → Increase Kp_x (e.g. 0.5 → 1.0)
    → Check that feedback (meas_fl, meas_fr) is not stale

  If robot oscillates / wiggles while going straight:
    → Decrease Kp_x or Kd_x
    → Decrease CROSS_CLAMP

  MOTOR_SCALE is kept but reset to 1.0 for all motors — the cross-coupler
  replaces it. You can re-enable it as a coarse one-time trim if needed.

═══════════════════════════════════════════════════════════════════════════
PHYSICAL CONVENTION (unchanged)
────────────────────────────────
  Avancer   → S1(gauche) négatif, S2(droite) positif
  Reculer   → S1(gauche) positif, S2(droite) négatif
  Pivot G   → S1 positif (recule), S2 positif (avance)
  Pivot D   → S1 négatif (avance), S2 négatif (recule)
"""

import math, time, threading, sys, select, tty, termios, re
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist
from dynamixel_interfaces.msg import DynamixelCommand, DynamixelState
from std_srvs.srv import SetBool, Empty


# ════════════════════════════════════════════════════════════════════════════
# PHYSICAL PARAMETERS
# ════════════════════════════════════════════════════════════════════════════
WHEEL_RADIUS = 0.0325
WHEEL_BASE   = 0.20
MAX_RPM      = 620.0
RPM_TO_MPS   = (2 * math.pi * WHEEL_RADIUS) / 60.0
FF_MIN       = 52.0
LEFT_SERVO_ID  = 1
RIGHT_SERVO_ID = 2

# ── Per-wheel PID ────────────────────────────────────────────────────────
Kp = 1.8;  Ki = 2.5;  Kd = 0.025
PID_CLAMP   = 120.0
INTEG_CLAMP =  60.0

# ── Cross-coupling PID  (left-right synchronisation) ─────────────────────
# Tunes how aggressively the controller equalises left vs right wheel speed.
# Start with these values; increase Kp_x if drift persists.
Kp_x = 0.6
Ki_x = 0.3
Kd_x = 0.01
CROSS_CLAMP  = 80.0   # RPM — max correction injected per side

# ── Timing ───────────────────────────────────────────────────────────────
CONTROL_HZ  = 20.0
DIAG_HZ     =  1.0
TIMEOUT_S   = 10.0
PROFILE_ACCEL_RPM_S2 = 800.0

# ── MOTOR_SCALE — all 1.0; cross-coupler replaces scalar correction ───────
# You CAN set FR/RR < 1.0 as a coarse first-order trim on top of the
# cross-coupler, but it is not needed and not recommended.
MOTOR_SCALE = {
    'FL': 1.00,
    'RL': 1.00,
    'FR': 1.00,
    'RR': 1.00,
}

# ── Pivot duration ────────────────────────────────────────────────────────
# Calibration: new_dur = old_dur × (90 / measured_angle_degrees)
PIVOT_90_DURATION_S = 0.90

# ════════════════════════════════════════════════════════════════════════════
# TURN PROFILES
# ════════════════════════════════════════════════════════════════════════════
TURN_PROFILES = {
    'a': 620.0,
    'b': 620.0,
    'c': 620.0,
    'd': 310.0,
    'e': 150.0,
}
DEFAULT_PROFILE = 'e'
_PROFILE_MAP    = {1: 'a', 2: 'b', 3: 'c', 4: 'd', 5: 'e'}


# ════════════════════════════════════════════════════════════════════════════
# HELPERS
# ════════════════════════════════════════════════════════════════════════════
def mps_to_rpm(v):
    return v / RPM_TO_MPS

def _clamp(v, lo, hi):
    return max(lo, min(hi, v))

def _ff(rpm):
    if 0.0 < abs(rpm) < FF_MIN:
        return math.copysign(FF_MIN, rpm)
    return rpm


# ════════════════════════════════════════════════════════════════════════════
# PER-WHEEL PID
# ════════════════════════════════════════════════════════════════════════════
class WheelPID:
    def __init__(self, name: str):
        self.name     = name
        self.integ    = 0.0
        self.deriv    = 0.0
        self._prev    = None
        self.last_err = 0.0

    def reset(self):
        self.integ = 0.0; self.deriv = 0.0
        self._prev = None; self.last_err = 0.0

    def update(self, sp: float, meas: float, dt: float) -> float:
        if dt <= 0:
            return 0.0
        err = sp - meas
        self.last_err = err
        if abs(sp) > 0.5:
            self.integ = _clamp(self.integ + err * dt, -INTEG_CLAMP, INTEG_CLAMP)
        else:
            self.integ *= 0.75
        self.deriv = 0.0 if self._prev is None else -(meas - self._prev) / dt
        self._prev = meas
        return _clamp(Kp * err + Ki * self.integ + Kd * self.deriv,
                      -PID_CLAMP, PID_CLAMP)


# ════════════════════════════════════════════════════════════════════════════
# CROSS-COUPLING PID  (left speed − right speed → 0)
# ════════════════════════════════════════════════════════════════════════════
class CrossPID:
    """
    Drives (speed_left_avg - speed_right_avg) → 0.

    Output is a signed RPM correction:
      positive → left was faster  → subtract from left, add to right
      negative → right was faster → add to left, subtract from right
    """
    def __init__(self):
        self.integ = 0.0
        self._prev = None

    def reset(self):
        self.integ = 0.0
        self._prev = None

    def update(self, err: float, dt: float) -> float:
        if dt <= 0:
            return 0.0
        self.integ = _clamp(self.integ + err * dt, -CROSS_CLAMP, CROSS_CLAMP)
        deriv = 0.0 if self._prev is None else (err - self._prev) / dt
        self._prev = err
        out = Kp_x * err + Ki_x * self.integ + Kd_x * deriv
        return _clamp(out, -CROSS_CLAMP, CROSS_CLAMP)


# ════════════════════════════════════════════════════════════════════════════
# DYNAMIXEL COMMAND BUILDERS
# ════════════════════════════════════════════════════════════════════════════
def _vcmd(sid, rpm_a, rpm_b):
    c = DynamixelCommand()
    c.servo_id             = sid
    c.operating_mode       = -1
    c.torque_enable        = -1
    c.goal_velocity        = float(rpm_a)
    c.goal_velocity_b      = float(rpm_b)
    c.goal_position        = float('nan')
    c.goal_current         = float('nan')
    c.goal_pwm             = float('nan')
    c.profile_velocity     = float('nan')
    c.profile_acceleration = float('nan')
    return c

def _icmd(sid):
    c = DynamixelCommand()
    c.servo_id             = sid
    c.operating_mode       = 1
    c.torque_enable        = 0
    c.goal_velocity        = 0.0
    c.goal_velocity_b      = 0.0
    c.goal_position        = float('nan')
    c.goal_current         = float('nan')
    c.goal_pwm             = float('nan')
    c.profile_velocity     = float('nan')
    c.profile_acceleration = float(PROFILE_ACCEL_RPM_S2)
    return c


# ════════════════════════════════════════════════════════════════════════════
# TELEOP
# ════════════════════════════════════════════════════════════════════════════
_HELP = """
╔══════════════════════════════════════════════════════════════════════╗
║   TÉLÉOP v10.0  [MAX_RPM=620  4 moteurs — PIVOT 90°]               ║
╠══════════════════════════════════════════════════════════════════════╣
║  i / ,   : avancer / reculer                                        ║
║  j       : ↰  PIVOT GAUCHE 90°                                     ║
║  l       : ↱  PIVOT DROITE 90°                                     ║
║  k       : ⛔  STOP                                                ║
║  + / -   : vitesse linéaire ±0.05 m/s                              ║
║  1-5     : profil de virage (vitesse pivot)                         ║
╠══════════════════════════════════════════════════════════════════════╣
║  1-3  620 rpm  pivot rapide   (~1.00s)                              ║
║  4    310 rpm  pivot lent     (~2.00s)                              ║
║  5    150 rpm  très lent      (~4.00s)                              ║
╠══════════════════════════════════════════════════════════════════════╣
║  Calibration pivot : ajuster PIVOT_90_DURATION_S                   ║
║  Formule : new = old × (90 / angle_mesuré_degrés)                  ║
║  Drift fix : cross-coupling PID actif (Kp_x/Ki_x/Kd_x)            ║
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
        self.pub   = self.create_publisher(Twist, '/cmd_vel_teleop', 10)
        self._lin  = 0.50
        self._prof = DEFAULT_PROFILE
        print(_HELP)
        self._status()

    def _status(self):
        rpm = TURN_PROFILES[self._prof]
        print(f'  Profil [{self._prof.upper()}]  '
              f'pivot=±{rpm:.0f}rpm  '
              f'durée_90°={PIVOT_90_DURATION_S:.3f}s  '
              f'lin={self._lin:.2f}m/s  '
              f'Cross-PID Kp_x={Kp_x} Ki_x={Ki_x}')

    def run(self):
        settings = termios.tcgetattr(sys.stdin)
        try:
            while rclpy.ok():
                k = _gkey(settings)
                if not k:
                    continue
                if k == 'k':
                    self._tx(0.0, 0.0); print('  STOP')
                elif k == 'i':
                    self._tx(+self._lin, 0.0)
                    print(f'  AVANCE  {self._lin:.2f}m/s')
                elif k == ',':
                    self._tx(-self._lin, 0.0)
                    print(f'  RECULE  {self._lin:.2f}m/s')
                elif k == 'j':
                    idx = list(TURN_PROFILES).index(self._prof) + 1
                    rpm = TURN_PROFILES[self._prof]
                    print(f'  PIVOT GAUCHE 90° [{self._prof.upper()}]  '
                          f'±{rpm:.0f}rpm  {PIVOT_90_DURATION_S:.3f}s ...')
                    self._tx(0.0, +float(idx))
                    time.sleep(PIVOT_90_DURATION_S)
                    self._tx(0.0, 0.0)
                    print('  → STOP')
                elif k == 'l':
                    idx = list(TURN_PROFILES).index(self._prof) + 1
                    rpm = TURN_PROFILES[self._prof]
                    print(f'  PIVOT DROITE 90° [{self._prof.upper()}]  '
                          f'±{rpm:.0f}rpm  {PIVOT_90_DURATION_S:.3f}s ...')
                    self._tx(0.0, -float(idx))
                    time.sleep(PIVOT_90_DURATION_S)
                    self._tx(0.0, 0.0)
                    print('  → STOP')
                elif k in '12345':
                    self._prof = _PROFILE_MAP[int(k)]
                    print(); self._status()
                elif k == '+':
                    self._lin = _clamp(self._lin + 0.05, 0.05, 1.50)
                    self._status()
                elif k == '-':
                    self._lin = _clamp(self._lin - 0.05, 0.05, 1.50)
                    self._status()
                elif k == '\x03':
                    break
        finally:
            self._tx(0.0, 0.0)
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)

    def _tx(self, lin, ang):
        tw = Twist()
        tw.linear.x  = lin
        tw.angular.z = ang
        self.pub.publish(tw)


# ════════════════════════════════════════════════════════════════════════════
# MAIN CONTROLLER
# ════════════════════════════════════════════════════════════════════════════
class DiffDriveController(Node):

    def __init__(self):
        super().__init__('diff_drive_controller')

        self._sp_fl = self._sp_rl = 0.0
        self._sp_fr = self._sp_rr = 0.0
        self._meas_fl = self._meas_rl = 0.0
        self._meas_fr = self._meas_rr = 0.0
        self._cmd_fl = self._cmd_rl = 0.0
        self._cmd_fr = self._cmd_rr = 0.0
        self._cross_corr = 0.0   # last cross-coupling correction (for diag)

        self._pid_fl = WheelPID('FL')
        self._pid_rl = WheelPID('RL')
        self._pid_fr = WheelPID('FR')
        self._pid_rr = WheelPID('RR')
        self._cross  = CrossPID()

        self._lbl         = 'ATTENTE'
        self._lock        = threading.Lock()
        self._initialized = False
        self._running     = False
        self._last_t      = self.get_clock().now()
        self._t0          = time.monotonic()
        self._st_l        = 0.0
        self._st_r        = 0.0
        self._is_pivot    = False
        self._pivot_active   = False
        self._pivot_end_time = 0.0

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=1)

        self.pub_l = self.create_publisher(
            DynamixelCommand, f'/servo{LEFT_SERVO_ID}/command',  10)
        self.pub_r = self.create_publisher(
            DynamixelCommand, f'/servo{RIGHT_SERVO_ID}/command', 10)
        self.tor_l = self.create_client(SetBool, f'/servo{LEFT_SERVO_ID}/set_torque')
        self.tor_r = self.create_client(SetBool, f'/servo{RIGHT_SERVO_ID}/set_torque')

        self.create_subscription(Twist, '/cmd_vel',        self._on_cmd, 10)
        self.create_subscription(Twist, '/cmd_vel_teleop', self._on_cmd, 10)
        self.create_subscription(
            DynamixelState, f'/servo{LEFT_SERVO_ID}/state',  self._on_st_l, qos)
        self.create_subscription(
            DynamixelState, f'/servo{RIGHT_SERVO_ID}/state', self._on_st_r, qos)
        self.create_service(Empty, '/reset_pid', self._on_reset)

        self.create_timer(1.0,              self._init_motors)
        self.create_timer(0.1,              self._watchdog)
        self.create_timer(1.0 / CONTROL_HZ, self._control_loop)
        self.create_timer(1.0 / DIAG_HZ,    self._print_diag)

        print('\n\033[1m\033[36m'
              '╔══════════════════════════════════════════════════════════════════╗\n'
              '║  diff_drive v10.0  —  CROSS-COUPLED PID (permanent drift fix)  ║\n'
              '║  Convention : avance → S1<0  S2>0                              ║\n'
             f'║  Per-wheel: Kp={Kp}  Ki={Ki}  Kd={Kd}                            ║\n'
             f'║  Cross-PID: Kp_x={Kp_x}  Ki_x={Ki_x}  Kd_x={Kd_x}  clamp=±{CROSS_CLAMP:.0f}rpm  ║\n'
             f'║  PIVOT_90_DURATION_S = {PIVOT_90_DURATION_S:.3f}s                          ║\n'
              '║  j=pivot_gauche  l=pivot_droite  i=avance  ,=recule  k=stop   ║\n'
              '╚══════════════════════════════════════════════════════════════════╝'
              '\033[0m', flush=True)

    # ── Service handlers ─────────────────────────────────────────────────
    def _on_reset(self, req, res):
        for pid in (self._pid_fl, self._pid_rl, self._pid_fr, self._pid_rr):
            pid.reset()
        self._cross.reset()
        self.get_logger().info('PIDs + cross-coupler réinitialisés')
        return res

    # ── Feedback ─────────────────────────────────────────────────────────
    def _on_st_l(self, msg: DynamixelState):
        with self._lock:
            self._meas_fl = msg.present_velocity
            self._meas_rl = msg.present_velocity_b
            self._st_l    = time.monotonic()

    def _on_st_r(self, msg: DynamixelState):
        with self._lock:
            self._meas_fr = msg.present_velocity
            self._meas_rr = msg.present_velocity_b
            self._st_r    = time.monotonic()

    # ── cmd_vel ───────────────────────────────────────────────────────────
    def _on_cmd(self, msg: Twist):
        if not self._initialized:
            return
        self._last_t = self.get_clock().now()

        v = msg.linear.x
        w = msg.angular.z

        # STOP
        if abs(v) < 0.01 and abs(w) < 0.01:
            with self._lock:
                self._sp_fl = self._sp_rl = 0.0
                self._sp_fr = self._sp_rr = 0.0
                self._pivot_active = False
                self._is_pivot     = False
                self._lbl = 'STOP'
            return

        # Pivot (teleop encoded as |w| in 1..5)
        if 0.5 <= abs(w) <= 5.5 and abs(v) < 0.05:
            idx      = int(round(abs(w)))
            prof_key = _PROFILE_MAP.get(idx, DEFAULT_PROFILE)
            rpm_ext  = TURN_PROFILES[prof_key]

            if w > 0:
                sp_fl = sp_rl = +rpm_ext
                sp_fr = sp_rr = +rpm_ext
                label = f'GAUCHE [{prof_key.upper()}] ±{rpm_ext:.0f}rpm'
            else:
                sp_fl = sp_rl = -rpm_ext
                sp_fr = sp_rr = -rpm_ext
                label = f'DROIT [{prof_key.upper()}] ±{rpm_ext:.0f}rpm'

            with self._lock:
                self._sp_fl = sp_fl; self._sp_rl = sp_rl
                self._sp_fr = sp_fr; self._sp_rr = sp_rr
                self._lbl          = label
                self._is_pivot     = True   # cross-coupler OFF during pivot
                self._pivot_active = True
                self._pivot_end_time = time.monotonic() + PIVOT_90_DURATION_S

        # Straight / ROS standard
        else:
            v_l   = v - w * WHEEL_BASE / 2.0
            v_r   = v + w * WHEEL_BASE / 2.0
            rpm_l = _clamp(mps_to_rpm(v_l), -MAX_RPM, MAX_RPM)
            rpm_r = _clamp(mps_to_rpm(v_r), -MAX_RPM, MAX_RPM)
            sp_fl = sp_rl = -rpm_l
            sp_fr = sp_rr = +rpm_r
            label = f'v={v:+.3f}m/s  S1={sp_fl:+.0f}  S2={sp_fr:+.0f}rpm'

            with self._lock:
                self._sp_fl = sp_fl; self._sp_rl = sp_rl
                self._sp_fr = sp_fr; self._sp_rr = sp_rr
                self._pivot_active = False
                self._is_pivot     = False   # cross-coupler ON
                self._lbl          = label

        if not self._running and any(
                abs(s) > 0.1 for s in (sp_fl, sp_rl, sp_fr, sp_rr)):
            self._set_torque(True)
            self._running = True

    # ── Control loop ──────────────────────────────────────────────────────
    def _control_loop(self):
        if not self._initialized or not self._running:
            return
        dt = 1.0 / CONTROL_HZ

        # Auto-stop pivot when its timer expires
        with self._lock:
            if self._pivot_active and time.monotonic() >= self._pivot_end_time:
                self._sp_fl = self._sp_rl = 0.0
                self._sp_fr = self._sp_rr = 0.0
                self._pivot_active = False
                self._is_pivot     = False
                self._lbl = 'PIVOT TERMINÉ → STOP'
                self.get_logger().info(
                    f'Pivot 90° terminé ({PIVOT_90_DURATION_S:.3f}s)')

        with self._lock:
            sp_fl = self._sp_fl; sp_rl = self._sp_rl
            sp_fr = self._sp_fr; sp_rr = self._sp_rr
            m_fl  = self._meas_fl; m_rl = self._meas_rl
            m_fr  = self._meas_fr; m_rr = self._meas_rr
            is_pivot = self._is_pivot

        # ── Per-wheel PID + FF ────────────────────────────────────────────
        def resolve(sp, meas, pid):
            if abs(sp) < 0.3:
                pid.reset()
                return 0.0
            return _clamp(_ff(sp) + pid.update(sp, meas, dt), -MAX_RPM, MAX_RPM)

        cmd_fl = resolve(sp_fl, m_fl, self._pid_fl)
        cmd_rl = resolve(sp_rl, m_rl, self._pid_rl)
        cmd_fr = resolve(sp_fr, m_fr, self._pid_fr)
        cmd_rr = resolve(sp_rr, m_rr, self._pid_rr)

        # ── Cross-coupling correction ─────────────────────────────────────
        # Active only during straight-line (non-pivot) motion.
        #
        # The physical convention makes left and right RPM values have
        # OPPOSITE signs when going straight:
        #   left  wheel forward  → cmd_fl < 0  (S1 negative)
        #   right wheel forward  → cmd_fr > 0  (S2 positive)
        #
        # So we compare |left_avg| vs |right_avg| and correct accordingly.
        cross_corr = 0.0
        if not is_pivot and (abs(sp_fl) > 0.3 or abs(sp_fr) > 0.3):
            # Signed "physical speed" on each side (positive = forward)
            left_speed  = -(m_fl + m_rl) / 2.0   # negate because S1 runs negative forward
            right_speed =  (m_fr + m_rr) / 2.0

            # Error: positive → left faster than right → slow left / speed right
            cross_err  = left_speed - right_speed
            cross_corr = self._cross.update(cross_err, dt)

            # Apply: subtract from left (which is negative → make more negative = faster)
            # and add to right (positive → make more positive = faster).
            # But "slow left / speed right" means we INCREASE left (less negative)
            # and DECREASE right (less positive) → negate accordingly:
            #   left cmd is negative-forward, so adding cross_corr/2 SLOWS it
            #   right cmd is positive-forward, so subtracting cross_corr/2 SLOWS it
            # Hence:
            cmd_fl += cross_corr / 2.0
            cmd_rl += cross_corr / 2.0
            cmd_fr -= cross_corr / 2.0
            cmd_rr -= cross_corr / 2.0

            cmd_fl = _clamp(cmd_fl, -MAX_RPM, MAX_RPM)
            cmd_rl = _clamp(cmd_rl, -MAX_RPM, MAX_RPM)
            cmd_fr = _clamp(cmd_fr, -MAX_RPM, MAX_RPM)
            cmd_rr = _clamp(cmd_rr, -MAX_RPM, MAX_RPM)
        else:
            self._cross.reset()

        with self._lock:
            self._cmd_fl    = cmd_fl; self._cmd_rl = cmd_rl
            self._cmd_fr    = cmd_fr; self._cmd_rr = cmd_rr
            self._cross_corr = cross_corr

        self.pub_l.publish(_vcmd(LEFT_SERVO_ID,  cmd_fl, cmd_rl))
        self.pub_r.publish(_vcmd(RIGHT_SERVO_ID, cmd_fr, cmd_rr))

    # ── Initialisation ───────────────────────────────────────────────────
    def _init_motors(self):
        if self._initialized:
            return
        if not (self.tor_l.wait_for_service(0.05) and
                self.tor_r.wait_for_service(0.05)):
            return
        for sid, pub in [(LEFT_SERVO_ID, self.pub_l),
                         (RIGHT_SERVO_ID, self.pub_r)]:
            pub.publish(_icmd(sid))
        time.sleep(0.4)
        self._set_torque(True)
        self._initialized = True
        self._running     = True
        self.get_logger().info('Moteurs initialisés v10.0 — Cross-coupled PID')

    def _set_torque(self, en: bool):
        for c in (self.tor_l, self.tor_r):
            r = SetBool.Request(); r.data = en; c.call_async(r)
        if not en:
            for pid in (self._pid_fl, self._pid_rl,
                        self._pid_fr, self._pid_rr):
                pid.reset()
            self._cross.reset()

    # ── Watchdog ─────────────────────────────────────────────────────────
    def _watchdog(self):
        if not self._initialized:
            return
        elapsed = (self.get_clock().now() - self._last_t).nanoseconds / 1e9
        if elapsed > TIMEOUT_S and self._running:
            with self._lock:
                self._sp_fl = self._sp_rl = 0.0
                self._sp_fr = self._sp_rr = 0.0
                self._pivot_active = False
                self._is_pivot     = False
                self._lbl          = 'WATCHDOG — STOP'
            self.pub_l.publish(_vcmd(LEFT_SERVO_ID,  0.0, 0.0))
            self.pub_r.publish(_vcmd(RIGHT_SERVO_ID, 0.0, 0.0))
            self._set_torque(False)
            self._running = False

    # ── Diagnostic ───────────────────────────────────────────────────────
    def _print_diag(self):
        now = time.monotonic()
        t   = now - self._t0

        with self._lock:
            sp_fl  = self._sp_fl; sp_rl = self._sp_rl
            sp_fr  = self._sp_fr; sp_rr = self._sp_rr
            m_fl   = self._meas_fl; m_rl = self._meas_rl
            m_fr   = self._meas_fr; m_rr = self._meas_rr
            c_fl   = self._cmd_fl;  c_rl = self._cmd_rl
            c_fr   = self._cmd_fr;  c_rr = self._cmd_rr
            lbl    = self._lbl
            pivot  = self._pivot_active
            is_piv = self._is_pivot
            p_rem  = max(0.0, self._pivot_end_time - now) if pivot else 0.0
            xc     = self._cross_corr

        stale_l = (now - self._st_l > 0.5) if self._st_l else True
        stale_r = (now - self._st_r > 0.5) if self._st_r else True

        R  = '\033[0m';  B  = '\033[1m';  CY = '\033[36m'
        GN = '\033[32m'; YL = '\033[33m'; RD = '\033[31m'
        DM = '\033[2m';  MG = '\033[35m'

        W = 82

        def strip_ansi(s):
            return re.sub(r'\033\[[0-9;]*m', '', s)

        def pad(s, w):
            return s + ' ' * max(0, w - len(strip_ansi(s)))

        def frow(c):
            return f'{CY}│{R} {pad(c, W-1)} {CY}│{R}'

        def ce(e):
            return GN if abs(e) < 15 else (YL if abs(e) < 50 else RD)

        def stag(s):
            return f' {RD}[NO FEEDBACK]{R}' if s else ''

        def motor_row(name, sp, meas, cmd, pid, stale, color):
            err = sp - meas
            return frow(
                f'  {color}{B}{name:2s}{R}'
                f'  SP={B}{sp:+7.1f}{R}'
                f'  meas={B}{meas:+7.1f}{R}'
                f'  err={ce(err)}{B}{err:+6.1f}{R}'
                f'  cmd={B}{cmd:+6.1f}{R}'
                f'  ∫={B}{pid.integ:+5.2f}{R}'
                f'{stag(stale)}'
            )

        def vbar(name, sp, meas, color):
            def bar(v, col):
                n   = int(min(abs(v), MAX_RPM) / MAX_RPM * 16)
                sym = '▶' if v >= 0 else '◀'
                return f'{col}{sym * n:<16}{R}'
            return frow(
                f'  {color}{B}{name:2s}{R}'
                f'  SP {bar(sp, GN)} {sp:+6.1f}'
                f'  mes {bar(meas, YL)} {meas:+6.1f}rpm'
            )

        mtr = f'{GN}ON{R}' if self._running else f'{RD}OFF{R}'
        pvt = (f'{YL}⟳ PIVOT {p_rem:.2f}s{R}' if pivot else f'{DM}(idle){R}')

        xc_color = GN if abs(xc) < 20 else (YL if abs(xc) < 50 else RD)
        xc_str = (f'{DM}[CROSS OFF — pivot]{R}' if is_piv
                  else f'{xc_color}[CROSS corr={xc:+.1f}rpm  '
                       f'Kp_x={Kp_x} Ki_x={Ki_x}]{R}')

        top = f'{CY}┌{"─"*W}┐{R}'
        mid = f'{CY}├{"─"*W}┤{R}'
        bot = f'{CY}└{"─"*W}┘{R}'

        v_l   = ((-m_fl) + (-m_rl)) / 2.0 * RPM_TO_MPS
        v_r   = ((+m_fr) + (+m_rr)) / 2.0 * RPM_TO_MPS
        v_rob = (v_l + v_r) / 2.0
        w_rob = (v_r - v_l) / WHEEL_BASE

        lines = ['', top,
                 frow(f'{B}v10.0 CROSS-COUPLED PID{R}  t={t:7.2f}s  {B}{lbl}{R}  '
                      f'motors={mtr}  {pvt}'),
                 mid,
                 frow(f'  {DM}v_robot={v_rob:+.3f}m/s  ω={w_rob:+.3f}rad/s  '
                      f'MAX_RPM={MAX_RPM:.0f}  Kp={Kp} Ki={Ki} Kd={Kd}{R}'),
                 frow(f'  {xc_str}'),
                 mid,
                 frow(f'  {B}{CY}── SERVO 1 / GAUCHE ──{R}'
                      f'  feedback: {GN if not stale_l else RD}'
                      f'{"OK" if not stale_l else "STALE"}{R}'),
                 motor_row('FL', sp_fl, m_fl, c_fl, self._pid_fl, stale_l, GN),
                 motor_row('RL', sp_rl, m_rl, c_rl, self._pid_rl, stale_l, GN),
                 mid,
                 frow(f'  {B}{MG}── SERVO 2 / DROIT  ──{R}'
                      f'  feedback: {GN if not stale_r else RD}'
                      f'{"OK" if not stale_r else "STALE"}{R}'),
                 motor_row('FR', sp_fr, m_fr, c_fr, self._pid_fr, stale_r, MG),
                 motor_row('RR', sp_rr, m_rr, c_rr, self._pid_rr, stale_r, MG),
                 mid,
                 vbar('FL', sp_fl, m_fl, GN),
                 vbar('RL', sp_rl, m_rl, GN),
                 vbar('FR', sp_fr, m_fr, MG),
                 vbar('RR', sp_rr, m_rr, MG),
                 mid,
                 frow(f'  {DM}Physique (cmd brut) :'
                      f'  S1→A={B}{c_fl:+.1f}{R}'
                      f'  S1→B={B}{c_rl:+.1f}{R}'
                      f'  S2→A={B}{c_fr:+.1f}{R}'
                      f'  S2→B={B}{c_rr:+.1f}{R}rpm{R}'),
                 bot,
                ]

        print('\n'.join(lines), flush=True)

    # ────────────────────────────────────────────────────────────────────────
    def destroy_node(self):
        try:
            self.pub_l.publish(_vcmd(LEFT_SERVO_ID,  0.0, 0.0))
            self.pub_r.publish(_vcmd(RIGHT_SERVO_ID, 0.0, 0.0))
            self._set_torque(False)
        except Exception:
            pass
        super().destroy_node()


# ════════════════════════════════════════════════════════════════════════════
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
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass

if __name__ == '__main__':
    main()
