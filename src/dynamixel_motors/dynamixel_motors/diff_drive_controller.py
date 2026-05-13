"""
diff_drive_controller.py  —  v9.3
4-MOTOR INDIVIDUAL PID CONTROL

ARCHITECTURE v9.3 — "TIMED 90° PIVOT — RAMP AWARE" :
  Basé sur v9.2. Correction du problème de durée insuffisante.

  PROBLÈME v9.2 observé dans les logs :
    - SP=±620, cmd=±620 → correct
    - meas=0.0 pendant toute la durée du pivot
    → Les moteurs n'ont pas eu le temps d'atteindre leur vitesse
      avant que le timer ne les stoppe (0.300s trop court).

  FIX v9.3 :
    PIVOT_90_DURATION_S = 1.50s par défaut (à affiner par mesure réelle).
    Logique de calibration guidée : profil e (150 rpm) recommandé pour
    débuter, moins d'inertie, plus de précision.

  CALIBRATION (procédure recommandée) :
    1. Commencer avec le profil 5 (150 rpm, le plus lent)
    2. Appuyer sur 'j' ou 'l', mesurer l'angle réel obtenu
    3. Ajuster PIVOT_90_DURATION_S proportionnellement :
         new_dur = old_dur × (90 / angle_mesuré_degrés)
    4. Répéter jusqu'à 90° précis
    5. Pour changer de profil (vitesse) : recalibrer car
         dur_profil_X = dur_150rpm × (150 / rpm_X)

  VALEURS DE DÉPART INDICATIVES (à mesurer sur votre robot) :
    Profil c (620 rpm) : ~1.50s
    Profil d (310 rpm) : ~3.00s
    Profil e (150 rpm) : ~6.00s

  Convention physique :
    Avancer   → S1(gauche) négatif, S2(droite) positif
    Reculer   → S1(gauche) positif, S2(droite) négatif
    Pivot G   → S1 positif (recule), S2 positif (avance)
    Pivot D   → S1 négatif (avance), S2 négatif (recule)
"""

import math, time, threading, sys, select, tty, termios
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist
from dynamixel_interfaces.msg import DynamixelCommand, DynamixelState
from std_srvs.srv import SetBool, Empty


# ════════════════════════════════════════════════════════════════════════════
# PARAMÈTRES PHYSIQUES
# ════════════════════════════════════════════════════════════════════════════
WHEEL_RADIUS = 0.065          # m  (Ø130 mm)
WHEEL_BASE   = 0.20           # m  (entraxe gauche/droite)
MAX_RPM      = 620.0          # = MAX_RPM_FREE ESP32

RPM_TO_MPS   = (2 * math.pi * WHEEL_RADIUS) / 60.0

# Feedforward minimum (au-dessus du deadband ESP32 ≈ 48.6 rpm)
FF_MIN = 52.0

LEFT_SERVO_ID  = 1
RIGHT_SERVO_ID = 2

# ── PID ──────────────────────────────────────────────────────────────────
Kp = 1.8;  Ki = 2.5;  Kd = 0.025
PID_CLAMP   = 120.0
INTEG_CLAMP =  60.0

CONTROL_HZ  = 20.0
DIAG_HZ     =  1.0
TIMEOUT_S   =  5.0

PROFILE_ACCEL_RPM_S2 = 800.0

# ════════════════════════════════════════════════════════════════════════════
# DURÉE DU PIVOT 90°  ← SEULE VALEUR À AJUSTER
# ─────────────────────────────────────────────────────────────────────────
# Trop long  → robot tourne plus de 90°  → diminuer
# Trop court → robot tourne moins de 90° → augmenter
#
# Formule de recalibration rapide :
#   new_dur = old_dur × (90.0 / angle_réel_mesuré_en_degrés)
#
# Exemple : si avec 1.5s le robot tourne de 120°
#   new_dur = 1.5 × (90 / 120) = 1.125s
# ════════════════════════════════════════════════════════════════════════════
PIVOT_90_DURATION_S = 1.00    # ← AJUSTER ICI (point de départ : 1.50s)


# ════════════════════════════════════════════════════════════════════════════
# PROFILS DE VIRAGE
# rpm_ext = magnitude du pivot in-place (même signe S1=S2)
# ════════════════════════════════════════════════════════════════════════════
TURN_PROFILES = {
    'a': 620.0,
    'b': 620.0,
    'c': 620.0,   # ← DÉFAUT
    'd': 310.0,
    'e': 150.0,
}
DEFAULT_PROFILE = 'c'
_PROFILE_MAP    = {1: 'a', 2: 'b', 3: 'c', 4: 'd', 5: 'e'}


# ════════════════════════════════════════════════════════════════════════════
# HELPERS
# ════════════════════════════════════════════════════════════════════════════
def mps_to_rpm(v):
    return v / RPM_TO_MPS

def _clamp(v, lo, hi):
    return max(lo, min(hi, v))

def _ff(rpm):
    """Feedforward minimum en respectant le signe."""
    if 0.0 < abs(rpm) < FF_MIN:
        return math.copysign(FF_MIN, rpm)
    return rpm


# ════════════════════════════════════════════════════════════════════════════
# PID — travaille entièrement en RPM physique brut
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
# BUILDERS COMMANDES DYNAMIXEL
# ════════════════════════════════════════════════════════════════════════════
def _vcmd(sid: int, rpm_a: float, rpm_b: float) -> DynamixelCommand:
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

def _icmd(sid: int) -> DynamixelCommand:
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
# TÉLÉOP
# ════════════════════════════════════════════════════════════════════════════
_HELP = """
╔══════════════════════════════════════════════════════════════════════╗
║   TÉLÉOP v9.3  [MAX_RPM=620  4 moteurs — PIVOT 90°]                ║
╠══════════════════════════════════════════════════════════════════════╣
║  i / ,   : avancer / reculer                                        ║
║  j       : ↰  PIVOT GAUCHE 90°                                     ║
║  l       : ↱  PIVOT DROITE 90°                                     ║
║  k       : ⛔  STOP                                                ║
║  + / -   : vitesse linéaire ±0.05 m/s                              ║
║  1-5     : profil de virage (vitesse pivot)                         ║
╠══════════════════════════════════════════════════════════════════════╣
║  1-3  620 rpm  pivot rapide   (~1.50s)                              ║
║  4    310 rpm  pivot lent     (~3.00s)                              ║
║  5    150 rpm  pivot très lent (~6.00s)                             ║
╠══════════════════════════════════════════════════════════════════════╣
║  Calibration : ajuster PIVOT_90_DURATION_S                         ║
║  Formule : new = old × (90 / angle_mesuré_degrés)                  ║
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
              f'lin={self._lin:.2f}m/s')

    def run(self):
        settings = termios.tcgetattr(sys.stdin)
        try:
            while rclpy.ok():
                k = _gkey(settings)
                if not k:
                    continue
                if k == 'k':
                    self._tx(0.0, 0.0)
                    print('  STOP')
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
                          f'±{rpm:.0f}rpm  pendant {PIVOT_90_DURATION_S:.3f}s ...')
                    self._tx(0.0, +float(idx))
                    time.sleep(PIVOT_90_DURATION_S)
                    self._tx(0.0, 0.0)
                    print('  → STOP  (ajuster PIVOT_90_DURATION_S si angle ≠ 90°)')
                elif k == 'l':
                    idx = list(TURN_PROFILES).index(self._prof) + 1
                    rpm = TURN_PROFILES[self._prof]
                    print(f'  PIVOT DROITE 90° [{self._prof.upper()}]  '
                          f'±{rpm:.0f}rpm  pendant {PIVOT_90_DURATION_S:.3f}s ...')
                    self._tx(0.0, -float(idx))
                    time.sleep(PIVOT_90_DURATION_S)
                    self._tx(0.0, 0.0)
                    print('  → STOP  (ajuster PIVOT_90_DURATION_S si angle ≠ 90°)')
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
# CONTRÔLEUR PRINCIPAL
# ════════════════════════════════════════════════════════════════════════════
class DiffDriveController(Node):

    def __init__(self):
        super().__init__('diff_drive_controller')

        # Setpoints physiques bruts (RPM envoyé au servo, signe = direction réelle)
        self._sp_fl = self._sp_rl = 0.0   # S1 : FL=port A, RL=port B
        self._sp_fr = self._sp_rr = 0.0   # S2 : FR=port A, RR=port B

        # Mesures physiques brutes (RPM lu, sans aucune inversion)
        self._meas_fl = self._meas_rl = 0.0
        self._meas_fr = self._meas_rr = 0.0

        # Sorties PID courantes (pour affichage)
        self._cmd_fl = self._cmd_rl = 0.0
        self._cmd_fr = self._cmd_rr = 0.0

        self._pid_fl = WheelPID('FL')
        self._pid_rl = WheelPID('RL')
        self._pid_fr = WheelPID('FR')
        self._pid_rr = WheelPID('RR')

        self._lbl         = 'ATTENTE'
        self._lock        = threading.Lock()
        self._initialized = False
        self._running     = False
        self._last_t      = self.get_clock().now()
        self._t0          = time.monotonic()
        self._st_l        = 0.0
        self._st_r        = 0.0

        # Pivot timer state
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

        self.create_timer(1.0,               self._init_motors)
        self.create_timer(0.1,               self._watchdog)
        self.create_timer(1.0 / CONTROL_HZ,  self._control_loop)
        self.create_timer(1.0 / DIAG_HZ,     self._print_diag)

        print('\n\033[1m\033[36m'
              '╔══════════════════════════════════════════════════════════════════╗\n'
              '║  diff_drive v9.3  —  RAW PHYSICAL  PIVOT 90°                   ║\n'
              '║  Convention : avance → S1<0  S2>0                              ║\n'
              '║  Pivot      : même signe S1=S2 → directions opposées           ║\n'
             f'║  Kp={Kp}  Ki={Ki}  Kd={Kd}                                       ║\n'
             f'║  PIVOT_90_DURATION_S = {PIVOT_90_DURATION_S:.3f}s  ← ajuster si besoin    ║\n'
              '║  j=pivot_gauche  l=pivot_droite  i=avance  ,=recule  k=stop   ║\n'
              '╚══════════════════════════════════════════════════════════════════╝'
              '\033[0m', flush=True)

    # ────────────────────────────────────────────────────────────────────────
    def _on_reset(self, req, res):
        for pid in (self._pid_fl, self._pid_rl, self._pid_fr, self._pid_rr):
            pid.reset()
        self.get_logger().info('4 PIDs réinitialisés')
        return res

    # ── Feedback : stockage BRUT sans aucune inversion de signe ─────────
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

    # ────────────────────────────────────────────────────────────────────────
    # CALLBACK CMD_VEL
    #
    # Convention physique :
    #   Avancer : S1 négatif, S2 positif
    #   Pivot G : +rpm → S1 RECULE, S2 AVANCE  (même signe = directions opposées)
    #   Pivot D : -rpm → S1 AVANCE, S2 RECULE
    #
    # v9.3 : durée par défaut augmentée à 1.50s pour laisser aux moteurs
    #        le temps de monter en vitesse et de tourner réellement.
    # ────────────────────────────────────────────────────────────────────────
    def _on_cmd(self, msg: Twist):
        if not self._initialized:
            return
        self._last_t = self.get_clock().now()

        v = msg.linear.x
        w = msg.angular.z

        # ── STOP explicite ────────────────────────────────────────────────
        if abs(v) < 0.01 and abs(w) < 0.01:
            with self._lock:
                self._sp_fl = self._sp_rl = 0.0
                self._sp_fr = self._sp_rr = 0.0
                self._pivot_active = False
                self._lbl = 'STOP'
            return

        # ── Pivot téléop (|w| encodé 1..5, v≈0) ─────────────────────────
        if 0.5 <= abs(w) <= 5.5 and abs(v) < 0.05:
            idx      = int(round(abs(w)))
            prof_key = _PROFILE_MAP.get(idx, DEFAULT_PROFILE)
            rpm_ext  = TURN_PROFILES[prof_key]

            if w > 0:   # PIVOT GAUCHE
                # +rpm_ext des deux côtés :
                #   S1 positif → gauche RECULE   (convention S1: positif=recule)
                #   S2 positif → droite AVANCE   (convention S2: positif=avance)
                sp_fl = sp_rl = +rpm_ext
                sp_fr = sp_rr = +rpm_ext
                label = (f'PIVOT GAUCHE 90° [{prof_key.upper()}]  '
                         f'±{rpm_ext:.0f}rpm  {PIVOT_90_DURATION_S:.3f}s')
            else:       # PIVOT DROITE
                # -rpm_ext des deux côtés :
                #   S1 négatif → gauche AVANCE   (convention S1: négatif=avance)
                #   S2 négatif → droite RECULE   (convention S2: négatif=recule)
                sp_fl = sp_rl = -rpm_ext
                sp_fr = sp_rr = -rpm_ext
                label = (f'PIVOT DROITE 90° [{prof_key.upper()}]  '
                         f'±{rpm_ext:.0f}rpm  {PIVOT_90_DURATION_S:.3f}s')

            with self._lock:
                self._sp_fl = sp_fl; self._sp_rl = sp_rl
                self._sp_fr = sp_fr; self._sp_rr = sp_rr
                self._lbl   = label
                # Armer le timer de pivot 90°
                self._pivot_active   = True
                self._pivot_end_time = time.monotonic() + PIVOT_90_DURATION_S

        # ── Ligne droite / ROS standard ──────────────────────────────────
        else:
            v_l = v - w * WHEEL_BASE / 2.0
            v_r = v + w * WHEEL_BASE / 2.0
            rpm_l = _clamp(mps_to_rpm(v_l), -MAX_RPM, MAX_RPM)
            rpm_r = _clamp(mps_to_rpm(v_r), -MAX_RPM, MAX_RPM)
            sp_fl = sp_rl = -rpm_l
            sp_fr = sp_rr = +rpm_r
            label = (f'DROIT  v={v:+.3f}m/s  '
                     f'S1={sp_fl:+.0f}  S2={sp_fr:+.0f}rpm')

            with self._lock:
                self._sp_fl = sp_fl; self._sp_rl = sp_rl
                self._sp_fr = sp_fr; self._sp_rr = sp_rr
                self._pivot_active = False
                self._lbl   = label

        if not self._running and any(
                abs(s) > 0.1 for s in (sp_fl, sp_rl, sp_fr, sp_rr)):
            self._set_torque(True)
            self._running = True

    # ────────────────────────────────────────────────────────────────────────
    # BOUCLE DE CONTRÔLE
    # ────────────────────────────────────────────────────────────────────────
    def _control_loop(self):
        if not self._initialized or not self._running:
            return
        dt = 1.0 / CONTROL_HZ

        # ── Vérifier si le pivot minuté est terminé ───────────────────────
        with self._lock:
            if self._pivot_active and time.monotonic() >= self._pivot_end_time:
                self._sp_fl = self._sp_rl = 0.0
                self._sp_fr = self._sp_rr = 0.0
                self._pivot_active = False
                self._lbl = 'PIVOT TERMINÉ → STOP'
                self.get_logger().info(
                    f'Pivot 90° terminé ({PIVOT_90_DURATION_S:.3f}s) — '
                    f'si angle ≠ 90°, ajuster PIVOT_90_DURATION_S')

        with self._lock:
            sp_fl = self._sp_fl; sp_rl = self._sp_rl
            sp_fr = self._sp_fr; sp_rr = self._sp_rr
            m_fl  = self._meas_fl; m_rl = self._meas_rl
            m_fr  = self._meas_fr; m_rr = self._meas_rr

        def resolve(sp, meas, pid):
            if abs(sp) < 0.3:
                pid.reset()
                return 0.0
            ff  = _ff(sp)
            out = ff + pid.update(sp, meas, dt)
            return _clamp(out, -MAX_RPM, MAX_RPM)

        cmd_fl = resolve(sp_fl, m_fl, self._pid_fl)
        cmd_rl = resolve(sp_rl, m_rl, self._pid_rl)
        cmd_fr = resolve(sp_fr, m_fr, self._pid_fr)
        cmd_rr = resolve(sp_rr, m_rr, self._pid_rr)

        with self._lock:
            self._cmd_fl = cmd_fl; self._cmd_rl = cmd_rl
            self._cmd_fr = cmd_fr; self._cmd_rr = cmd_rr

        self.pub_l.publish(_vcmd(LEFT_SERVO_ID,  cmd_fl, cmd_rl))
        self.pub_r.publish(_vcmd(RIGHT_SERVO_ID, cmd_fr, cmd_rr))

    # ────────────────────────────────────────────────────────────────────────
    # INITIALISATION
    # ────────────────────────────────────────────────────────────────────────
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
        self.get_logger().info('Moteurs initialisés v9.3 — PIVOT 90°')

    def _set_torque(self, en: bool):
        for c in (self.tor_l, self.tor_r):
            r = SetBool.Request(); r.data = en; c.call_async(r)
        if not en:
            for pid in (self._pid_fl, self._pid_rl,
                        self._pid_fr, self._pid_rr):
                pid.reset()

    # ────────────────────────────────────────────────────────────────────────
    # WATCHDOG
    # ────────────────────────────────────────────────────────────────────────
    def _watchdog(self):
        if not self._initialized:
            return
        elapsed = (self.get_clock().now() - self._last_t).nanoseconds / 1e9
        if elapsed > TIMEOUT_S and self._running:
            with self._lock:
                self._sp_fl = self._sp_rl = 0.0
                self._sp_fr = self._sp_rr = 0.0
                self._pivot_active = False
                self._lbl   = 'WATCHDOG — STOP'
            self.pub_l.publish(_vcmd(LEFT_SERVO_ID,  0.0, 0.0))
            self.pub_r.publish(_vcmd(RIGHT_SERVO_ID, 0.0, 0.0))
            self._set_torque(False)
            self._running = False

    # ────────────────────────────────────────────────────────────────────────
    # DIAGNOSTIC
    # ────────────────────────────────────────────────────────────────────────
    def _print_diag(self):
        now = time.monotonic()
        t   = now - self._t0

        with self._lock:
            sp_fl = self._sp_fl; sp_rl = self._sp_rl
            sp_fr = self._sp_fr; sp_rr = self._sp_rr
            m_fl  = self._meas_fl; m_rl = self._meas_rl
            m_fr  = self._meas_fr; m_rr = self._meas_rr
            c_fl  = self._cmd_fl;  c_rl = self._cmd_rl
            c_fr  = self._cmd_fr;  c_rr = self._cmd_rr
            lbl   = self._lbl
            pivot = self._pivot_active
            p_rem = max(0.0, self._pivot_end_time - now) if pivot else 0.0

        stale_l = (now - self._st_l > 0.5) if self._st_l else True
        stale_r = (now - self._st_r > 0.5) if self._st_r else True

        R  = '\033[0m';  B  = '\033[1m';  CY = '\033[36m'
        GN = '\033[32m'; YL = '\033[33m'; RD = '\033[31m'
        DM = '\033[2m';  MG = '\033[35m'

        W = 82

        def strip_ansi(s):
            import re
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
        pvt = f'{YL}⟳ PIVOT {p_rem:.2f}s restant{R}' if pivot else f'{DM}(idle){R}'
        top = f'{CY}┌{"─"*W}┐{R}'
        mid = f'{CY}├{"─"*W}┤{R}'
        bot = f'{CY}└{"─"*W}┘{R}'

        v_l   = ((-m_fl) + (-m_rl)) / 2.0 * RPM_TO_MPS
        v_r   = ((+m_fr) + (+m_rr)) / 2.0 * RPM_TO_MPS
        v_rob = (v_l + v_r) / 2.0
        w_rob = (v_r - v_l) / WHEEL_BASE

        lines = ['', top,
                 frow(f'{B}v9.3 PIVOT-90°{R}  t={t:7.2f}s  {B}{lbl}{R}  motors={mtr}  {pvt}'),
                 mid,
                 frow(f'  {DM}v_robot={v_rob:+.3f}m/s  ω={w_rob:+.3f}rad/s  '
                      f'MAX_RPM={MAX_RPM:.0f}  Kp={Kp}  Ki={Ki}  Kd={Kd}'
                      f'  pivot_dur={PIVOT_90_DURATION_S:.3f}s{R}'),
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
