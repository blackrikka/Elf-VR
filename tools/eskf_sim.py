#!/usr/bin/env python3
"""ESKF validation simulator for the ELF VR sensor hub.

Compiles firmware/sensor_hub/estimator/eskf.c into a temporary shared library
(outside the repository) and loads it with ctypes. A head-tracking IMU is
simulated with ICM-45686 noise numbers (gyro 1 kHz, accel 200 Hz) and three
estimators are compared against ground truth:

  - gyro-only integration (raw or boot-calibrated gyro, no accel correction)
  - Mahony complementary filter (reference implementation, pure Python)
  - ESKF (the firmware C code)

Scenarios (60 s each, fixed seeds, fully deterministic):
  static  - head held still, constant gyro bias |b| = 0.5 dps
  motion  - smooth random angular velocity up to ~120 dps, gravity-consistent
            accel plus ~0.1 g linear-acceleration disturbance
  yaw     - motion scenario, ESKF additionally fed a noisy (1 deg std) absolute
            yaw measurement at 10 Hz via eskf_update_yaw

Error metrics are world-frame rotation errors (q_est * conj(q_true)):
  tilt error about world X / Y (roll / pitch), and yaw error about world Z.
  Euler-angle differences are not used because a yaw error changes the
  Euler roll and pitch of a tilted head.

Boot calibration: the static scenario also runs with the gyro bias averaged
over the first 2 s (the head is still at boot) and the ESKF prior set to
0.1 dps via eskf_set_bias. Both variants are reported.

Noise convention: a noise density D (per sqrt(Hz)) is simulated as per-sample
white noise with std D * sqrt(fs), which matches the filter's Q = D^2 * dt.

Usage:
    python3 tools/eskf_sim.py

Pure Python (standard library + ctypes). numpy is not used.
Exit status: 0 if all assertions pass, 1 otherwise.
"""
import ctypes
import math
import os
import random
import shutil
import subprocess
import sys
import tempfile

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ESKF_DIR = os.path.join(REPO, "firmware", "sensor_hub", "estimator")

DEG = math.pi / 180.0
FS_GYRO = 1000.0
DT = 1.0 / FS_GYRO
ACC_DECIM = 5                      # accel every 5th gyro sample -> 200 Hz
FS_ACC = FS_GYRO / ACC_DECIM
DURATION = 60.0
N = int(round(DURATION * FS_GYRO))
REC = 10                           # record estimates every 10 ms
BOOT_CAL_SAMPLES = 2000            # 2 s stationary average at 1 kHz
BOOT_CAL_STD_DPS = 0.1             # prior std after boot calibration

GYRO_DENSITY = 3.8e-3 * DEG        # rad/s/sqrt(Hz)  (ICM-45686)
ACC_DENSITY = 70e-6                # g/sqrt(Hz)      (ICM-45686)
GYRO_NOISE_SAMPLE = GYRO_DENSITY * math.sqrt(FS_GYRO)   # rad/s
ACC_NOISE_SAMPLE = ACC_DENSITY * math.sqrt(FS_ACC)      # g

BIAS_TRUE = (0.3 * DEG, -0.4 * DEG, 0.0)  # rad/s, |b| = 0.5 dps
INIT_RPY_DEG = (8.0, -5.0, 0.0)           # truth at t = 0

# Motion scenarios: accel noise inflated from the datasheet value to cover the
# unmodelled linear-acceleration disturbance.
MOTION_ACCEL_STD_G = 0.02
YAW_MEAS_STD_DEG = 1.0
YAW_MEAS_PERIOD = 0.1              # 10 Hz

MAHONY_KP = 1.0                    # hand-picked reference gains, not tuned
MAHONY_KI = 0.1


# ----------------------------------------------------------- C library glue

class EskfCfg(ctypes.Structure):
    _fields_ = [("gyro_noise_density", ctypes.c_float),
                ("gyro_bias_random_walk", ctypes.c_float),
                ("accel_noise_std", ctypes.c_float),
                ("accel_gate_g", ctypes.c_float),
                ("init_attitude_std_rad", ctypes.c_float),
                ("init_bias_std_rad_s", ctypes.c_float)]


class EskfState(ctypes.Structure):
    _fields_ = [("q", ctypes.c_float * 4),
                ("b", ctypes.c_float * 3),
                ("P", (ctypes.c_float * 6) * 6),
                ("cfg", EskfCfg),
                ("accel_updates", ctypes.c_uint32),
                ("accel_rejects", ctypes.c_uint32)]


def build_library(workdir):
    out = os.path.join(workdir, "libeskf.so")
    cmd = ["gcc", "-std=c99", "-O2", "-Wall", "-Wextra", "-shared", "-fPIC",
           "-I", ESKF_DIR, os.path.join(ESKF_DIR, "eskf.c"), "-lm", "-o", out]
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.stderr.strip():
        print("gcc output:\n" + res.stderr, file=sys.stderr)
    if res.returncode != 0:
        raise SystemExit("gcc failed to build eskf.c")
    return out


def load_library(path):
    lib = ctypes.CDLL(path)
    fp = ctypes.POINTER(ctypes.c_float)
    st = ctypes.POINTER(EskfState)
    lib.eskf_cfg_icm45686_default.restype = EskfCfg
    lib.eskf_cfg_icm45686_default.argtypes = []
    lib.eskf_init.argtypes = [st, ctypes.POINTER(EskfCfg)]
    lib.eskf_init.restype = None
    lib.eskf_set_bias.argtypes = [st, fp, ctypes.c_float]
    lib.eskf_set_bias.restype = None
    lib.eskf_init_from_accel.argtypes = [st, fp]
    lib.eskf_init_from_accel.restype = None
    lib.eskf_predict.argtypes = [st, fp, ctypes.c_float]
    lib.eskf_predict.restype = None
    lib.eskf_update_accel.argtypes = [st, fp]
    lib.eskf_update_accel.restype = ctypes.c_int
    lib.eskf_update_yaw.argtypes = [st, ctypes.c_float, ctypes.c_float]
    lib.eskf_update_yaw.restype = ctypes.c_int
    lib.eskf_get_quat.argtypes = [st, fp]
    lib.eskf_get_quat.restype = None
    lib.eskf_get_bias.argtypes = [st, fp]
    lib.eskf_get_bias.restype = None
    return lib


class CEskf:
    """Thin wrapper around the firmware ESKF."""

    def __init__(self, lib, overrides=None):
        self.lib = lib
        self.st = EskfState()
        cfg = lib.eskf_cfg_icm45686_default()
        for name, value in (overrides or {}).items():
            setattr(cfg, name, value)
        lib.eskf_init(ctypes.byref(self.st), ctypes.byref(cfg))

    def set_bias(self, b, std):
        self.lib.eskf_set_bias(ctypes.byref(self.st),
                               (ctypes.c_float * 3)(*b), ctypes.c_float(std))

    def init_from_accel(self, a):
        self.lib.eskf_init_from_accel(ctypes.byref(self.st),
                                      (ctypes.c_float * 3)(*a))

    def predict(self, w, dt):
        self.lib.eskf_predict(ctypes.byref(self.st),
                              (ctypes.c_float * 3)(*w), ctypes.c_float(dt))

    def update_accel(self, a):
        return self.lib.eskf_update_accel(ctypes.byref(self.st),
                                          (ctypes.c_float * 3)(*a))

    def update_yaw(self, yaw, std):
        return self.lib.eskf_update_yaw(ctypes.byref(self.st),
                                        ctypes.c_float(yaw), ctypes.c_float(std))

    def quat(self):
        arr = (ctypes.c_float * 4)()
        self.lib.eskf_get_quat(ctypes.byref(self.st), arr)
        return tuple(arr)

    def bias(self):
        arr = (ctypes.c_float * 3)()
        self.lib.eskf_get_bias(ctypes.byref(self.st), arr)
        return tuple(arr)


# ---------------------------------------------------------- quaternion math

def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def qconj(q):
    return (q[0], -q[1], -q[2], -q[3])


def qnorm(q):
    n = math.sqrt(sum(c * c for c in q))
    return tuple(c / n for c in q)


def qexp(rv):
    theta = math.sqrt(rv[0] ** 2 + rv[1] ** 2 + rv[2] ** 2)
    if theta < 1e-12:
        return qnorm((1.0, 0.5 * rv[0], 0.5 * rv[1], 0.5 * rv[2]))
    s = math.sin(0.5 * theta) / theta
    return (math.cos(0.5 * theta), s * rv[0], s * rv[1], s * rv[2])


def euler_to_quat(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy)


def quat_to_euler_deg(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    s = max(-1.0, min(1.0, 2 * (w * y - z * x)))
    pitch = math.asin(s)
    yaw = math.atan2(2 * (x * y + w * z), 1 - 2 * (y * y + z * z))
    return (roll / DEG, pitch / DEG, yaw / DEG)


def world_error_deg(q_est, q_true):
    """Rotation vector (deg) of q_est * conj(q_true), in world axes.

    Components: [0] tilt error about world X, [1] about world Y (roll/pitch),
    [2] about world Z (yaw). Free of Euler-angle coupling.
    """
    e = qmul(q_est, qconj(q_true))
    if e[0] < 0:
        e = (-e[0], -e[1], -e[2], -e[3])
    v = e[1:]
    n = math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2)
    if n < 1e-15:
        return (0.0, 0.0, 0.0)
    angle = 2.0 * math.atan2(n, e[0])
    return tuple(angle * c / n / DEG for c in v)


def rotate(q, v):
    """R(q) v for body->world quaternion q."""
    w, x, y, z = q
    tx = 2 * (y * v[2] - z * v[1])
    ty = 2 * (z * v[0] - x * v[2])
    tz = 2 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + (y * tz - z * ty),
            v[1] + w * ty + (z * tx - x * tz),
            v[2] + w * tz + (x * ty - y * tx))


def rotate_inv(q, v):
    """R(q)^T v."""
    return rotate(qconj(q), v)


# ----------------------------------------------------------------- scenarios

class Static:
    name = "static"

    def omega(self, t):
        return (0.0, 0.0, 0.0)

    def lin_acc(self, t):
        return (0.0, 0.0, 0.0)


class Motion:
    """Smooth random motion built from sums of sinusoids (deterministic)."""
    name = "motion"

    def __init__(self, seed):
        rng = random.Random(seed)
        self.w_terms = []
        for _ in range(3):
            # per-axis peak 70 dps -> |w| <= ~121 dps
            weights = [rng.uniform(0.2, 1.0) for _ in range(4)]
            total = sum(weights)
            self.w_terms.append([(70.0 * DEG * wt / total,
                                  rng.uniform(0.3, 1.5),
                                  rng.uniform(0.0, 2 * math.pi)) for wt in weights])
        self.a_terms = []
        for _ in range(3):
            # per-axis peak 0.1 g linear acceleration disturbance
            weights = [rng.uniform(0.2, 1.0) for _ in range(3)]
            total = sum(weights)
            self.a_terms.append([(0.1 * wt / total,
                                  rng.uniform(0.5, 3.0),
                                  rng.uniform(0.0, 2 * math.pi)) for wt in weights])

    @staticmethod
    def _sum(terms, t):
        return sum(a * math.sin(2 * math.pi * f * t + p) for a, f, p in terms)

    def omega(self, t):
        return tuple(self._sum(terms, t) for terms in self.w_terms)

    def lin_acc(self, t):
        return tuple(self._sum(terms, t) for terms in self.a_terms)


# --------------------------------------------------------------- simulation

def simulate(scn, seed):
    """Returns (gyro samples @1 kHz, accel samples @200 Hz, truth quats)."""
    rng = random.Random(seed)
    q = euler_to_quat(*(c * DEG for c in INIT_RPY_DEG))
    gyro = [None] * N
    accel = [None] * (N // ACC_DECIM)
    truth = [None] * (N + 1)
    truth[0] = q
    for k in range(N):
        t = k * DT
        w = scn.omega(t + 0.5 * DT)
        gyro[k] = tuple(w[i] + BIAS_TRUE[i] + rng.gauss(0.0, GYRO_NOISE_SAMPLE)
                        for i in range(3))
        if k % ACC_DECIM == 0:
            la = scn.lin_acc(t)
            spec = (la[0], la[1], la[2] + 1.0)   # specific force, g units
            body = rotate_inv(q, spec)
            accel[k // ACC_DECIM] = tuple(body[i] + rng.gauss(0.0, ACC_NOISE_SAMPLE)
                                          for i in range(3))
        q = qnorm(qmul(q, qexp(tuple(c * DT for c in w))))
        truth[k + 1] = q
    return gyro, accel, truth


def yaw_measurements(truth, seed):
    rng = random.Random(seed)
    meas = {}
    step = int(round(YAW_MEAS_PERIOD / DT))
    for k in range(0, N, step):
        yaw_true = quat_to_euler_deg(truth[k + 1])[2] * DEG
        meas[k] = yaw_true + rng.gauss(0.0, YAW_MEAS_STD_DEG * DEG)
    return meas


def boot_calibration(gyro):
    """Mean gyro over the stationary start (static head only)."""
    s = [0.0, 0.0, 0.0]
    for k in range(BOOT_CAL_SAMPLES):
        for i in range(3):
            s[i] += gyro[k][i]
    return tuple(c / BOOT_CAL_SAMPLES for c in s)


# -------------------------------------------------------------- estimators

def integrate(q, w, dt):
    return qnorm(qmul(q, qexp(tuple(c * dt for c in w))))


def initial_attitude(lib, accel):
    f = CEskf(lib)
    f.init_from_accel(accel[0])
    return f.quat()


def run_gyro_only(gyro, q0, bias=(0.0, 0.0, 0.0)):
    q = q0
    out = [None] * (N + 1)
    out[0] = q
    for k in range(N):
        q = integrate(q, [gyro[k][i] - bias[i] for i in range(3)], DT)
        out[k + 1] = q
    return out


def run_mahony(gyro, accel, q0, bias=(0.0, 0.0, 0.0)):
    """Mahony filter with integral bias term (Madgwick-style signs).

    e = a_hat x v, v = R^T e3 (estimated gravity in body frame)
    w_corr = w_meas + Kp e + integ,  integ += Ki e dt  (integ = -bias_est)
    """
    q = q0
    integ = [-bias[0], -bias[1], -bias[2]]
    e = (0.0, 0.0, 0.0)
    out = [None] * (N + 1)
    out[0] = q
    for k in range(N):
        if k % ACC_DECIM == 0:
            a = accel[k // ACC_DECIM]
            n = math.sqrt(a[0] ** 2 + a[1] ** 2 + a[2] ** 2)
            ah = (a[0] / n, a[1] / n, a[2] / n)
            v = rotate_inv(q, (0.0, 0.0, 1.0))
            e = (ah[1] * v[2] - ah[2] * v[1],
                 ah[2] * v[0] - ah[0] * v[2],
                 ah[0] * v[1] - ah[1] * v[0])
            for i in range(3):
                integ[i] += MAHONY_KI * e[i] * ACC_DECIM * DT
        w = [gyro[k][i] + MAHONY_KP * e[i] + integ[i] for i in range(3)]
        q = integrate(q, w, DT)
        out[k + 1] = q
    return out


def run_eskf(lib, overrides, gyro, accel, boot_cal=None, yaw_meas=None, yaw_std=0.0):
    f = CEskf(lib, overrides)
    if boot_cal is not None:
        f.set_bias(boot_cal, BOOT_CAL_STD_DPS * DEG)
    f.init_from_accel(accel[0])
    est = [None] * (N + 1)
    bias = [None] * (N + 1)
    est[0] = f.quat()
    bias[0] = f.bias()
    for k in range(N):
        f.predict(gyro[k], DT)
        if k % ACC_DECIM == 0:
            f.update_accel(accel[k // ACC_DECIM])
        if yaw_meas is not None and k in yaw_meas:
            f.update_yaw(yaw_meas[k], yaw_std)
        est[k + 1] = f.quat()
        bias[k + 1] = f.bias()
    return est, bias


# ----------------------------------------------------------------- metrics

def errors(est, truth):
    """Per-record (t, tilt_x_err, tilt_y_err, yaw_err) in degrees (world frame)."""
    rows = []
    for k in range(REC, N + 1, REC):
        ex, ey, ez = world_error_deg(est[k], truth[k])
        rows.append((k * DT, ex, ey, ez))
    return rows


def rms(values):
    return math.sqrt(sum(v * v for v in values) / len(values)) if values else float("nan")


def window(rows, t0, t1):
    return [r for r in rows if t0 <= r[0] < t1]


def yaw_slope_deg_per_min(rows):
    """Least-squares slope of yaw error over the run, in deg/min."""
    ts = [r[0] / 60.0 for r in rows]
    ys = [r[3] for r in rows]
    tm = sum(ts) / len(ts)
    ym = sum(ys) / len(ys)
    num = sum((t - tm) * (y - ym) for t, y in zip(ts, ys))
    den = sum((t - tm) ** 2 for t in ts)
    return num / den


def summarize(name, rows):
    tail = window(rows, 30.0, 60.0 + 1e-9)
    tx = rms([r[1] for r in tail])
    ty = rms([r[2] for r in tail])
    tilt = math.sqrt(0.5 * (tx * tx + ty * ty))
    return {"name": name, "tx": tx, "ty": ty, "tilt": tilt,
            "yaw_drift": yaw_slope_deg_per_min(rows), "yaw_end": rows[-1][3]}


def bias_split(b_est, truth_q):
    """Bias error (dps) split into the part along body gravity direction
    (unobservable with an accelerometer-only reference) and the rest."""
    e = [(b_est[i] - BIAS_TRUE[i]) / DEG for i in range(3)]
    w, x, y, z = truth_q
    h = (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y))
    par = sum(e[i] * h[i] for i in range(3))
    perp = [e[i] - par * h[i] for i in range(3)]
    norm = math.sqrt(sum(c * c for c in e))
    return norm, par, math.sqrt(sum(c * c for c in perp))


def convergence_time(series, thresh):
    """First time after which the series stays below thresh (None if never)."""
    t_conv = None
    for t, v in series:
        if v < thresh:
            if t_conv is None:
                t_conv = t
        else:
            t_conv = None
    return t_conv


def print_table(title, summaries, extra=()):
    print("")
    print(title)
    print("  estimator              tilt X RMS  tilt Y RMS  tilt RMS   yaw drift   yaw err@60s")
    print("                         (deg, 30-60s)           (deg/min)   (deg)")
    for s in summaries:
        print("  %-22s %9.4f   %9.4f   %8.4f   %+9.3f   %+10.3f" %
              (s["name"], s["tx"], s["ty"], s["tilt"], s["yaw_drift"], s["yaw_end"]))
    for line in extra:
        print("  " + line)


# ------------------------------------------------------------------- main

def main():
    workdir = tempfile.mkdtemp(prefix="eskf_sim_")
    failures = []
    try:
        lib = load_library(build_library(workdir))
        eskf_default = {}
        eskf_motion = {"accel_noise_std": MOTION_ACCEL_STD_G}

        # ---- (a) static, with and without boot gyro calibration
        g, a, truth = simulate(Static(), seed=1)
        q_init = initial_attitude(lib, a)
        cal = boot_calibration(g)
        cal_err = [(cal[i] - BIAS_TRUE[i]) / DEG for i in range(3)]

        rows_gyro_raw = errors(run_gyro_only(g, q_init), truth)
        rows_gyro_cal = errors(run_gyro_only(g, q_init, cal), truth)
        rows_mah_cal = errors(run_mahony(g, a, q_init, cal), truth)
        est_nocal, bias_nocal = run_eskf(lib, eskf_default, g, a)
        est_cal, bias_cal = run_eskf(lib, eskf_default, g, a, boot_cal=cal)
        rows_nocal = errors(est_nocal, truth)
        rows_cal = errors(est_cal, truth)

        s_rows = [summarize("gyro-only (raw)", rows_gyro_raw),
                  summarize("gyro-only (boot cal)", rows_gyro_cal),
                  summarize("Mahony (boot cal)", rows_mah_cal),
                  summarize("ESKF (no boot cal)", rows_nocal),
                  summarize("ESKF (boot cal)", rows_cal)]

        n_nc, par_nc, perp_nc = bias_split(bias_nocal[-1], truth[-1])
        n_c, par_c, perp_c = bias_split(bias_cal[-1], truth[-1])
        bias_series_cal = []
        for k in range(REC, N + 1, REC):
            bias_series_cal.append((k * DT, bias_split(bias_cal[k], truth[k])[2]))
        t_conv = convergence_time(bias_series_cal, 0.1)
        print_table("[static] head still, |b| = 0.5 dps, ICM-45686 noise", s_rows, extra=[
            "boot cal estimate: bias error %+.4f %+.4f %+.4f dps (startup, 2 s average)" %
            tuple(cal_err),
            "ESKF bias error at 60 s  (no boot cal): norm %.4f, along-gravity %+.4f, observable %.4f dps" %
            (n_nc, par_nc, perp_nc),
            "ESKF bias error at 60 s  (boot cal):    norm %.4f, along-gravity %+.4f, observable %.4f dps" %
            (n_c, par_c, perp_c),
            "ESKF observable-bias convergence (boot cal, < 0.1 dps and stays): %s" %
            ("%.2f s" % t_conv if t_conv is not None else "not reached"),
            "Along-gravity bias and yaw are unobservable from an accelerometer; yaw drift is expected.",
        ])

        s_eskf_nc = s_rows[3]
        s_eskf_c = s_rows[4]
        for label, s in (("no boot cal", s_eskf_nc), ("boot cal", s_eskf_c)):
            if s["tx"] > 0.3 or s["ty"] > 0.3:
                failures.append("static ESKF (%s) tilt RMS (30-60 s) > 0.3 deg: %.4f / %.4f" %
                                (label, s["tx"], s["ty"]))
        if perp_nc > 0.1:
            failures.append("static ESKF (no boot cal) observable bias error > 0.1 dps: %.4f" % perp_nc)
        if perp_c > 0.1:
            failures.append("static ESKF (boot cal) observable bias error > 0.1 dps: %.4f" % perp_c)

        # Robustness: the same static check over 6 seeds (float32 firmware code).
        print("")
        print("[static robustness] pass = tilt RMS <= 0.3 deg and observable bias <= 0.1 dps")
        for label, use_cal in (("boot cal   ", True), ("no boot cal", False)):
            passed_seeds = []
            for seed in range(1, 7):
                g_s, a_s, truth_s = simulate(Static(), seed=seed)
                cal_s = boot_calibration(g_s) if use_cal else None
                est_s, bias_s = run_eskf(lib, eskf_default, g_s, a_s, boot_cal=cal_s)
                s_s = summarize("", errors(est_s, truth_s))
                _, _, perp_s = bias_split(bias_s[-1], truth_s[-1])
                ok = max(s_s["tx"], s_s["ty"]) <= 0.3 and perp_s <= 0.1
                passed_seeds.append("%d:%s" % (seed, "ok" if ok else "FAIL"))
            print("  ESKF %s  %s" % (label, "  ".join(passed_seeds)))

        # ---- (b) motion, no boot calibration (head is moving from t = 0)
        g, a, truth = simulate(Motion(seed=7), seed=2)
        q_init = initial_attitude(lib, a)
        max_w = 0.0
        max_tilt = 0.0
        scn = Motion(seed=7)
        for k in range(0, N, 10):
            max_w = max(max_w, math.sqrt(sum(c * c for c in scn.omega(k * DT))))
            max_tilt = max(max_tilt, abs(quat_to_euler_deg(truth[k])[1]))
        rows_g = errors(run_gyro_only(g, q_init), truth)
        rows_m = errors(run_mahony(g, a, q_init), truth)
        est_m, bias_m = run_eskf(lib, eskf_motion, g, a)
        rows_e = errors(est_m, truth)
        s_g = summarize("gyro-only", rows_g)
        s_m = summarize("Mahony", rows_m)
        s_e = summarize("ESKF", rows_e)
        n_m, par_m, perp_m = bias_split(bias_m[-1], truth[-1])
        print_table("[motion] random motion (peak %.0f dps), 0.1 g lin. accel, ESKF accel std %.2f g"
                    % (max_w / DEG, MOTION_ACCEL_STD_G), [s_g, s_m, s_e], extra=[
            "truth max |pitch| %.1f deg; ESKF bias error at 60 s: norm %.4f, observable %.4f dps" %
            (max_tilt, n_m, perp_m)])

        if s_e["tilt"] >= s_g["tilt"]:
            failures.append("motion ESKF tilt RMS (%.3f) not better than gyro-only (%.3f)" %
                            (s_e["tilt"], s_g["tilt"]))

        # ---- (c) motion + 10 Hz absolute yaw measurement (1 deg std)
        ym = yaw_measurements(truth, seed=3)
        est_y, _ = run_eskf(lib, eskf_motion, g, a, yaw_meas=ym,
                            yaw_std=YAW_MEAS_STD_DEG * DEG)
        rows_y = errors(est_y, truth)
        s_y = summarize("ESKF + yaw aid", rows_y)
        win = []
        for t0 in range(0, 60, 10):
            seg = window(rows_y, float(t0), float(t0 + 10))
            win.append("%2d-%2ds: max |yaw err| %.2f deg" %
                       (t0, t0 + 10, max(abs(r[3]) for r in seg)))
        print_table("[yaw] motion + 10 Hz yaw measurement (1 deg std)",
                    [s_g, s_e, s_y], extra=["ESKF + yaw aid, yaw error per 10 s window:"] +
                    ["  " + w for w in win])

    finally:
        shutil.rmtree(workdir, ignore_errors=True)

    print("")
    if failures:
        print("FAILED:")
        for msg in failures:
            print("  - " + msg)
        return 1
    print("ALL CHECKS PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())
