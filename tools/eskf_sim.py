#!/usr/bin/env python3
"""ESKF validation simulator for the ELF VR sensor hub (round 2).

Builds firmware/sensor_hub/estimator/eskf.c into a temporary shared library
(outside the repository) and calls it through ctypes. Simulated IMU: ICM-45686
noise (gyro 1 kHz, accel 200 Hz). Estimators, all given the SAME startup:

  - gyro-only integration (boot-cal bias removed)
  - Mahony complementary filter (reference, pure Python, hand-picked gains)
  - ESKF (firmware C code, world-frame error, double-precision covariance)

Startup (identical for every estimator, stated in the output): the first 2 s
are stationary and averaged (eskf_boot_calibrate for ESKF; the same mean gyro
and mean accel for Mahony and gyro-only). Motion starts at t = 2 s.

Error metrics: world-frame rotation error q_est (x) conj(q_true) in degrees.
Tilt = x/y components (RMS over 30-60 s); yaw = z component (yaw@60 s).
Yaw (absolute) is the swing-twist world yaw 2*atan2(q_z, q_w), the same
function used by eskf_update_yaw.

Usage:
    python3 tools/eskf_sim.py                     # float64 covariance (default)
    python3 tools/eskf_sim.py --float-covariance  # informational float32 P
Exit status: 0 if every hard check passes (float variant is always 0).
"""
import argparse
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
ACC_DECIM = 5
FS_ACC = FS_GYRO / ACC_DECIM
N = 60000
REC = 10
BOOT_SAMPLES = 2000
START_S = 2.0                      # stationary startup before any motion
GYRO_NOISE_SAMPLE = 3.8e-3 * DEG * math.sqrt(FS_GYRO)
ACC_NOISE_SAMPLE = 70e-6 * math.sqrt(FS_ACC)
BIAS_TRUE = (0.3 * DEG, -0.4 * DEG, 0.0)
INIT_RPY_DEG = (8.0, -5.0, 0.0)
PRIOR_BIAS_DPS = 2.0
MOTION_CAL_NOTE = "startup: 2 s still, boot-cal for all estimators"
YAW_MEAS_STD_DEG = 1.0
YAW_MEAS_EVERY = 100               # 10 Hz
MAHONY_KP = 1.0                    # hand-picked reference gains, not tuned
MAHONY_KI = 0.1
SEEDS = list(range(1, 21))
SWEEP_MOVING_G = (0.1, 0.2, 0.3)

# ---------------------------------------------------------- acceptance limits
TILT_LIMIT_DEG = 0.3
YAW_DRIFT_LIMIT_DEG_MIN = 0.3
OBS_BIAS_LIMIT_DPS = 0.1
ALONG_BIAS_LIMIT_X_PRIOR = 1.5
NOCAL_MIN_PASS = 18
MOTION_TILT_RATIO = 1.5
MOTION_TILT_ABS_DEG = 1.0
MOTION_YAW_RATIO = 1.5
MOTION_YAW_MIN_PASS = 18
YAW_AID_BOUND_DEG = 1.0


# ----------------------------------------------------------- C library glue

class EskfCfg(ctypes.Structure):
    _fields_ = [("gyro_noise_density", ctypes.c_float),
                ("gyro_bias_random_walk", ctypes.c_float),
                ("accel_noise_quiet", ctypes.c_float),
                ("accel_noise_moving", ctypes.c_float),
                ("accel_gate_g", ctypes.c_float),
                ("quiet_gyro_rad_s", ctypes.c_float),
                ("quiet_accel_tol_g", ctypes.c_float),
                ("quiet_hold_s", ctypes.c_float),
                ("init_attitude_std_rad", ctypes.c_float),
                ("init_bias_std_rad_s", ctypes.c_float)]


class BootCal(ctypes.Structure):
    _fields_ = [("gsum", ctypes.c_double * 3),
                ("asum", ctypes.c_double * 3),
                ("n", ctypes.c_uint32)]


def make_state_type(cov_ctype):
    class EskfState(ctypes.Structure):
        _fields_ = [("q", ctypes.c_float * 4),
                    ("b", ctypes.c_float * 3),
                    ("P", (cov_ctype * 6) * 6),
                    ("P0", cov_ctype * 6),
                    ("cfg", EskfCfg),
                    ("valid", ctypes.c_uint8),
                    ("accel_updates", ctypes.c_uint32),
                    ("accel_rejects", ctypes.c_uint32),
                    ("divergences", ctypes.c_uint32),
                    ("quiet_run_s", ctypes.c_float),
                    ("accel_norm_ok", ctypes.c_uint8)]
    return EskfState


def build_library(workdir, float_cov):
    out = os.path.join(workdir, "libeskf.so")
    cmd = ["gcc", "-std=c99", "-O2", "-Wall", "-Wextra", "-Wpedantic",
           "-shared", "-fPIC", "-I", ESKF_DIR]
    if float_cov:
        cmd.append("-DESKF_FLOAT_COVARIANCE")
    cmd += [os.path.join(ESKF_DIR, "eskf.c"), "-lm", "-o", out]
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.stderr.strip():
        print("gcc output:\n" + res.stderr, file=sys.stderr)
    if res.returncode != 0:
        raise SystemExit("gcc failed to build eskf.c")
    return out


class Lib:
    def __init__(self, path, float_cov):
        self.cov_ctype = ctypes.c_float if float_cov else ctypes.c_double
        self.State = make_state_type(self.cov_ctype)
        lib = ctypes.CDLL(path)
        fp = ctypes.POINTER(ctypes.c_float)
        st = ctypes.POINTER(self.State)
        bc = ctypes.POINTER(BootCal)
        lib.eskf_cfg_icm45686_default.restype = EskfCfg
        lib.eskf_cfg_icm45686_default.argtypes = []
        lib.eskf_init.argtypes = [st, ctypes.POINTER(EskfCfg)]
        lib.eskf_init.restype = None
        lib.eskf_boot_cal_reset.argtypes = [bc]
        lib.eskf_boot_cal_reset.restype = None
        lib.eskf_boot_cal_add.argtypes = [bc, fp, fp]
        lib.eskf_boot_cal_add.restype = None
        lib.eskf_boot_calibrate.argtypes = [st, bc]
        lib.eskf_boot_calibrate.restype = ctypes.c_int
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
        lib.eskf_is_valid.argtypes = [st]
        lib.eskf_is_valid.restype = ctypes.c_int
        self.lib = lib


class CEskf:
    def __init__(self, L, overrides=None):
        self.L = L
        self.st = L.State()
        cfg = L.lib.eskf_cfg_icm45686_default()
        for name, value in (overrides or {}).items():
            setattr(cfg, name, value)
        L.lib.eskf_init(ctypes.byref(self.st), ctypes.byref(cfg))

    def boot_calibrate(self, gyro, accel):
        bc = BootCal()
        self.L.lib.eskf_boot_cal_reset(ctypes.byref(bc))
        for k in range(BOOT_SAMPLES):
            self.L.lib.eskf_boot_cal_add(ctypes.byref(bc),
                                         (ctypes.c_float * 3)(*gyro[k]),
                                         (ctypes.c_float * 3)(*accel[k // ACC_DECIM]))
        return self.L.lib.eskf_boot_calibrate(ctypes.byref(self.st), ctypes.byref(bc))

    def predict(self, w):
        self.L.lib.eskf_predict(ctypes.byref(self.st), (ctypes.c_float * 3)(*w),
                                ctypes.c_float(DT))

    def update_accel(self, a):
        return self.L.lib.eskf_update_accel(ctypes.byref(self.st), (ctypes.c_float * 3)(*a))

    def update_yaw(self, yaw, std):
        return self.L.lib.eskf_update_yaw(ctypes.byref(self.st), ctypes.c_float(yaw),
                                          ctypes.c_float(std))

    def quat(self):
        arr = (ctypes.c_float * 4)()
        self.L.lib.eskf_get_quat(ctypes.byref(self.st), arr)
        return tuple(arr)

    def bias(self):
        arr = (ctypes.c_float * 3)()
        self.L.lib.eskf_get_bias(ctypes.byref(self.st), arr)
        return tuple(arr)

    def valid(self):
        return bool(self.L.lib.eskf_is_valid(ctypes.byref(self.st)))

    def divergences(self):
        return self.st.divergences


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


def qz(angle):
    return (math.cos(0.5 * angle), 0.0, 0.0, math.sin(0.5 * angle))


def euler_to_quat(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy)


def world_error_deg(q_est, q_true):
    """Rotation vector (deg) of q_est (x) conj(q_true), world axes."""
    e = qmul(q_est, qconj(q_true))
    if e[0] < 0:
        e = (-e[0], -e[1], -e[2], -e[3])
    v = e[1:]
    n = math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2)
    if n < 1e-15:
        return (0.0, 0.0, 0.0)
    angle = 2.0 * math.atan2(n, e[0])
    return tuple(angle * c / n / DEG for c in v)


def yaw_twist(q):
    """World yaw of q = twist_z (x) swing, twist = normalize(w, 0, 0, z)."""
    return 2.0 * math.atan2(q[3], q[0])


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def rotate_inv(q, v):
    w, x, y, z = qconj(q)
    tx = 2 * (y * v[2] - z * v[1])
    ty = 2 * (z * v[0] - x * v[2])
    tz = 2 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + (y * tz - z * ty),
            v[1] + w * ty + (z * tx - x * tz),
            v[2] + w * tz + (x * ty - y * tx))


# ----------------------------------------------------------------- scenarios

class Static:
    def omega(self, t):
        return (0.0, 0.0, 0.0)

    def lin_acc(self, t):
        return (0.0, 0.0, 0.0)


class Motion:
    """Smooth random motion (sums of sinusoids), starting after START_S."""

    def __init__(self, seed):
        rng = random.Random(seed)
        self.w_terms = []
        for _ in range(3):
            weights = [rng.uniform(0.2, 1.0) for _ in range(4)]
            total = sum(weights)
            self.w_terms.append([(70.0 * DEG * wt / total, rng.uniform(0.3, 1.5),
                                  rng.uniform(0.0, 2 * math.pi)) for wt in weights])
        self.a_terms = []
        for _ in range(3):
            weights = [rng.uniform(0.2, 1.0) for _ in range(3)]
            total = sum(weights)
            self.a_terms.append([(0.1 * wt / total, rng.uniform(0.5, 3.0),
                                  rng.uniform(0.0, 2 * math.pi)) for wt in weights])

    @staticmethod
    def _sum(terms, t):
        return sum(a * math.sin(2 * math.pi * f * t + p) for a, f, p in terms)

    def omega(self, t):
        if t < START_S:
            return (0.0, 0.0, 0.0)
        return tuple(self._sum(terms, t - START_S) for terms in self.w_terms)

    def lin_acc(self, t):
        if t < START_S:
            return (0.0, 0.0, 0.0)
        return tuple(self._sum(terms, t - START_S) for terms in self.a_terms)


def simulate(scn, seed):
    rng = random.Random(seed)
    q = euler_to_quat(*(c * DEG for c in INIT_RPY_DEG))
    gyro = [None] * N
    accel = [None] * (N // ACC_DECIM)
    truth = [None] * (N + 1)
    truth[0] = q
    for k in range(N):
        t = k * DT
        w = scn.omega(t + 0.5 * DT)
        gyro[k] = tuple(w[i] + BIAS_TRUE[i] + rng.gauss(0.0, GYRO_NOISE_SAMPLE) for i in range(3))
        if k % ACC_DECIM == 0:
            la = scn.lin_acc(t)
            body = rotate_inv(q, (la[0], la[1], la[2] + 1.0))
            accel[k // ACC_DECIM] = tuple(body[i] + rng.gauss(0.0, ACC_NOISE_SAMPLE)
                                          for i in range(3))
        q = qnorm(qmul(q, qexp(tuple(c * DT for c in w))))
        truth[k + 1] = q
    return gyro, accel, truth


def yaw_measurements(truth, seed):
    rng = random.Random(seed)
    meas = {}
    for k in range(0, N, YAW_MEAS_EVERY):
        meas[k] = yaw_twist(truth[k + 1]) + rng.gauss(0.0, YAW_MEAS_STD_DEG * DEG)
    return meas


def boot_means(gyro, accel):
    g = [0.0, 0.0, 0.0]
    a = [0.0, 0.0, 0.0]
    for k in range(BOOT_SAMPLES):
        for i in range(3):
            g[i] += gyro[k][i]
    for k in range(BOOT_SAMPLES // ACC_DECIM):
        for i in range(3):
            a[i] += accel[k][i]
    n_a = BOOT_SAMPLES // ACC_DECIM
    return tuple(c / BOOT_SAMPLES for c in g), tuple(c / n_a for c in a)


def boot_attitude(mean_accel):
    """Roll/pitch from mean accel, yaw = 0 (same rule as eskf_boot_calibrate)."""
    a = mean_accel
    roll = math.atan2(a[1], a[2])
    pitch = math.atan2(-a[0], math.sqrt(a[1] ** 2 + a[2] ** 2))
    return euler_to_quat(roll, pitch, 0.0)


# -------------------------------------------------------------- estimators

def integrate(q, w, dt):
    return qnorm(qmul(q, qexp(tuple(c * dt for c in w))))


def run_gyro_only(gyro, q0, bias=(0.0, 0.0, 0.0)):
    q = q0
    out = [None] * (N + 1)
    out[0] = q
    for k in range(N):
        q = integrate(q, [gyro[k][i] - bias[i] for i in range(3)], DT)
        out[k + 1] = q
    return out


def run_mahony(gyro, accel, q0, bias=(0.0, 0.0, 0.0)):
    """Mahony with integral term; e = a_hat x v, v = R^T e3."""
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
            e = (ah[1] * v[2] - ah[2] * v[1], ah[2] * v[0] - ah[0] * v[2], ah[0] * v[1] - ah[1] * v[0])
            for i in range(3):
                integ[i] += MAHONY_KI * e[i] * ACC_DECIM * DT
        w = [gyro[k][i] + MAHONY_KP * e[i] + integ[i] for i in range(3)]
        q = integrate(q, w, DT)
        out[k + 1] = q
    return out


def run_eskf(L, overrides, gyro, accel, boot, yaw_meas=None, yaw_std=0.0):
    """Startup is identical for all estimators: same initial attitude; boot-cal
    (eskf_boot_calibrate) when boot is True, otherwise the bias keeps its prior."""
    f = CEskf(L, overrides)
    mean_g, mean_a = boot_means(gyro, accel)
    q0 = boot_attitude(mean_a)
    for i in range(4):
        f.st.q[i] = q0[i]
    if boot:
        rc = f.boot_calibrate(gyro, accel)
        assert rc == 0, "boot calibration failed"
    est = [None] * (N + 1)
    bias = [None] * (N + 1)
    est[0] = f.quat()
    bias[0] = f.bias()
    for k in range(N):
        f.predict(gyro[k])
        if k % ACC_DECIM == 0:
            f.update_accel(accel[k // ACC_DECIM])
        if yaw_meas is not None and k in yaw_meas:
            f.update_yaw(yaw_meas[k], yaw_std)
        est[k + 1] = f.quat()
        bias[k + 1] = f.bias()
    return est, bias, f


# ----------------------------------------------------------------- metrics

def errors(est, truth):
    rows = []
    for k in range(REC, N + 1, REC):
        ex, ey, ez = world_error_deg(est[k], truth[k])
        rows.append((k * DT, ex, ey, ez))
    return rows


def rms(values):
    return math.sqrt(sum(v * v for v in values) / len(values))


def yaw_slope_deg_per_min(rows):
    ts = [r[0] / 60.0 for r in rows]
    ys = [r[3] for r in rows]
    tm = sum(ts) / len(ts)
    ym = sum(ys) / len(ys)
    num = sum((t - tm) * (y - ym) for t, y in zip(ts, ys))
    den = sum((t - tm) ** 2 for t in ts)
    return num / den


def summarize(rows):
    tail = [r for r in rows if r[0] >= 30.0]
    tx = rms([r[1] for r in tail])
    ty = rms([r[2] for r in tail])
    return {"tx": tx, "ty": ty, "tilt": math.sqrt(0.5 * (tx * tx + ty * ty)),
            "yaw_drift": yaw_slope_deg_per_min(rows), "yaw_end": rows[-1][3],
            "yaw_max_after_10s": max(abs(r[3]) for r in rows if r[0] >= 10.0)}


def bias_split(b_est, truth_q):
    """(norm, along-gravity, observable-perpendicular) bias error in dps."""
    e = [(b_est[i] - BIAS_TRUE[i]) / DEG for i in range(3)]
    w, x, y, z = truth_q
    h = (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y))
    par = sum(e[i] * h[i] for i in range(3))
    perp = [e[i] - par * h[i] for i in range(3)]
    return (math.sqrt(sum(c * c for c in e)), par, math.sqrt(sum(c * c for c in perp)))


# ------------------------------------------------------------------ checks

class Checks:
    def __init__(self):
        self.lines = []
        self.failures = []

    def add(self, name, passed, total, detail="", need=None):
        need = total if need is None else need
        ok = passed >= need
        status = "PASS" if ok else "FAIL"
        self.lines.append("  [%s] %s: %d/%d %s" % (status, name, passed, total, detail))
        if not ok:
            self.failures.append("%s: %d/%d (need %d)" % (name, passed, total, need))


def yaw_aid_unit_test(L):
    """Deterministic: perfect tilt, 0.25 rad world-yaw offset, 10 Hz yaw updates
    with 1 deg std. Must be within 5 deg at 3 s and within 1 deg at 10 s."""
    results = []
    ok = True
    for roll_d, pitch_d in ((0.0, 0.0), (10.0, 0.0), (0.0, 20.0), (-15.0, 25.0)):
        rng = random.Random(4242)
        truth = euler_to_quat(roll_d * DEG, pitch_d * DEG, 0.0)
        est_q = qmul(qz(0.25), truth)                 # world-z offset, tilt exact
        f = CEskf(L, {})
        for i in range(4):
            f.st.q[i] = est_q[i]
        err3 = err10 = None
        for j in range(100):                          # 10 s at 10 Hz
            t = (j + 1) * 0.1
            f.update_yaw(yaw_twist(truth) + rng.gauss(0.0, YAW_MEAS_STD_DEG * DEG),
                         YAW_MEAS_STD_DEG * DEG)
            err = abs(world_error_deg(f.quat(), truth)[2])
            if abs(t - 3.0) < 1e-9:
                err3 = err
            if abs(t - 10.0) < 1e-9:
                err10 = err
        passed = err3 <= 5.0 and err10 <= 1.0
        ok = ok and passed
        results.append("    tilt (%5.1f, %5.1f) deg: |yaw err| at 3 s %.3f deg, at 10 s %.4f deg  %s"
                       % (roll_d, pitch_d, err3, err10, "ok" if passed else "FAIL"))
    print("UNIT TEST yaw update (perfect tilt, 0.25 rad yaw offset, 10 Hz, 1 deg std):")
    for line in results:
        print(line)
    print("  -> %s" % ("PASS" if ok else "FAIL"))
    return ok


def motion_runs(L, overrides, seeds):
    """Per seed: ESKF, Mahony and gyro-only, all with the same boot-cal startup."""
    out = []
    for s in seeds:
        g, a, truth = simulate(Motion(seed=100 + s), seed=2000 + s)
        mean_g, mean_a = boot_means(g, a)
        q0 = boot_attitude(mean_a)
        est_e, _, fe = run_eskf(L, overrides, g, a, boot=True)
        est_m = run_mahony(g, a, q0, mean_g)
        out.append((s, summarize(errors(est_e, truth)), summarize(errors(est_m, truth)),
                    fe.valid()))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--float-covariance", action="store_true",
                    help="informational: build the covariance in float32")
    args = ap.parse_args()
    float_cov = args.float_covariance
    checks = Checks()

    workdir = tempfile.mkdtemp(prefix="eskf_sim_")
    try:
        L = Lib(build_library(workdir, float_cov), float_cov)
        print("covariance: %s" % ("float32 (INFORMATIONAL)" if float_cov else "float64"))
        print("startup: %s" % MOTION_CAL_NOTE)
        unit_ok = yaw_aid_unit_test(L)
        if not unit_ok:
            checks.failures.append("yaw unit test")

        # ---- static, seed 1 detail
        g, a, truth = simulate(Static(), seed=1)
        mean_g, mean_a = boot_means(g, a)
        q0 = boot_attitude(mean_a)
        est_c, bias_c, fc = run_eskf(L, {}, g, a, boot=True)
        est_n, bias_n, fn = run_eskf(L, {}, g, a, boot=False)
        print("\n[static, seed 1] world-frame errors, deg (30-60 s RMS; yaw drift deg/min)")
        for name, est in (("gyro-only (boot cal)", run_gyro_only(g, q0, mean_g)),
                          ("Mahony (boot cal)", run_mahony(g, a, q0, mean_g)),
                          ("ESKF (no boot cal)", est_n), ("ESKF (boot cal)", est_c)):
            s = summarize(errors(est, truth))
            print("  %-22s tilt %.4f  yaw drift %+8.3f  yaw@60s %+9.3f" %
                  (name, s["tilt"], s["yaw_drift"], s["yaw_end"]))
        nb, par, perp = bias_split(bias_c[-1], truth[-1])
        print("  ESKF boot-cal bias err at 60 s: norm %.4f, along %+.4f, observable %.4f dps"
              % (nb, par, perp))
        nb, par, perp = bias_split(bias_n[-1], truth[-1])
        print("  ESKF no-cal   bias err at 60 s: norm %.4f, along %+.4f, observable %.4f dps"
              % (nb, par, perp))

        # ---- static acceptance, 20 seeds
        cal_pass = 0
        cal_rows = []
        nocal_pass = 0
        nocal_rows = []
        for s in SEEDS:
            g, a, truth = simulate(Static(), seed=s)
            est_c, bias_c, fc = run_eskf(L, {}, g, a, boot=True)
            sc = summarize(errors(est_c, truth))
            _, _, perp_c = bias_split(bias_c[-1], truth[-1])
            ok_c = (sc["tilt"] <= TILT_LIMIT_DEG and abs(sc["yaw_drift"]) <= YAW_DRIFT_LIMIT_DEG_MIN
                    and perp_c <= OBS_BIAS_LIMIT_DPS and fc.valid())
            cal_pass += ok_c
            cal_rows.append((s, sc["tilt"], sc["yaw_drift"], perp_c))

            est_n, bias_n, fn = run_eskf(L, {}, g, a, boot=False)
            sn = summarize(errors(est_n, truth))
            _, par_n, perp_n = bias_split(bias_n[-1], truth[-1])
            diverged = (not fn.valid()) or fn.divergences() > 0
            ok_n = (not diverged and abs(par_n) <= ALONG_BIAS_LIMIT_X_PRIOR * PRIOR_BIAS_DPS
                    and perp_n <= OBS_BIAS_LIMIT_DPS)
            nocal_pass += ok_n
            nocal_rows.append((s, sn["tilt"], sn["yaw_drift"], par_n, perp_n))

        checks.add("static boot-cal: tilt<=0.3, |yaw drift|<=0.3 deg/min, obs bias<=0.1 dps",
                   cal_pass, len(SEEDS))
        checks.lines.append("    seed  tilt(deg)  yaw_drift(deg/min)  obs_bias(dps)")
        for s, t, y, p in cal_rows:
            checks.lines.append("    %4d  %8.4f  %+14.4f  %10.4f" % (s, t, y, p))
        checks.add("static no-boot-cal: no divergence, |along bias|<=1.5x prior, obs<=0.1 dps",
                   nocal_pass, len(SEEDS), need=NOCAL_MIN_PASS)
        checks.lines.append("    seed  tilt(deg)  yaw_drift(deg/min)  along(dps)  obs(dps)")
        for s, t, y, pa, po in nocal_rows:
            checks.lines.append("    %4d  %8.4f  %+14.4f  %+10.4f  %8.4f" % (s, t, y, pa, po))

        # ---- motion, boot-cal for ESKF and Mahony (and gyro-only reference)
        runs = motion_runs(L, {}, SEEDS)
        tilt_le_ratio = sum(1 for _, se, sm, _ in runs if se["tilt"] <= MOTION_TILT_RATIO * sm["tilt"])
        tilt_le_abs = sum(1 for _, se, _, _ in runs if se["tilt"] <= MOTION_TILT_ABS_DEG)
        tilt_both = sum(1 for _, se, sm, _ in runs
                        if se["tilt"] <= MOTION_TILT_RATIO * sm["tilt"]
                        and se["tilt"] <= MOTION_TILT_ABS_DEG)
        yaw_ok = sum(1 for _, se, sm, _ in runs
                     if abs(se["yaw_end"]) <= MOTION_YAW_RATIO * abs(sm["yaw_end"]))
        checks.add("motion: ESKF tilt RMS <= 1.5 x Mahony AND <= 1.0 deg",
                   tilt_both, len(SEEDS))
        checks.lines.append("      (tilt <= 1.5x Mahony: %d/20; tilt <= 1.0 deg: %d/20)"
                            % (tilt_le_ratio, tilt_le_abs))
        checks.add("motion: |ESKF yaw@60s| <= 1.5 x |Mahony yaw@60s|",
                   yaw_ok, len(SEEDS), need=MOTION_YAW_MIN_PASS)
        checks.lines.append("    seed  ESKF tilt  Mahony tilt  ESKF yaw@60  Mahony yaw@60")
        for s, se, sm, valid in runs:
            checks.lines.append("    %4d  %9.4f  %11.4f  %+11.3f  %+13.3f" %
                                (s, se["tilt"], sm["tilt"], se["yaw_end"], sm["yaw_end"]))

        # ---- yaw aid (motion + 10 Hz absolute yaw), ESKF boot-cal
        yaw_worst = []
        for s in SEEDS:
            g, a, truth = simulate(Motion(seed=100 + s), seed=2000 + s)
            ym = yaw_measurements(truth, seed=3000 + s)
            est_y, _, _ = run_eskf(L, {}, g, a, boot=True, yaw_meas=ym,
                                   yaw_std=YAW_MEAS_STD_DEG * DEG)
            yaw_worst.append((s, summarize(errors(est_y, truth))["yaw_max_after_10s"]))
        yaw_bounded = sum(1 for _, m in yaw_worst if m <= YAW_AID_BOUND_DEG)
        checks.add("yaw aid: max |yaw err| after 10 s <= 1.0 deg", yaw_bounded, len(SEEDS),
                   "worst %.3f deg" % max(m for _, m in yaw_worst))
        checks.lines.append("    worst per seed: " + ", ".join(
            "%d:%.2f" % (s, m) for s, m in yaw_worst))

        # ---- sweep of moving accel noise (informational; default 0.2 g set before running)
        print("\nSWEEP accel_noise_moving (motion, ESKF boot-cal, 20 seeds, informational)")
        print("  %-8s %-18s %-20s %-18s %-18s" % ("sigma_g", "tilt mean/max deg",
              "yaw@60 |mean|/max", "tilt<=1.5xM & 1.0", "|yaw|<=1.5xM"))
        for sig in SWEEP_MOVING_G:
            sweep_runs = motion_runs(L, {"accel_noise_moving": sig}, SEEDS)
            tilts = [se["tilt"] for _, se, _, _ in sweep_runs]
            yaws = [abs(se["yaw_end"]) for _, se, _, _ in sweep_runs]
            both = sum(1 for _, se, sm, _ in sweep_runs
                       if se["tilt"] <= MOTION_TILT_RATIO * sm["tilt"] and se["tilt"] <= MOTION_TILT_ABS_DEG)
            yok = sum(1 for _, se, sm, _ in sweep_runs
                      if abs(se["yaw_end"]) <= MOTION_YAW_RATIO * abs(sm["yaw_end"]))
            print("  %-8.2f %-18s %-20s %-18s %-18s" % (
                sig, "%.3f/%.3f" % (sum(tilts) / len(tilts), max(tilts)),
                "%.2f/%.2f" % (sum(yaws) / len(yaws), max(yaws)),
                "%d/20" % both, "%d/20" % yok))
    finally:
        shutil.rmtree(workdir, ignore_errors=True)

    print("")
    print("ACCEPTANCE (%s covariance)" % ("float32 - INFORMATIONAL" if float_cov else "float64"))
    for line in checks.lines:
        print(line)
    print("")
    if checks.failures:
        print("FAILED: " + "; ".join(checks.failures))
        return 0 if float_cov else 1
    print("ALL ACCEPTANCE CHECKS PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())
