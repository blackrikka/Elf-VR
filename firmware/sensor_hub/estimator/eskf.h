/*
 * eskf.h - Error-State Kalman Filter (ESKF) for head orientation.
 *
 * Pure C99. No dynamic allocation. Depends only on math.h and stdint.h.
 * Shared between the ESP32-S3 firmware and the host simulator
 * tools/eskf_sim.py (built as a shared library and called through ctypes).
 *
 * Conventions (derivations in eskf.c):
 *   - q = [w, x, y, z], Hamilton product, body->world rotation R(q).
 *   - Gyro output:  w_m = w_true + b_true + noise        [rad/s, body]
 *   - Accel output: a_m = R^T (a_lin_world + e3) + noise  [g, body]
 *       At rest the accelerometer reads +1 g along world up e3.
 *   - WORLD-FRAME (left) error: q_true = exp(dtheta) (x) q,  dtheta in world axes.
 *     Bias error: db = b_true - b.
 *   - Error state x = [dtheta (world, 3), db (body, 3)], covariance P 6x6.
 *   - Yaw (heading) is the world-z component of dtheta. An accelerometer has
 *     zero sensitivity to it, so it is never corrected by accel.
 *   - Noise densities use datasheet units (rad/s/sqrt(Hz)); the filter models
 *     them as continuous white noise, Q = density^2 * dt per step.
 *
 * REQUIRED STARTUP: call eskf_boot_calibrate() after a stationary period
 * (see the eskf_boot_cal_* functions). Without it the gyro bias starts at the
 * prior, and the yaw drift rate is up to the prior bias (2 dps by default).
 */
#ifndef ESKF_H
#define ESKF_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ESKF_PI       3.14159265358979323846f
#define ESKF_DEG2RAD (ESKF_PI / 180.0f)
#define ESKF_RAD2DEG (180.0f / ESKF_PI)

/* Covariance precision. Double by default: float32 P loses the 1e-9 tilt
 * variances next to the 0.1 rad^2 yaw prior (see README). Define
 * ESKF_FLOAT_COVARIANCE to build the float variant for comparison. */
#ifdef ESKF_FLOAT_COVARIANCE
typedef float eskf_cov_t;
#else
typedef double eskf_cov_t;
#endif

typedef struct {
    float gyro_noise_density;     /* rad/s/sqrt(Hz)                        */
    float gyro_bias_random_walk;  /* rad/s/sqrt(s)                         */
    float accel_noise_quiet;      /* g, accel std while the head is quiet  */
    float accel_noise_moving;     /* g, accel std otherwise                */
    float accel_gate_g;           /* reject accel if | |a| - 1g | > gate   */
    float quiet_gyro_rad_s;       /* quiet: | w - b | below this ...        */
    float quiet_accel_tol_g;      /* ... and | |a| - 1g | below this ...    */
    float quiet_hold_s;           /* ... for at least this long            */
    float init_attitude_std_rad;  /* 1-sigma prior, attitude (all axes)    */
    float init_bias_std_rad_s;    /* 1-sigma prior, gyro bias              */
} eskf_cfg_t;

typedef struct {
    float q[4];                   /* nominal attitude [w,x,y,z], body->world */
    float b[3];                   /* nominal gyro bias (rad/s)              */
    eskf_cov_t P[6][6];           /* error covariance [dtheta_w, db]        */
    eskf_cov_t P0[6];             /* prior variances: caps for diag(P)      */
    eskf_cfg_t cfg;
    uint8_t valid;                /* 0 after a divergence guard trip        */
    uint32_t accel_updates;       /* accepted accelerometer updates         */
    uint32_t accel_rejects;       /* accel updates removed by the gate      */
    uint32_t divergences;         /* guard trips since init                 */
    float quiet_run_s;            /* time the head has been quiet (s)       */
    uint8_t accel_norm_ok;        /* last accel sample had | |a|-1g | small */
} eskf_t;

/* Stationary-average accumulator for boot calibration. */
typedef struct {
    double gsum[3];
    double asum[3];
    uint32_t n;
} eskf_boot_cal_t;

/* Minimum samples for a valid boot calibration (1 s at 1 kHz). */
#define ESKF_BOOT_CAL_MIN_SAMPLES 1000u

/* ICM-45686 defaults: gyro 3.8 mdps/sqrt(Hz); accel 70 ug/sqrt(Hz) at the
 * 200 Hz update rate (sigma = 70e-6 * sqrt(200) g). Bias random walk, gate and
 * priors are tuning values. */
eskf_cfg_t eskf_cfg_icm45686_default(void);

/* Initial state: identity attitude, zero bias, P = diag(prior). valid = 1. */
void eskf_init(eskf_t *e, const eskf_cfg_t *cfg);

/* ---- boot calibration (REQUIRED at startup, head stationary) ----
 * Usage: eskf_boot_cal_reset(&c); for each sample: eskf_boot_cal_add(&c, g, a);
 *        then eskf_boot_calibrate(&e, &c) which returns 0 on success.
 * eskf_boot_calibrate sets the bias to the mean gyro reading with prior std
 * 0.1 dps, the attitude to the mean accel (roll/pitch; yaw = 0), resets P to
 * the prior, and sets valid = 1. Returns -1 if too few samples, or if the mean
 * accel magnitude is not within 0.05 g of 1 g (head not still). */
void eskf_boot_cal_reset(eskf_boot_cal_t *c);
void eskf_boot_cal_add(eskf_boot_cal_t *c, const float gyro_rad_s[3], const float accel_g[3]);
int eskf_boot_calibrate(eskf_t *e, const eskf_boot_cal_t *c);

/* Sets bias and its prior std directly (advanced; boot calibration preferred). */
void eskf_set_bias(eskf_t *e, const float b_rad_s[3], float std_rad_s);

/* Time update with one gyro sample (rad/s) over dt seconds. No-op if !valid. */
void eskf_predict(eskf_t *e, const float gyro_rad_s[3], float dt);

/* Accelerometer attitude update (roll/pitch only; yaw and the along-gravity
 * bias are constrained, see eskf.c). Returns 1 if applied, 0 if gated/skipped. */
int eskf_update_accel(eskf_t *e, const float accel_g[3]);

/* Absolute yaw update (magnetometer / camera SLAM). yaw_meas_rad is the world
 * yaw of the attitude, defined as 2*atan2(q_z, q_w) of the swing-twist
 * decomposition q = twist_z (x) swing (see eskf.c). This is the same function
 * the filter uses for its residual, so roll/pitch do not contaminate it.
 * Returns 1 if applied, 0 if skipped. */
int eskf_update_yaw(eskf_t *e, float yaw_meas_rad, float yaw_std_rad);

void eskf_get_quat(const eskf_t *e, float q[4]);
void eskf_get_bias(const eskf_t *e, float b[3]);
/* Roll, pitch, yaw in degrees (ZYX intrinsic). Yaw is relative to boot. */
void eskf_get_euler_deg(const eskf_t *e, float rpy_deg[3]);
int eskf_is_valid(const eskf_t *e);

#ifdef __cplusplus
}
#endif

#endif /* ESKF_H */
