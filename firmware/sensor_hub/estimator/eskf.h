/*
 * eskf.h - Error-State Kalman Filter (ESKF) for head orientation.
 *
 * Pure C99, single precision, no dynamic allocation, depends only on math.h.
 * Shared between the ESP32-S3 firmware and the host-side simulator in
 * tools/eskf_sim.py (built as a shared library with ctypes).
 *
 * Conventions (see eskf.c for the equations):
 *   - q = [w, x, y, z], Hamilton product, body->world rotation R(q).
 *   - Gyro output:  w_m = w_true + b + noise          [rad/s]
 *   - Accel output: a_m = R^T (a_lin_world + e3) + n  [g]
 *       i.e. at rest the accelerometer reads +1 g along the world up axis e3.
 *   - Error state x = [dtheta(3), db(3)]. Right perturbation:
 *       q_true = q (x) exp(dtheta),   b_true = b + db
 *   - Noise densities use the datasheet unit (rad/s/sqrt(Hz)). The filter
 *     models them as continuous white noise: Q = density^2 * dt per step.
 */
#ifndef ESKF_H
#define ESKF_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ESKF_PI       3.14159265358979323846f
#define ESKF_DEG2RAD (ESKF_PI / 180.0f)
#define ESKF_RAD2DEG (180.0f / ESKF_PI)

typedef struct {
    float gyro_noise_density;     /* rad/s/sqrt(Hz)                        */
    float gyro_bias_random_walk;  /* rad/s/sqrt(s)  (= rad/s^2/sqrt(Hz))   */
    float accel_noise_std;        /* g, std of one accel sample            */
    float accel_gate_g;           /* reject accel if | |a| - 1g | > gate   */
    float init_attitude_std_rad;  /* 1-sigma initial attitude error        */
    float init_bias_std_rad_s;    /* 1-sigma initial gyro bias error       */
} eskf_cfg_t;

typedef struct {
    float q[4];       /* nominal attitude [w,x,y,z], body->world, unit norm */
    float b[3];       /* nominal gyro bias (rad/s)                          */
    float P[6][6];    /* error-state covariance, order [dtheta, db]         */
    eskf_cfg_t cfg;
    uint32_t accel_updates;  /* accepted accelerometer updates              */
    uint32_t accel_rejects;  /* accelerometer updates removed by the gate   */
} eskf_t;

/* ICM-45686 defaults: gyro 3.8 mdps/sqrt(Hz), accel 70 ug/sqrt(Hz) sampled
 * for the 200 Hz accel update rate (sigma = 70e-6 * sqrt(200) g). Bias random
 * walk, gate and initial uncertainties are tuning values, not datasheet values. */
eskf_cfg_t eskf_cfg_icm45686_default(void);

/* Sets the initial state: identity attitude, zero bias, P from the init stds. */
void eskf_init(eskf_t *e, const eskf_cfg_t *cfg);

/* Sets the gyro bias estimate and its 1-sigma uncertainty, e.g. from a
 * stationary gyro average at boot. Attitude covariance is left unchanged. */
void eskf_set_bias(eskf_t *e, const float b_rad_s[3], float std_rad_s);

/* Sets the attitude from a static accelerometer sample (roll and pitch only,
 * yaw = 0). The bias and covariance are left unchanged. accel_g in g units. */
void eskf_init_from_accel(eskf_t *e, const float accel_g[3]);

/* Time update with one gyro sample (rad/s) over dt seconds. */
void eskf_predict(eskf_t *e, const float gyro_rad_s[3], float dt);

/* Accelerometer attitude update. Returns 1 if applied, 0 if gated or singular. */
int eskf_update_accel(eskf_t *e, const float accel_g[3]);

/* Scalar yaw (heading) update for magnetometer or camera-SLAM fusion.
 * yaw_meas_rad: absolute world yaw (ZYX convention). yaw_std_rad: 1-sigma.
 * Returns 1 if applied, 0 if skipped (near-vertical body x-axis). */
int eskf_update_yaw(eskf_t *e, float yaw_meas_rad, float yaw_std_rad);

void eskf_get_quat(const eskf_t *e, float q[4]);
void eskf_get_bias(const eskf_t *e, float b[3]);
/* Roll, pitch, yaw in degrees (ZYX intrinsic, body->world). */
void eskf_get_euler_deg(const eskf_t *e, float rpy_deg[3]);

#ifdef __cplusplus
}
#endif

#endif /* ESKF_H */
