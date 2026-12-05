/*
 * eskf.c - Error-State Kalman Filter for head orientation (see eskf.h).
 *
 * Equations
 * ---------
 * Nominal state:  q (attitude, body->world), b (gyro bias).
 * Error state:    x = [dtheta; db], dtheta in the body frame (right perturbation):
 *                   q_true = q (x) exp(dtheta),  b_true = b + db
 *
 * Predict (gyro sample w_m, step dt):
 *   w     = w_m - b
 *   q    <- q (x) exp(w dt)                      (exp: rotation vector -> quat)
 *   F     = [ I - [w]x dt   -I dt ]
 *           [ 0              I    ]
 *   P    <- F P F^T + Q,   Q = diag(sigma_g^2 dt I3, sigma_bg^2 dt I3)
 *
 * Accel update (accel sample a, |a| in g):
 *   gate:  reject if | |a| - 1 | > accel_gate_g
 *   z      = a / |a|                             (measured gravity direction)
 *   h(q)   = R^T e3 = third row of R(q)          (predicted, body frame)
 *   y      = z - h
 *   H      = [ [h]x  0 ]                          (dh/d dtheta = [h]x, no bias term)
 *   R_meas = (sigma_a / |a|)^2 I3
 * Yaw update (scalar, world yaw psi = atan2(u_y, u_x), u = R e1):
 *   y      = wrap(psi_meas - psi(q))
 *   H      = [ (e1 x v)^T  0 ],  v = R^T g,  g = (-u_y, u_x, 0) / (u_x^2 + u_y^2)
 *   R_meas = yaw_std^2
 *
 * Both measurement updates share kf_update():
 *   S = H P H^T + R,  K = P H^T S^-1,  dx = K y
 *   P <- (I - K H) P (I - K H)^T + K R K^T          (Joseph form)
 *   q <- q (x) exp(dtheta),  b <- b + db            (inject)
 *   P <- G P G^T,  G = blkdiag(I - [dtheta]x / 2, I) (error-state reset)
 *
 * The Jacobian signs were checked against finite differences of
 * h(q (x) exp(eps)) and psi(q (x) exp(eps)); see tools/eskf_sim.py.
 */

#include "eskf.h"

#include <math.h>
#include <string.h>

/* ---------------------------------------------------------------- helpers */

static float wrap_pi(float a)
{
    /* Maps any angle to (-pi, pi]. */
    return atan2f(sinf(a), cosf(a));
}

static void quat_mul(const float a[4], const float b[4], float out[4])
{
    /* Hamilton product out = a (x) b. out must not alias a or b. */
    out[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
    out[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
    out[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
    out[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
}

static void quat_normalize(float q[4])
{
    float n = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (n > 0.0f) {
        float inv = 1.0f / n;
        q[0] *= inv; q[1] *= inv; q[2] *= inv; q[3] *= inv;
    }
}

static void quat_exp(const float rv[3], float q[4])
{
    /* exp(rv): rotation vector (axis * angle) to unit quaternion. */
    float theta = sqrtf(rv[0] * rv[0] + rv[1] * rv[1] + rv[2] * rv[2]);
    if (theta < 1e-6f) {
        q[0] = 1.0f;
        q[1] = 0.5f * rv[0];
        q[2] = 0.5f * rv[1];
        q[3] = 0.5f * rv[2];
        quat_normalize(q);
    } else {
        float half = 0.5f * theta;
        float s = sinf(half) / theta;
        q[0] = cosf(half);
        q[1] = s * rv[0];
        q[2] = s * rv[1];
        q[3] = s * rv[2];
    }
}

static void skew(const float v[3], float S[3][3])
{
    /* [v]x such that [v]x u = v x u. */
    S[0][0] = 0.0f;  S[0][1] = -v[2]; S[0][2] =  v[1];
    S[1][0] = v[2];  S[1][1] = 0.0f;  S[1][2] = -v[0];
    S[2][0] = -v[1]; S[2][1] = v[0];  S[2][2] = 0.0f;
}

static void euler_to_quat(float roll, float pitch, float yaw, float q[4])
{
    /* ZYX intrinsic: q = qz(yaw) (x) qy(pitch) (x) qx(roll). */
    float cr = cosf(0.5f * roll),  sr = sinf(0.5f * roll);
    float cp = cosf(0.5f * pitch), sp = sinf(0.5f * pitch);
    float cy = cosf(0.5f * yaw),   sy = sinf(0.5f * yaw);
    q[0] = cr * cp * cy + sr * sp * sy;
    q[1] = sr * cp * cy - cr * sp * sy;
    q[2] = cr * sp * cy + sr * cp * sy;
    q[3] = cr * cp * sy - sr * sp * cy;
}

static void gravity_body(const float q[4], float h[3])
{
    /* h = R^T e3 = third row of R(q). Equals body-frame up when at rest. */
    float w = q[0], x = q[1], y = q[2], z = q[3];
    h[0] = 2.0f * (x * z - w * y);
    h[1] = 2.0f * (y * z + w * x);
    h[2] = 1.0f - 2.0f * (x * x + y * y);
}

/* 6x6 helpers. Outputs must not alias inputs. */
static void mat6_mul(float A[6][6], float B[6][6], float C[6][6])
{
    int i, j, k;
    for (i = 0; i < 6; i++) {
        for (j = 0; j < 6; j++) {
            float s = 0.0f;
            for (k = 0; k < 6; k++) s += A[i][k] * B[k][j];
            C[i][j] = s;
        }
    }
}

static void mat6_mul_abt(float A[6][6], float B[6][6], float C[6][6])
{
    /* C = A * B^T */
    int i, j, k;
    for (i = 0; i < 6; i++) {
        for (j = 0; j < 6; j++) {
            float s = 0.0f;
            for (k = 0; k < 6; k++) s += A[i][k] * B[j][k];
            C[i][j] = s;
        }
    }
}

static void mat6_symmetrize(float P[6][6])
{
    int i, j;
    for (i = 0; i < 6; i++) {
        for (j = i + 1; j < 6; j++) {
            float s = 0.5f * (P[i][j] + P[j][i]);
            P[i][j] = s;
            P[j][i] = s;
        }
    }
}

/* Inverse of an m x m matrix (m <= 3) by Gauss-Jordan with partial pivoting.
 * Returns 0 if the matrix is singular. */
static int inv_small(int m, float A[3][3], float Ai[3][3])
{
    float a[3][6];
    int r, c, k;

    for (r = 0; r < m; r++) {
        for (c = 0; c < m; c++) {
            a[r][c] = A[r][c];
            a[r][m + c] = (r == c) ? 1.0f : 0.0f;
        }
    }

    for (c = 0; c < m; c++) {
        int p = c;
        float tmp;
        float piv;
        for (r = c + 1; r < m; r++) {
            if (fabsf(a[r][c]) > fabsf(a[p][c])) p = r;
        }
        if (fabsf(a[p][c]) < 1e-20f) return 0;
        if (p != c) {
            for (k = 0; k < 2 * m; k++) {
                tmp = a[c][k]; a[c][k] = a[p][k]; a[p][k] = tmp;
            }
        }
        piv = 1.0f / a[c][c];
        for (k = 0; k < 2 * m; k++) a[c][k] *= piv;
        for (r = 0; r < m; r++) {
            if (r != c) {
                float f = a[r][c];
                for (k = 0; k < 2 * m; k++) a[r][k] -= f * a[c][k];
            }
        }
    }

    for (r = 0; r < m; r++) {
        for (c = 0; c < m; c++) Ai[r][c] = a[r][m + c];
    }
    return 1;
}

/* Shared measurement update for m scalar-decoupled measurements (m <= 3).
 * H: m x 6 Jacobian w.r.t. [dtheta, db]; Rd: diagonal of R; y: innovation. */
static void kf_update(eskf_t *e, int m, float H[3][6],
                      float Rd[3], float y[3])
{
    float PHt[6][3];
    float S[3][3];
    float Si[3][3];
    float K[6][3];
    float dx[6];
    float A[6][6];
    float AP[6][6];
    float Pn[6][6];
    float G[6][6];
    float Gs[6][6];
    float dth[3];
    float dq[4];
    float qn[4];
    float Sk[3][3];
    int i, j, k, l;

    /* PHt = P H^T (6 x m) */
    for (i = 0; i < 6; i++) {
        for (j = 0; j < m; j++) {
            float s = 0.0f;
            for (k = 0; k < 6; k++) s += e->P[i][k] * H[j][k];
            PHt[i][j] = s;
        }
    }

    /* S = H P H^T + R (m x m) */
    for (j = 0; j < m; j++) {
        for (l = 0; l < m; l++) {
            float s = 0.0f;
            for (k = 0; k < 6; k++) s += H[j][k] * PHt[k][l];
            S[j][l] = s + ((j == l) ? Rd[j] : 0.0f);
        }
    }
    if (!inv_small(m, S, Si)) return;

    /* K = P H^T S^-1 (6 x m) */
    for (i = 0; i < 6; i++) {
        for (j = 0; j < m; j++) {
            float s = 0.0f;
            for (l = 0; l < m; l++) s += PHt[i][l] * Si[l][j];
            K[i][j] = s;
        }
    }

    /* State correction dx = K y */
    for (i = 0; i < 6; i++) {
        float s = 0.0f;
        for (j = 0; j < m; j++) s += K[i][j] * y[j];
        dx[i] = s;
    }

    /* Joseph form: P = A P A^T + K R K^T,  A = I - K H */
    for (i = 0; i < 6; i++) {
        for (k = 0; k < 6; k++) {
            float s = (i == k) ? 1.0f : 0.0f;
            for (j = 0; j < m; j++) s -= K[i][j] * H[j][k];
            A[i][k] = s;
        }
    }
    mat6_mul(A, e->P, AP);
    mat6_mul_abt(AP, A, Pn);
    for (i = 0; i < 6; i++) {
        for (k = 0; k < 6; k++) {
            float s = 0.0f;
            for (j = 0; j < m; j++) s += K[i][j] * Rd[j] * K[k][j];
            Pn[i][k] += s;
        }
    }

    /* Inject the error state into the nominal state. */
    dth[0] = dx[0]; dth[1] = dx[1]; dth[2] = dx[2];
    quat_exp(dth, dq);
    quat_mul(e->q, dq, qn);
    quat_normalize(qn);
    memcpy(e->q, qn, sizeof(qn));
    e->b[0] += dx[3];
    e->b[1] += dx[4];
    e->b[2] += dx[5];

    /* Error-state reset: G = I - [dtheta]x / 2 on the attitude block.
     * P <- G P G^T  (the error is now zero, its covariance is re-expressed). */
    skew(dth, Sk);
    for (i = 0; i < 6; i++) {
        for (k = 0; k < 6; k++) G[i][k] = (i == k) ? 1.0f : 0.0f;
    }
    for (i = 0; i < 3; i++) {
        for (k = 0; k < 3; k++) G[i][k] -= 0.5f * Sk[i][k];
    }
    mat6_mul(G, Pn, AP);
    mat6_mul_abt(AP, G, Gs);
    memcpy(e->P, Gs, sizeof(Gs));
    mat6_symmetrize(e->P);
}

/* ------------------------------------------------------------- public API */

eskf_cfg_t eskf_cfg_icm45686_default(void)
{
    eskf_cfg_t c;
    /* 3.8 mdps/sqrt(Hz) -> rad/s/sqrt(Hz) */
    c.gyro_noise_density    = 3.8e-3f * ESKF_DEG2RAD;
    /* Tuning value: random-walk of the gyro bias. */
    c.gyro_bias_random_walk = 1e-5f;
    /* 70 ug/sqrt(Hz) at the 200 Hz accel update rate. */
    c.accel_noise_std       = 70e-6f * sqrtf(200.0f);
    c.accel_gate_g          = 0.1f;
    c.init_attitude_std_rad = 20.0f * ESKF_DEG2RAD;
    c.init_bias_std_rad_s   = 2.0f * ESKF_DEG2RAD;
    return c;
}

void eskf_init(eskf_t *e, const eskf_cfg_t *cfg)
{
    int i, j;
    float pa = cfg->init_attitude_std_rad * cfg->init_attitude_std_rad;
    float pb = cfg->init_bias_std_rad_s * cfg->init_bias_std_rad_s;

    memset(e, 0, sizeof(*e));
    e->cfg = *cfg;
    e->q[0] = 1.0f;
    for (i = 0; i < 6; i++) {
        for (j = 0; j < 6; j++) e->P[i][j] = 0.0f;
    }
    for (i = 0; i < 3; i++) {
        e->P[i][i] = pa;
        e->P[3 + i][3 + i] = pb;
    }
}

void eskf_set_bias(eskf_t *e, const float b_rad_s[3], float std_rad_s)
{
    int i, j;
    float pb = std_rad_s * std_rad_s;
    for (i = 0; i < 3; i++) {
        e->b[i] = b_rad_s[i];
        for (j = 0; j < 6; j++) {
            e->P[3 + i][j] = 0.0f;
            e->P[j][3 + i] = 0.0f;
        }
        e->P[3 + i][3 + i] = pb;
    }
}

void eskf_init_from_accel(eskf_t *e, const float accel_g[3])
{
    /* Inverts a = R^T e3 for ZYX Euler angles with yaw = 0:
     *   a = (-sin(pitch), sin(roll) cos(pitch), cos(roll) cos(pitch)) */
    float n = sqrtf(accel_g[0] * accel_g[0] + accel_g[1] * accel_g[1] +
                    accel_g[2] * accel_g[2]);
    float roll, pitch;
    if (n < 1e-6f) return;
    roll = atan2f(accel_g[1], accel_g[2]);
    pitch = atan2f(-accel_g[0],
                   sqrtf(accel_g[1] * accel_g[1] + accel_g[2] * accel_g[2]));
    euler_to_quat(roll, pitch, 0.0f, e->q);
    quat_normalize(e->q);
}

void eskf_predict(eskf_t *e, const float gyro_rad_s[3], float dt)
{
    float w[3];
    float rv[3];
    float dq[4];
    float qn[4];
    float Sk[3][3];
    float F[6][6];
    float T[6][6];
    float Pn[6][6];
    float sg2dt, sbg2dt;
    int i, j;

    if (dt <= 0.0f) return;

    w[0] = gyro_rad_s[0] - e->b[0];
    w[1] = gyro_rad_s[1] - e->b[1];
    w[2] = gyro_rad_s[2] - e->b[2];

    /* Nominal attitude: q <- q (x) exp(w dt) */
    rv[0] = w[0] * dt;
    rv[1] = w[1] * dt;
    rv[2] = w[2] * dt;
    quat_exp(rv, dq);
    quat_mul(e->q, dq, qn);
    quat_normalize(qn);
    memcpy(e->q, qn, sizeof(qn));

    /* Error-state transition F */
    skew(w, Sk);
    for (i = 0; i < 6; i++) {
        for (j = 0; j < 6; j++) F[i][j] = (i == j) ? 1.0f : 0.0f;
    }
    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) F[i][j] -= Sk[i][j] * dt;
        F[i][3 + i] = -dt;
    }
    /* F is constant in the bias block (rows 3..5 = [0 I]). */

    /* P <- F P F^T + Q */
    mat6_mul(F, e->P, T);
    mat6_mul_abt(T, F, Pn);

    sg2dt = e->cfg.gyro_noise_density * e->cfg.gyro_noise_density * dt;
    sbg2dt = e->cfg.gyro_bias_random_walk * e->cfg.gyro_bias_random_walk * dt;
    for (i = 0; i < 3; i++) {
        Pn[i][i] += sg2dt;
        Pn[3 + i][3 + i] += sbg2dt;
    }
    mat6_symmetrize(Pn);
    memcpy(e->P, Pn, sizeof(Pn));
}

int eskf_update_accel(eskf_t *e, const float accel_g[3])
{
    float n, sn, r2;
    float z[3], h[3], y[3];
    float Sk[3][3];
    float H[3][6];
    float Rd[3];
    int i, j;

    n = sqrtf(accel_g[0] * accel_g[0] + accel_g[1] * accel_g[1] +
              accel_g[2] * accel_g[2]);
    if (n < 1e-3f || fabsf(n - 1.0f) > e->cfg.accel_gate_g) {
        e->accel_rejects++;
        return 0;
    }

    z[0] = accel_g[0] / n;
    z[1] = accel_g[1] / n;
    z[2] = accel_g[2] / n;
    gravity_body(e->q, h);
    y[0] = z[0] - h[0];
    y[1] = z[1] - h[1];
    y[2] = z[2] - h[2];

    /* H = [ [h]x  0 ] */
    skew(h, Sk);
    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) H[i][j] = Sk[i][j];
        H[i][3] = 0.0f;
        H[i][4] = 0.0f;
        H[i][5] = 0.0f;
    }

    sn = e->cfg.accel_noise_std / n;
    r2 = sn * sn;
    Rd[0] = r2;
    Rd[1] = r2;
    Rd[2] = r2;

    kf_update(e, 3, H, Rd, y);
    e->accel_updates++;
    return 1;
}

int eskf_update_yaw(eskf_t *e, float yaw_meas_rad, float yaw_std_rad)
{
    const float *q = e->q;
    float w = q[0], x = q[1], y = q[2], z = q[3];
    float R12, R13, R22, R23, R11, R21;
    float ux, uy, rho2, g0, g1;
    float v1, v2;
    float H[3][6];
    float Rd[3];
    float yy[3];
    float innov;
    int i;

    /* Rotation entries needed for u = R e1 and v = R^T g. */
    R11 = 1.0f - 2.0f * (y * y + z * z);
    R21 = 2.0f * (x * y + w * z);
    R12 = 2.0f * (x * y - w * z);
    R22 = 1.0f - 2.0f * (x * x + z * z);
    R13 = 2.0f * (x * z + w * y);
    R23 = 2.0f * (y * z - w * x);

    ux = R11;
    uy = R21;
    rho2 = ux * ux + uy * uy;
    if (rho2 < 1e-4f) return 0;  /* yaw undefined: body x nearly vertical */

    innov = wrap_pi(yaw_meas_rad - atan2f(uy, ux));

    /* d psi / d u = (-uy, ux, 0) / rho2 =: (g0, g1, 0) */
    g0 = -uy / rho2;
    g1 = ux / rho2;

    /* v = R^T g (body frame) */
    v1 = R12 * g0 + R22 * g1;
    v2 = R13 * g0 + R23 * g1;

    /* H_theta = (e1 x v)^T = (0, -v2, v1); no bias term. */
    for (i = 0; i < 6; i++) H[0][i] = 0.0f;
    H[0][1] = -v2;
    H[0][2] = v1;

    Rd[0] = yaw_std_rad * yaw_std_rad;
    Rd[1] = 0.0f;
    Rd[2] = 0.0f;
    yy[0] = innov;
    yy[1] = 0.0f;
    yy[2] = 0.0f;

    kf_update(e, 1, H, Rd, yy);
    return 1;
}

void eskf_get_quat(const eskf_t *e, float q[4])
{
    q[0] = e->q[0];
    q[1] = e->q[1];
    q[2] = e->q[2];
    q[3] = e->q[3];
}

void eskf_get_bias(const eskf_t *e, float b[3])
{
    b[0] = e->b[0];
    b[1] = e->b[1];
    b[2] = e->b[2];
}

void eskf_get_euler_deg(const eskf_t *e, float rpy_deg[3])
{
    float w = e->q[0], x = e->q[1], y = e->q[2], z = e->q[3];
    float s = 2.0f * (w * y - z * x);
    if (s > 1.0f) s = 1.0f;
    if (s < -1.0f) s = -1.0f;
    rpy_deg[0] = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y)) * ESKF_RAD2DEG;
    rpy_deg[1] = asinf(s) * ESKF_RAD2DEG;
    rpy_deg[2] = atan2f(2.0f * (x * y + w * z), 1.0f - 2.0f * (y * y + z * z)) * ESKF_RAD2DEG;
}
