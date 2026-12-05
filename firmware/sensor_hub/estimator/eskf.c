/*
 * eskf.c - Error-State Kalman Filter for head orientation (see eskf.h).
 *
 * ---------------------------------------------------------------------------
 * Model (world-frame / left error)
 * ---------------------------------------------------------------------------
 *   q_true = exp(dtheta) (x) q,   b_true = b + db
 *   nominal:  q (x) exp(w dt) with w = w_m - b (body rate, right multiplication)
 *   error x = [dtheta (world axes), db (body)], P = 6x6 covariance.
 *
 * Predict (gyro sample w_m, step dt, R = R(q) before the step):
 *   q        <- q (x) exp((w_m - b) dt)
 *   dtheta_{k+1} = dtheta_k - R_k db_k dt           (no [w]x term: F_thth = I)
 *   db_{k+1}     = db_k                             (random walk in Q)
 *   F = [ I   M ]   with M = -R dt        (sparse: only the coupling block)
 *       [ 0   I ]
 *   P <- F P F^T + Q,  Q = diag(sg^2 dt I, sbg^2 dt I)
 *   Explicit block form (X = M Pbt, T = M Pbb, all from the OLD P):
 *     Ptt += X + X^T + T M^T,   Ptb += T,   Pbb unchanged
 *
 * Accelerometer update (z = a/|a|, h = R^T e3 = third row of R):
 *   measurement noise R_m = (sigma_a / |a|)^2 I3
 *   y = z - h
 *   H = [ Rt [e3]x   0 ]  -> H_theta[i][0] = R[1][i], H_theta[i][1] = -R[0][i],
 *                            H_theta[i][2] = 0.  Column 2 (world z) is zero:
 *                            a rotation about world z leaves gravity unchanged.
 *   Constraints applied to the gain before the update (see below):
 *     (1) K row for dtheta_z (world yaw) is zeroed. It is unobservable from
 *         gravity, so an accel update must never move yaw. Only the observed
 *         tilt components of the gain are kept.
 *     (2) The bias update is projected orthogonal to h (body gravity):
 *         K_b <- (I - h h^T) K_b. The along-gravity bias component is
 *         unobservable with an accelerometer, since a body-z gyro bias about
 *         the gravity axis is equivalent to a world yaw drift.
 *   The gain K' = Pi K (Pi = projector above) is used in the Joseph form,
 *   so P stays positive semidefinite for any K'.
 *
 * Yaw update (absolute heading): yaw(exp(e) q) = yaw(q) + e_z exactly, so
 *   H = [0 0 1 | 0 0 0],  y = wrap(psi_meas - psi(q)).
 *   This update is NOT constrained: it is the only measurement that makes yaw
 *   and the along-gravity bias observable.
 *
 * Joseph update:  P <- (I - K H) P (I - K H)^T + K R K^T
 * Injection:      q <- exp(dtheta) (x) q,   b <- b + db
 * Reset (left error, after injection): delta_new = (I + [dtheta]x / 2) delta - dtheta
 *   so P_tt <- G P_tt G^T, P_tb <- G P_tb with G = I + [dtheta]x / 2.
 *
 * Numerics: P, K, S and all products are cov-precision (double by default).
 * Diagonal of P is floored at 1e-14 and capped at the prior after every
 * update. Divergence guard: NaN/inf, |b| > 5 dps, or non-positive diag(P)
 * sets valid = 0 (the caller re-runs boot calibration).
 *
 * Signs are checked numerically by tools/eskf_sim.py (accel and yaw updates
 * drive the error to zero in the scratch test used during development).
 */

#include "eskf.h"

#include <math.h>
#include <string.h>

typedef eskf_cov_t cov;

#define BIAS_LIMIT_RAD_S   (5.0f * ESKF_DEG2RAD)
#define BOOT_CAL_STD_RAD_S (0.1f * ESKF_DEG2RAD)
#define BOOT_CAL_ACCEL_TOL_G 0.05
#define P_DIAG_FLOOR ((cov)1e-14)

/* ------------------------------------------------------------- quaternions */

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
    /* exp(rv): rotation vector to unit quaternion. */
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
    quat_normalize(q);
}

static void rot_matrix(const float q[4], cov R[3][3])
{
    /* Body->world rotation matrix R(q). */
    cov w = q[0], x = q[1], y = q[2], z = q[3];
    R[0][0] = 1 - 2 * (y * y + z * z);
    R[0][1] = 2 * (x * y - w * z);
    R[0][2] = 2 * (x * z + w * y);
    R[1][0] = 2 * (x * y + w * z);
    R[1][1] = 1 - 2 * (x * x + z * z);
    R[1][2] = 2 * (y * z - w * x);
    R[2][0] = 2 * (x * z - w * y);
    R[2][1] = 2 * (y * z + w * x);
    R[2][2] = 1 - 2 * (x * x + y * y);
}

/* --------------------------------------------------------- small matrices */

static int inv_small(int m, cov A[3][3], cov Ai[3][3])
{
    /* Gauss-Jordan with partial pivoting, m <= 3. Returns 0 if singular. */
    cov a[3][6];
    int r, c, k;

    for (r = 0; r < m; r++) {
        for (c = 0; c < m; c++) {
            a[r][c] = A[r][c];
            a[r][m + c] = (r == c) ? (cov)1 : (cov)0;
        }
    }
    for (c = 0; c < m; c++) {
        int p = c;
        cov piv;
        for (r = c + 1; r < m; r++) {
            if (fabs((double)a[r][c]) > fabs((double)a[p][c])) p = r;
        }
        if (!(fabs((double)a[p][c]) > 0.0)) return 0;
        if (p != c) {
            for (k = 0; k < 2 * m; k++) {
                cov t = a[c][k]; a[c][k] = a[p][k]; a[p][k] = t;
            }
        }
        piv = 1 / a[c][c];
        for (k = 0; k < 2 * m; k++) a[c][k] *= piv;
        for (r = 0; r < m; r++) {
            if (r != c) {
                cov f = a[r][c];
                for (k = 0; k < 2 * m; k++) a[r][k] -= f * a[c][k];
            }
        }
    }
    for (r = 0; r < m; r++) {
        for (c = 0; c < m; c++) Ai[r][c] = a[r][m + c];
    }
    return 1;
}

static void p_symmetrize_clamp(eskf_t *e)
{
    int i, j;
    for (i = 0; i < 6; i++) {
        for (j = i + 1; j < 6; j++) {
            cov s = (cov)0.5 * (e->P[i][j] + e->P[j][i]);
            e->P[i][j] = s;
            e->P[j][i] = s;
        }
    }
    for (i = 0; i < 6; i++) {
        if (!(e->P[i][i] >= P_DIAG_FLOOR)) e->P[i][i] = P_DIAG_FLOOR;
        if (e->P[i][i] > e->P0[i]) e->P[i][i] = e->P0[i];
    }
}

/* Divergence guard. Trips on NaN/inf, |b| > 5 dps, or non-positive diag(P). */
static void health_check(eskf_t *e)
{
    int bad = 0;
    int i;
    double bn2 = 0.0;
    for (i = 0; i < 4; i++) if (!isfinite((double)e->q[i])) bad = 1;
    for (i = 0; i < 3; i++) {
        if (!isfinite((double)e->b[i])) bad = 1;
        bn2 += (double)e->b[i] * (double)e->b[i];
    }
    for (i = 0; i < 6; i++) {
        if (!(e->P[i][i] > 0)) bad = 1;
    }
    if (bn2 > (double)BIAS_LIMIT_RAD_S * (double)BIAS_LIMIT_RAD_S) bad = 1;
    if (bad) {
        e->valid = 0;
        e->divergences++;
    }
}

/* Shared measurement update, m <= 3 scalar-coupled rows.
 *   constrain != 0: apply the accel gain constraints (world-yaw row zeroed,
 *                   bias gain projected orthogonal to hb).
 */
static void kf_update(eskf_t *e, int m, cov H[3][6], const cov Rd[3],
                      const cov y[3], int constrain, const cov hb[3])
{
    cov PHt[6][3], S[3][3], Si[3][3], K[6][3];
    cov dx[6], A[6][6], AP[6][6], Pn[6][6];
    cov G[3][3], Gt[3][3];
    cov Ptt[3][3], Ptb[3][3];
    float dth[3], dq[4], qn[4];
    int i, j, k, l;

    /* PHt = P H^T */
    for (i = 0; i < 6; i++) {
        for (j = 0; j < m; j++) {
            cov s = 0;
            for (k = 0; k < 6; k++) s += e->P[i][k] * H[j][k];
            PHt[i][j] = s;
        }
    }
    /* S = H P H^T + R */
    for (j = 0; j < m; j++) {
        for (l = 0; l < m; l++) {
            cov s = 0;
            for (k = 0; k < 6; k++) s += H[j][k] * PHt[k][l];
            S[j][l] = s + ((j == l) ? Rd[j] : (cov)0);
        }
    }
    if (!inv_small(m, S, Si)) return;

    /* K = P H^T S^-1 */
    for (i = 0; i < 6; i++) {
        for (j = 0; j < m; j++) {
            cov s = 0;
            for (l = 0; l < m; l++) s += PHt[i][l] * Si[l][j];
            K[i][j] = s;
        }
    }

    if (constrain) {
        /* (1) world-yaw row of the attitude gain is zero. */
        for (j = 0; j < m; j++) K[2][j] = 0;
        /* (2) bias gain projected orthogonal to the body gravity direction. */
        for (j = 0; j < m; j++) {
            cov s = 0;
            for (i = 0; i < 3; i++) s += hb[i] * K[3 + i][j];
            for (i = 0; i < 3; i++) K[3 + i][j] -= hb[i] * s;
        }
    }

    /* dx = K y */
    for (i = 0; i < 6; i++) {
        cov s = 0;
        for (j = 0; j < m; j++) s += K[i][j] * y[j];
        dx[i] = s;
    }

    /* Joseph form: P = A P A^T + K R K^T,  A = I - K H */
    for (i = 0; i < 6; i++) {
        for (k = 0; k < 6; k++) {
            cov s = (i == k) ? (cov)1 : (cov)0;
            for (j = 0; j < m; j++) s -= K[i][j] * H[j][k];
            A[i][k] = s;
        }
    }
    for (i = 0; i < 6; i++) {
        for (k = 0; k < 6; k++) {
            cov s = 0;
            for (l = 0; l < 6; l++) s += A[i][l] * e->P[l][k];
            AP[i][k] = s;
        }
    }
    for (i = 0; i < 6; i++) {
        for (k = 0; k < 6; k++) {
            cov s = 0;
            for (l = 0; l < 6; l++) s += AP[i][l] * A[k][l];
            Pn[i][k] = s;
        }
    }
    for (i = 0; i < 6; i++) {
        for (k = 0; k < 6; k++) {
            cov s = 0;
            for (j = 0; j < m; j++) s += K[i][j] * Rd[j] * K[k][j];
            Pn[i][k] += s;
        }
    }
    memcpy(e->P, Pn, sizeof(Pn));

    /* Inject: q <- exp(dtheta) (x) q (left, world-frame error), b <- b + db */
    dth[0] = (float)dx[0];
    dth[1] = (float)dx[1];
    dth[2] = (float)dx[2];
    quat_exp(dth, dq);
    quat_mul(dq, e->q, qn);
    quat_normalize(qn);
    memcpy(e->q, qn, sizeof(qn));
    e->b[0] += (float)dx[3];
    e->b[1] += (float)dx[4];
    e->b[2] += (float)dx[5];

    /* Reset: G = I + [dtheta]x / 2 on the attitude block (see header comment).
     * Ptt <- G Ptt G^T,  Ptb <- G Ptb.  Pbb is unchanged. */
    G[0][0] = 1;            G[0][1] = -(cov)0.5 * dx[2]; G[0][2] = (cov)0.5 * dx[1];
    G[1][0] = (cov)0.5 * dx[2]; G[1][1] = 1;             G[1][2] = -(cov)0.5 * dx[0];
    G[2][0] = -(cov)0.5 * dx[1]; G[2][1] = (cov)0.5 * dx[0]; G[2][2] = 1;
    for (i = 0; i < 3; i++) for (j = 0; j < 3; j++) Gt[j][i] = G[i][j];
    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) {
            cov s = 0;
            for (k = 0; k < 3; k++) s += G[i][k] * e->P[k][3 + j];
            Ptb[i][j] = s;
        }
    }
    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) {
            cov s = 0;
            for (k = 0; k < 3; k++) s += G[i][k] * e->P[k][j];
            Ptt[i][j] = s;
        }
    }
    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) {
            cov s = 0;
            for (k = 0; k < 3; k++) s += Ptt[i][k] * Gt[k][j];
            e->P[i][j] = s;
        }
        for (j = 0; j < 3; j++) {
            e->P[i][3 + j] = Ptb[i][j];
        }
    }
    p_symmetrize_clamp(e);
    health_check(e);
}

/* -------------------------------------------------------------- public API */

eskf_cfg_t eskf_cfg_icm45686_default(void)
{
    eskf_cfg_t c;
    c.gyro_noise_density    = 3.8e-3f * ESKF_DEG2RAD;   /* 3.8 mdps/sqrt(Hz) */
    c.gyro_bias_random_walk = 1e-5f;                    /* tuning value     */
    /* Accel noise: quiet value = datasheet-scale noise, inflated to 0.01 g
     * (tuning value). Moving value (0.2 g) absorbs linear acceleration. */
    c.accel_noise_quiet     = 0.01f;
    c.accel_noise_moving    = 0.2f;
    c.accel_gate_g          = 0.1f;
    c.quiet_gyro_rad_s      = 3.0f * ESKF_DEG2RAD;
    c.quiet_accel_tol_g     = 0.02f;
    c.quiet_hold_s          = 0.25f;
    c.init_attitude_std_rad = 20.0f * ESKF_DEG2RAD;
    c.init_bias_std_rad_s   = 2.0f * ESKF_DEG2RAD;
    return c;
}

void eskf_init(eskf_t *e, const eskf_cfg_t *cfg)
{
    int i, j;
    cov pa = (cov)cfg->init_attitude_std_rad * (cov)cfg->init_attitude_std_rad;
    cov pb = (cov)cfg->init_bias_std_rad_s * (cov)cfg->init_bias_std_rad_s;

    memset(e, 0, sizeof(*e));
    e->cfg = *cfg;
    e->q[0] = 1.0f;
    for (i = 0; i < 6; i++) {
        for (j = 0; j < 6; j++) e->P[i][j] = 0;
        e->P0[i] = (i < 3) ? pa : pb;
        e->P[i][i] = e->P0[i];
    }
    e->valid = 1;
}

void eskf_set_bias(eskf_t *e, const float b_rad_s[3], float std_rad_s)
{
    int i, j;
    cov pb = (cov)std_rad_s * (cov)std_rad_s;
    for (i = 0; i < 3; i++) {
        e->b[i] = b_rad_s[i];
        for (j = 0; j < 6; j++) {
            e->P[3 + i][j] = 0;
            e->P[j][3 + i] = 0;
        }
        e->P[3 + i][3 + i] = pb;
    }
}

void eskf_boot_cal_reset(eskf_boot_cal_t *c)
{
    memset(c, 0, sizeof(*c));
}

void eskf_boot_cal_add(eskf_boot_cal_t *c, const float gyro_rad_s[3], const float accel_g[3])
{
    int i;
    for (i = 0; i < 3; i++) {
        c->gsum[i] += gyro_rad_s[i];
        c->asum[i] += accel_g[i];
    }
    c->n++;
}

int eskf_boot_calibrate(eskf_t *e, const eskf_boot_cal_t *c)
{
    double inv, ax, ay, az, amag;
    float a[3], g[3], q[4];
    float roll, pitch;
    int i, j;
    cov pbc = (cov)BOOT_CAL_STD_RAD_S * (cov)BOOT_CAL_STD_RAD_S;

    if (c->n < ESKF_BOOT_CAL_MIN_SAMPLES) return -1;
    inv = 1.0 / (double)c->n;
    ax = c->asum[0] * inv; ay = c->asum[1] * inv; az = c->asum[2] * inv;
    amag = sqrt(ax * ax + ay * ay + az * az);
    if (fabs(amag - 1.0) > BOOT_CAL_ACCEL_TOL_G) return -1;  /* not still */

    /* Attitude from mean gravity (inverse of a = R^T e3 with yaw = 0). */
    a[0] = (float)ax; a[1] = (float)ay; a[2] = (float)az;
    roll = atan2f(a[1], a[2]);
    pitch = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2]));
    euler_to_quat(roll, pitch, 0.0f, q);
    memcpy(e->q, q, sizeof(q));

    /* Gyro bias = mean gyro reading (stationary: w_m = b_true + noise). */
    for (i = 0; i < 3; i++) g[i] = (float)(c->gsum[i] * inv);
    for (i = 0; i < 3; i++) e->b[i] = g[i];

    /* Covariance back to the priors; bias prior tightened to 0.1 dps. */
    for (i = 0; i < 6; i++) {
        for (j = 0; j < 6; j++) e->P[i][j] = 0;
        e->P[i][i] = e->P0[i];
    }
    for (i = 3; i < 6; i++) e->P[i][i] = pbc;

    e->valid = 1;
    return 0;
}

void eskf_predict(eskf_t *e, const float gyro_rad_s[3], float dt)
{
    float w[3], rv[3], dq[4], qn[4];
    cov R[3][3], M[3][3], X[3][3], T[3][3], TT[3][3];
    cov sg2dt, sbg2dt;
    int i, j, k;

    if (!e->valid || !(dt > 0.0f)) return;

    /* Nominal: q <- q (x) exp((w_m - b) dt)  (body-frame increment) */
    w[0] = gyro_rad_s[0] - e->b[0];
    w[1] = gyro_rad_s[1] - e->b[1];
    w[2] = gyro_rad_s[2] - e->b[2];

    /* Quiet detector: gyro below threshold and accel norm close to 1 g
     * (accel_norm_ok comes from the last accel sample). */
    if (sqrtf(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]) < e->cfg.quiet_gyro_rad_s &&
        e->accel_norm_ok) {
        e->quiet_run_s += dt;
    } else {
        e->quiet_run_s = 0.0f;
    }

    rv[0] = w[0] * dt; rv[1] = w[1] * dt; rv[2] = w[2] * dt;
    quat_exp(rv, dq);
    quat_mul(e->q, dq, qn);
    quat_normalize(qn);

    /* Covariance: uses R(q) before the nominal step. M = -R dt. */
    rot_matrix(e->q, R);
    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) M[i][j] = -R[i][j] * (cov)dt;
    }
    memcpy(e->q, qn, sizeof(qn));

    /* X = M Pbt  (3x3),  T = M Pbb  (3x3) -- both from the OLD P */
    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) {
            cov sx = 0, st = 0;
            for (k = 0; k < 3; k++) {
                sx += M[i][k] * e->P[3 + k][j];
                st += M[i][k] * e->P[3 + k][3 + j];
            }
            X[i][j] = sx;
            T[i][j] = st;
        }
    }
    /* TT = T M^T  (= M Pbb M^T) */
    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) {
            cov s = 0;
            for (k = 0; k < 3; k++) s += T[i][k] * M[j][k];
            TT[i][j] = s;
        }
    }
    /* Ptt += X + X^T + TT;  Ptb += T;  Pbt = Ptb^T */
    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) {
            e->P[i][j] += X[i][j] + X[j][i] + TT[i][j];
            e->P[i][3 + j] += T[i][j];
            e->P[3 + j][i] = e->P[i][3 + j];
        }
    }

    /* Process noise (Q = density^2 dt). */
    sg2dt = (cov)e->cfg.gyro_noise_density * (cov)e->cfg.gyro_noise_density * (cov)dt;
    sbg2dt = (cov)e->cfg.gyro_bias_random_walk * (cov)e->cfg.gyro_bias_random_walk * (cov)dt;
    for (i = 0; i < 3; i++) {
        e->P[i][i] += sg2dt;
        e->P[3 + i][3 + i] += sbg2dt;
    }

    p_symmetrize_clamp(e);
    health_check(e);
}

int eskf_update_accel(eskf_t *e, const float a[3])
{
    cov n, sn, r2;
    cov R[3][3], h[3], z[3], y[3], Rd[3];
    cov H[3][6];
    int i;

    if (!e->valid) return 0;

    n = (cov)sqrt((double)a[0] * (double)a[0] + (double)a[1] * (double)a[1] +
                  (double)a[2] * (double)a[2]);
    e->accel_norm_ok = (fabs((double)(n - 1)) <= (double)e->cfg.quiet_accel_tol_g) ? 1 : 0;
    if (!(n >= 1e-3) || fabs((double)(n - 1)) > e->cfg.accel_gate_g) {
        e->accel_rejects++;
        return 0;
    }

    rot_matrix(e->q, R);
    for (i = 0; i < 3; i++) {
        h[i] = R[2][i];                  /* R^T e3 */
        z[i] = (cov)a[i] / n;
        y[i] = z[i] - h[i];
    }

    /* H_theta = R^T [e3]x; H_bias = 0 */
    for (i = 0; i < 3; i++) {
        H[i][0] = R[1][i];
        H[i][1] = -R[0][i];
        H[i][2] = 0;
        H[i][3] = 0; H[i][4] = 0; H[i][5] = 0;
    }

    /* Adaptive accel noise: quiet value only after the quiet hold time. */
    sn = (e->quiet_run_s >= e->cfg.quiet_hold_s) ? (cov)e->cfg.accel_noise_quiet
                                                 : (cov)e->cfg.accel_noise_moving;
    sn = sn / n;
    r2 = sn * sn;
    Rd[0] = r2; Rd[1] = r2; Rd[2] = r2;

    kf_update(e, 3, H, Rd, y, 1, h);
    e->accel_updates++;
    return 1;
}

int eskf_update_yaw(eskf_t *e, float yaw_meas_rad, float yaw_std_rad)
{
    cov H[3][6], Rd[3], y[3], hb[3] = {0, 0, 0};
    double yaw_est, innov;
    int i;

    if (!e->valid) return 0;

    /* Swing-twist world yaw: q = twist_z (x) swing, twist = normalize(w,0,0,z).
     * Equals the rotation about world z; the same function defines the
     * measurement (see eskf.h). Not the ZYX Euler yaw, which tilt changes. */
    yaw_est = 2.0 * atan2((double)e->q[3], (double)e->q[0]);
    innov = (double)yaw_meas_rad - yaw_est;
    innov = atan2(sin(innov), cos(innov));       /* wrap to (-pi, pi] */

    for (i = 0; i < 6; i++) H[0][i] = 0;
    H[0][2] = 1;                                  /* world-z error component */
    Rd[0] = (cov)yaw_std_rad * (cov)yaw_std_rad;
    Rd[1] = 0; Rd[2] = 0;
    y[0] = (cov)innov; y[1] = 0; y[2] = 0;
    /* Only row 0 is used (m = 1). */
    kf_update(e, 1, H, Rd, y, 0, hb);
    return 1;
}

void eskf_get_quat(const eskf_t *e, float q[4])
{
    q[0] = e->q[0]; q[1] = e->q[1]; q[2] = e->q[2]; q[3] = e->q[3];
}

void eskf_get_bias(const eskf_t *e, float b[3])
{
    b[0] = e->b[0]; b[1] = e->b[1]; b[2] = e->b[2];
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

int eskf_is_valid(const eskf_t *e)
{
    return e->valid ? 1 : 0;
}
