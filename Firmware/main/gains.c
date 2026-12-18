#include "gains.h"
#include "calibration.h"
#include <math.h>
#include <complex.h>
#include <string.h>

#define N 4 // largest matrix here: 3 plant states + the input, or + the PI's integral

static void mat_mul(float R[N][N], const float A[N][N], const float B[N][N])
{
    float T[N][N];
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++)
        {
            T[i][j] = 0.0f;
            for (int k = 0; k < N; k++)
                T[i][j] += A[i][k] * B[k][j];
        }
    memcpy(R, T, sizeof(T));
}

// E = exp(M): Taylor series of M / 2^8, squared 8 times
static void mat_exp(float E[N][N], const float M[N][N])
{
    const float scale = 1.0f / 256.0f;
    memset(E, 0, sizeof(float) * N * N);
    for (int i = 0; i < N; i++)
        E[i][i] = 1.0f;
    for (int k = 6; k >= 1; k--) // E = I + M/k E
    {
        mat_mul(E, M, E);
        for (int i = 0; i < N; i++)
            for (int j = 0; j < N; j++)
                E[i][j] = E[i][j] * scale / k + (i == j ? 1.0f : 0.0f);
    }
    for (int k = 0; k < 8; k++)
        mat_mul(E, E, E);
}

// Every pole of A inside the unit circle: A^1024 vanishes
static bool is_stable(const float A[N][N])
{
    float P[N][N], sum = 0.0f;
    memcpy(P, A, sizeof(P));
    for (int k = 0; k < 10; k++)
        mat_mul(P, P, P);
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++)
            sum += fabsf(P[i][j]);
    return sum < 1.0f; // false for inf and NaN too
}

// Small-signal model duty (switched IGBT) -> phase current, equal phases: x = [IL; V_load], x' = A x + B d, at the
// steady state with the design current in every phase and the load resistor R_LOAD_nom (the simulation's
// currentPlantSmallSignal). False: no steady state
static bool current_plant(const control_params_t *p, float V_source, float A[2][2], float B[2])
{
    const float n = PHASES_COUNT, R = R_LOAD_nom, L = p->L[0], RL = p->RL0;
#if PWM_MODE == PWM_MODE_COMPLEMENTARY
    const float VD = 0.0f; // synchronous leg
#else
    const float VD = p->VD0;
#endif
#if PWM_MODE == PWM_MODE_BUCK
    const float IL = fminf(IL_DESIGN, 0.6f * V_source / (n * R));          // reachable: V_load below 0.6 V_source
    const float a = (n * IL * R + RL * IL + VD) / (V_source + VD);         // duty
    const float a_i = 1.0f, a_v = 1.0f, b_i = V_source + VD, b_v = 0.0f;
#else
    const float IL = fmaxf(IL_DESIGN, 1.2f * V_source / (n * R));          // reachable: above the current at duty 0
    const float q = n * IL * R, e = V_source - RL * IL;
    const float a = (-VD + sqrtf(VD * VD + 4.0f * q * e)) / (2.0f * q);    // 1 - duty: a (q a + VD) = e
    const float a_i = a, a_v = a, b_i = q * a + VD, b_v = -n * IL;
#endif
    A[0][0] = -RL / L;
    A[0][1] = -a_i / L;
    A[1][0] = n * a_v / p->C;
    A[1][1] = -1.0f / (R * p->C);
    B[0] = b_i / L;
    B[1] = b_v / p->C;
    return a > 0.0f && a < 1.0f; // false for NaN too
}

// PI by frequency response (the simulation's current_control_gains, piGainsFrequencyResponse): crossover PI_FC_HZ with
// the PI's phase PI_PHASE_DEG there, on the plant + the sensor's RC filter, sampled at the control period with the duty
// held, and the Tustin integral of control_step.c
static bool gains_pi(const control_params_t *p, float V_source, float *Kp, float *Ti)
{
    float A[2][2], B[2];
    if (!(V_source >= V_SOURCE_MIN) || !current_plant(p, V_source, A, B))
        return false;

    // Sampled model, exp([A B; 0 0] Ts) = [Ad Bd; 0 1], states [IL, V_load, filtered IL]
    const float Ts = p->Ts, wf = 2.0f * (float)M_PI * F_SENSOR_HZ;
    const float M[N][N] = {{A[0][0] * Ts, A[0][1] * Ts, 0.0f, B[0] * Ts},
                           {A[1][0] * Ts, A[1][1] * Ts, 0.0f, B[1] * Ts},
                           {wf * Ts, 0.0f, -wf * Ts, 0.0f}};
    float E[N][N];
    mat_exp(E, M);

    // Response at the crossover, G = [0 0 1] (z I - Ad)^-1 Bd: the filter does not act back on the first two states
    const float wT = 2.0f * (float)M_PI * PI_FC_HZ * Ts;
    const float complex z = cosf(wT) + I * sinf(wT);
    const float complex a = z - E[0][0], d = z - E[1][1], det = a * d - E[0][1] * E[1][0];
    const float complex x0 = (d * E[0][3] + E[0][1] * E[1][3]) / det;
    const float complex x1 = (a * E[1][3] + E[1][0] * E[0][3]) / det;
    const float complex G = (E[2][0] * x0 + E[2][1] * x1 + E[2][3]) / (z - E[2][2]);

    const float phase = PI_PHASE_DEG * (float)M_PI / 180.0f, mag = 1.0f / cabsf(G);
    const float kp = mag * cosf(phase);
    const float ki = -mag * sinf(phase) / (0.5f * Ts / tanf(0.5f * wT));

    // Closed loop with the sampled PI: states + the PI's sum of the errors
    const float D = kp + 0.5f * ki * Ts;
    float Acl[N][N] = {{0.0f}};
    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
            Acl[i][j] = E[i][j] - (j == 2 ? E[i][3] * D : 0.0f);
        Acl[i][3] = E[i][3] * ki * Ts;
    }
    Acl[3][2] = -1.0f;
    Acl[3][3] = 1.0f;
    if (!is_stable(Acl))
        return false;

    *Kp = kp;
    *Ti = kp / ki;
    return true;
}

// Feedback linearization by pole placement: s^2 + Kp s + Ki with the damping FBL_ZETA and the settling time FBL_TS
// (Kp = 8 / ts, Ki = 16 / (zeta ts)^2), the same for every converter and voltage
static bool gains_fbl(float *Kp, float *Ti)
{
    *Kp = 8.0f / FBL_TS;
    *Ti = *Kp * (FBL_ZETA * FBL_TS) * (FBL_ZETA * FBL_TS) / 16.0f;
    return true;
}

bool current_gains(control_mode_t mode, const control_params_t *p, float V_source, float *Kp, float *Ti)
{
    *Kp = 0.0f;
    *Ti = 0.0f;
    switch (mode)
    {
    case CTRL_CASCADE:
        return gains_pi(p, V_source, Kp, Ti);
    case CTRL_FBLIN:
        return gains_fbl(Kp, Ti);
    default:
        return false;
    }
}
