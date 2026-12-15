#include "control_step.h"
#include "calibration.h"
#include "observer.h"
#include "model.h"
#include "optim.h"
#include <math.h>
#include <string.h>

_Static_assert(IL_OUT_MEAS == 0 || IL_OUT_MEAS == 1,
               "IL_OUT_MEAS must be 0 or 1.");
#if OPERATION_MODE == OP_MODE_INTEGRATED && VOLTAGE_CTRL != VOLTAGE_CTRL_OFF
#error "OP_MODE_INTEGRATED: the larger system gives IL_ref, use VOLTAGE_CTRL_OFF"
#endif

// ===== CONTROL MODE FUNCTIONS =====

static inline float clamp_val(float val, float val_min, float val_max)
{
    return fmaxf(fminf(val, val_max), val_min);
}

// Sign of d(driven duty)/d(current error) in every law: the driven duty raises IL in Boost (d_bot) and Buck (d_top),
// lowers it in the complementary mode (d_top; IL in the control direction, LV -> switch node)
#if PWM_MODE == PWM_MODE_COMPLEMENTARY
#define DUTY_DIR (-1.0f)
#else
#define DUTY_DIR (1.0f)
#endif

// Anti-windup (conditional integration): the integral of phase i stops only while the duty of the switch that is
// actually driven is at a limit and the error would push it further out. (Until 2026-12-10: d > DUTY_MIN &&
// d < DUTY_MAX, which froze the integral for good once the duty sat on a limit, e.g. duty 0 at start.)
static bool integrator_free(const float duty_bot[PHASES_COUNT], const float duty_top[PHASES_COUNT], float err, int i)
{
#if PWM_MODE == PWM_MODE_BOOST
    const float d = duty_bot[i]; // only the bottom switch is driven
#else // PWM_MODE_BUCK or PWM_MODE_COMPLEMENTARY: the top switch carries d (d_bot = 1 - d)
    const float d = duty_top[i];
#endif
    const float push = DUTY_DIR * err; // > 0: the integral raises the driven duty
    return !((d >= DUTY_MAX && push > 0.0f) || (d <= DUTY_MIN && push < 0.0f));
}

static void duty_open(float duty_bot[PHASES_COUNT], float duty_top[PHASES_COUNT], const float duty_cmd[PHASES_COUNT])
{
    for (int i = 0; i < PHASES_COUNT; i++)
    {
#if PWM_MODE == PWM_MODE_BOOST
        duty_bot[i] = duty_cmd[i];
        duty_top[i] = 0.0f;

        duty_bot[i] = clamp_val(duty_bot[i], DUTY_MIN, DUTY_MAX);
#elif PWM_MODE == PWM_MODE_BUCK
        duty_bot[i] = 0.0f;
        duty_top[i] = duty_cmd[i];
        duty_top[i] = clamp_val(duty_top[i], DUTY_MIN, DUTY_MAX);
#else // PWM_MODE == PWM_MODE_COMPLEMENTARY
        duty_top[i] = duty_cmd[i];
        duty_top[i] = clamp_val(duty_top[i], DUTY_MIN, DUTY_MAX);
        duty_bot[i] = 1.0f - duty_top[i];
#endif
    }
}

static void duty_cascade(float duty_bot[PHASES_COUNT], float duty_top[PHASES_COUNT], const float err_I[PHASES_COUNT],
                         const float int_err_I[PHASES_COUNT], float Kp_I, float Ti_I)
{
    for (int i = 0; i < PHASES_COUNT; i++)
    {
        float u_I = Kp_I * (err_I[i] + int_err_I[i] / Ti_I);
#if PWM_MODE == PWM_MODE_BOOST
        duty_bot[i] = u_I;
        duty_bot[i] = clamp_val(duty_bot[i], DUTY_MIN, DUTY_MAX);
#elif PWM_MODE == PWM_MODE_BUCK
        duty_top[i] = u_I;
        duty_top[i] = clamp_val(duty_top[i], DUTY_MIN, DUTY_MAX);
#else // PWM_MODE == PWM_MODE_COMPLEMENTARY
        // the PI acts on the low IGBT's duty u (raises IL): d_top = 1 - u (was d_top = u until 2026-12-10: unstable)
        duty_top[i] = 1.0f - u_I;
        duty_top[i] = clamp_val(duty_top[i], DUTY_MIN, DUTY_MAX);
        duty_bot[i] = 1.0f - duty_top[i];
#endif
    }
}

static void duty_fb_lin(float duty_bot[PHASES_COUNT], float duty_top[PHASES_COUNT], const float x[SIG_COUNT],
                        const float L[], const float theta_sys[][PARAMS_SYS_COUNT], const float err_IL[PHASES_COUNT],
                        const float int_err_IL[PHASES_COUNT], float Kp_I, float Ti_I,
                        float VI, float R_igbt, float R_diode)
{
    // Leg model (model.h leg_drops, with the devices since 2026-12-15; the complementary mode neglected VD until
    // then), solved for a (fraction of the period on HV) with IL' = u_IL:
    //   a = (N - L u_IL)/Den,  N = s V_Low - (R_L + r0) IL - v0,  Den = s V_High + (r1 - r0) IL + v1 - v0
    // (the sign of L u_IL was + until 2026-12-10: unstable). Boost: duty_bot = 1 - a; Buck, complementary: duty_top = a
#if PWM_MODE == PWM_MODE_BUCK
    const float s = -1.0f;
#else
    const float s = 1.0f;
#endif
    float V_Low = x[SIG_V_LOW];
    float V_High = x[SIG_V_HIGH];

    for (int i = 0; i < PHASES_COUNT; i++)
    {
        float IL = x[i];
        float u_IL = Kp_I * (err_IL[i] + int_err_IL[i] / Ti_I);
        float v0, r0, v1, r1;
        leg_drops(theta_sys[i][IDX_VD], VI, R_igbt, R_diode, &v0, &r0, &v1, &r1);
        float num = s * V_Low - (theta_sys[i][IDX_RL] + r0) * IL - v0;
        float den = s * V_High + (r1 - r0) * IL + v1 - v0;
        float a = (num - L[i] * u_IL) / den;
#if PWM_MODE == PWM_MODE_BOOST
        duty_bot[i] = clamp_val(1.0f - a, DUTY_MIN, DUTY_MAX);
#elif PWM_MODE == PWM_MODE_BUCK
        duty_top[i] = clamp_val(a, DUTY_MIN, DUTY_MAX);
#else // PWM_MODE == PWM_MODE_COMPLEMENTARY
        duty_top[i] = clamp_val(a, DUTY_MIN, DUTY_MAX);
        duty_bot[i] = 1 - duty_top[i];
#endif
    }
}

static float get_error(float signal, float reference)
{
    return reference - signal;
}

static void integrate_error_signal(float *integral,
                                   float signal,
                                   float prev_signal,
                                   float Ts)
{
#if INT_METHOD == INT_METHOD_FORWARD
    (void)signal;
    *integral += Ts * prev_signal;

#elif INT_METHOD == INT_METHOD_BACKWARD
    (void)prev_signal;
    *integral += Ts * signal;

#elif INT_METHOD == INT_METHOD_TUSTIN
    *integral += 0.5f * Ts * (signal + prev_signal);

#else
#error "Invalid INT_METHOD: use INT_METHOD_FORWARD, INT_METHOD_BACKWARD or INT_METHOD_TUSTIN"
#endif
}

#if VOLTAGE_CTRL == VOLTAGE_CTRL_PI_EQ
// Regulated voltage: the load's side (HV in Boost / complementary, LV in Buck)
static float get_voltage_error(const float x_hat[], float Vout_ref)
{
#if PWM_MODE == PWM_MODE_BUCK
    return get_error(x_hat[SIG_V_LOW], Vout_ref);
#else
    return get_error(x_hat[SIG_V_HIGH], Vout_ref);
#endif
}

// Load current at the reference, for the equilibrium current: the identified load at Vout_ref, else the present one
static float load_current_ref(const float x_hat[], const float theta_load[], float Vout_ref)
{
#if LOAD_ID == LOAD_ID_ON
    (void)x_hat;
    return theta_load[IDX_G] * Vout_ref + theta_load[IDX_IDC];
#elif PWM_MODE == PWM_MODE_BUCK
    (void)theta_load;
    (void)Vout_ref;
    float I_load = 0.0f;
    for (int i = 0; i < PHASES_COUNT; i++)
        I_load += x_hat[SIG_IL1 + i];
    return I_load;
#else
    (void)theta_load;
    (void)Vout_ref;
    return x_hat[SIG_I_HIGH];
#endif
}
#endif

// ===== PARAMETERS, STATE =====

void control_params_default(control_params_t *p)
{
    static const float R[SIG_COUNT] = R_MEAS;
    static const float Q_val[SIG_COUNT] = Q_VAL;
    static const float Q_dot[SIG_COUNT] = Q_DOT;

    memset(p, 0, sizeof(*p));
    p->Ts = 1.0f / CONTROL_RATE_HZ;
    for (int i = 0; i < PHASES_COUNT; i++)
        p->L[i] = L_nom;
    p->C = C_nom;
    p->RL0 = RL_nom;
    p->VD0 = VD_nom;
    p->VI = VI_nom;
    p->R_igbt = R_IGBT_nom;
    p->R_diode = R_DIODE_nom;
    p->Kp_pi = 0.0037620295938644f / 1000.0f; // tau = settling_time/4 (gains of 2026-11, not the control_design ones)
    p->Ti_pi = 5.789223840007358e-5f;
    p->Kp_fbl = 4.0f / 0.1f;                  // settling time 0.1 s
    p->Ti_fbl = 1000.0f;
    p->Kp_V = 0.0f; // placeholder (the voltage loop is not designed: #43); Kp_V = 0: IL_ref = IL_eq, the feed-forward
    p->Ti_V = 1.0f;
    memcpy(p->R_meas, R, sizeof(R));
    memcpy(p->Q_val, Q_val, sizeof(Q_val));
    memcpy(p->Q_dot, Q_dot, sizeof(Q_dot));
    p->plant_id = true;
    p->load_id = true;
}

void control_init(control_state_t *s, const control_params_t *p)
{
    memset(s, 0, sizeof(*s));
    for (int i = 0; i < PHASES_COUNT; i++)
    {
        s->theta_sys[i][IDX_RL] = p->RL0;
        s->theta_sys[i][IDX_VD] = p->VD0;
    }
    for (int i = 0; i < SIG_COUNT; i++) // KF covariances: p11 = p22 = 1, p12 = 0 for every signal (as the simulation)
    {
        s->p11[i] = 1.0f;
        s->p22[i] = 1.0f;
    }
}

// ===== ONE CONTROL PERIOD =====

void control_step(control_state_t *s, const control_params_t *p, const control_refs_t *r,
                  const float z_meas[Z_COUNT], telem_values_t *tv)
{
    const float C = p->C;
    float z[SIG_COUNT] = {0.0f}; // SIG_COUNT instead of Z_COUNT: the pseudo-measurement below
    memcpy(z, z_meas, sizeof(float) * Z_COUNT);

    // Estimate unmeasured states
    if (Z_COUNT < SIG_COUNT) // If I_HIGH is not measured, so we estimate it
    {
        z[SIG_I_HIGH] = model_estimate_i_high(s->x_hat, s->duty_bot, s->duty_top, s->x_dot_hat[SIG_V_HIGH], C);
    }

    // Kalman Filter Update; first period: the prediction starts at the measurement (from 0 the first derivative
    // estimate is ~z/Ts and the identification took its first, lasting Adam step on it; as the simulation)
    if (!s->started)
        memcpy(s->x_pred, z, sizeof(z));
    kf_update_states(s->x_pred, s->x_dot_pred, s->p11, s->p12, s->p22, z, p->R_meas, s->x_hat, s->x_dot_hat, SIG_COUNT);

    // Evaluate derivatives by model
    model_derivatives(s->x_dot_model, s->x_hat, s->duty_bot, s->duty_top, p->L, s->theta_sys, C,
                      model_load_current(s->x_hat, s->x_dot_hat, C), p->VI, p->R_igbt, p->R_diode);

    // Identify plant parameters (RL, VD)
#if PLANT_ID == PLANT_ID_ON
    if (p->plant_id && s->started) // not in the first period (no derivative estimate yet)
        plant_id_update(&s->plant_id_state, s->theta_sys, s->x_hat, s->x_dot_hat, s->duty_bot, s->duty_top, p->L,
                        p->VI, p->R_igbt, p->R_diode);
#endif

    // Identify load parameters (G, IDC)
#if LOAD_ID == LOAD_ID_ON
    if (p->load_id && s->started)
        load_id_update(&s->load_id_state, s->theta_load, s->x_hat, s->x_dot_hat, C);
#endif

    // Current reference: the I command, or the voltage loop (outer) in closed loop:
    // IL_ref = equilibrium current at Vout_ref + PI of the voltage error
    float IL_ref = r->IL_ref;
#if VOLTAGE_CTRL == VOLTAGE_CTRL_PI_EQ
    if (r->ctrl_mode != CTRL_OPEN)
    {
        const float err_V = get_voltage_error(s->x_hat, r->Vout_ref);
        integrate_error_signal(&s->int_err_V, err_V, s->err_V_ant, p->Ts);
        s->err_V_ant = err_V;
        const float IL_eq = model_IL_eq(s->theta_sys, load_current_ref(s->x_hat, s->theta_load, r->Vout_ref),
                                        s->x_hat[SIG_V_LOW], s->x_hat[SIG_I_HIGH], r->Vout_ref);
        IL_ref = IL_eq + p->Kp_V * (err_V + s->int_err_V / p->Ti_V);
    }
#endif
    s->IL_ref = IL_ref;

    for (int i = 0; i < PHASES_COUNT; i++)
    {
        s->err_I[i] = get_error(s->x_hat[SIG_IL1 + i], IL_ref);
        if (r->ctrl_mode != CTRL_OPEN && s->started)
        {
            if (integrator_free(s->duty_bot, s->duty_top, s->err_I[i], i))
            {
                integrate_error_signal(&s->int_err_I[i], s->err_I[i], s->err_I_ant[i], p->Ts);
            }
        }
        s->err_I_ant[i] = s->err_I[i];
    }

    // Compute duty based on selected mode
    switch ((control_mode_t)r->ctrl_mode)
    {
    case CTRL_OPEN:
        duty_open(s->duty_bot, s->duty_top, r->d_cmd);
        break;
    case CTRL_CASCADE:
        duty_cascade(s->duty_bot, s->duty_top, s->err_I, s->int_err_I, p->Kp_pi, p->Ti_pi);
        break;
    case CTRL_FBLIN:
        duty_fb_lin(s->duty_bot, s->duty_top, s->x_hat, p->L, s->theta_sys, s->err_I, s->int_err_I,
                    p->Kp_fbl, p->Ti_fbl, p->VI, p->R_igbt, p->R_diode);
        break;
    default:
        // Unknown mode -> Keep at 0
        break;
    }

    // Predict
    // Note that the prediction step does not depend on Z, so it's the same for load current even if it's not measured
    kf_predict_states(s->x_pred, s->x_dot_pred, s->x_hat, s->x_dot_hat, s->p11, s->p12, s->p22, p->Q_val, p->Q_dot,
                      p->Ts, SIG_COUNT);

    s->started = true;

    // Telemetry: every group's values this step knows (the SPI slave sends the ones selected)
    tv->state = (float)(PWM_MODE | (r->ctrl_mode & 0xF) << 2);
    memcpy(tv->z, z, sizeof(tv->z));
    memcpy(tv->x, s->x_hat, sizeof(tv->x));
    tv->IL_ref = IL_ref; // G3 (no meaning in open loop)
    memcpy(tv->duty_ctrl, s->duty_bot, sizeof(s->duty_bot));
    memcpy(tv->duty_ctrl + PHASES_COUNT, s->duty_top, sizeof(s->duty_top));
    memcpy(tv->d_cmd, r->d_cmd, sizeof(tv->d_cmd));
    memcpy(tv->x_pred, s->x_pred, sizeof(tv->x_pred));
    memcpy(tv->x_dot, s->x_dot_hat, sizeof(tv->x_dot));
    memcpy(tv->x_dot_model, s->x_dot_model, sizeof(tv->x_dot_model));
    memcpy(tv->theta_sys, s->theta_sys, sizeof(tv->theta_sys));
    memcpy(tv->theta_load, s->theta_load, sizeof(tv->theta_load));
    memcpy(tv->err_I, s->err_I, sizeof(tv->err_I));
    memcpy(tv->int_err_I, s->int_err_I, sizeof(tv->int_err_I));
    memcpy(tv->p11, s->p11, sizeof(tv->p11));
    memcpy(tv->p12, s->p12, sizeof(tv->p12));
    memcpy(tv->p22, s->p22, sizeof(tv->p22));
}
