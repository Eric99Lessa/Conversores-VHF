/*
 * MEX gateway of the firmware's control core (Firmware/main/control_step.c): the code that runs on the ESP32, one
 * control period per call. Built by build_firmware_control.m, one binary per PWM mode and control rate (the
 * firmware's compile-time choices); called by firmware_control_task.m.
 *
 *   fw('init', P)     reset the state; P: struct of control_params_t fields (missing ones: control_params_default,
 *                     the firmware's values). L, R_meas, Q_val, Q_dot are vectors.
 *   [duty_bot, duty_top, tv] = fw('step', z, ctrl_mode, IL_ref, d_cmd, Vout_ref)
 *                     z: Z_COUNT measurements (control direction), d_cmd: PHASES_COUNT duties (firmware D
 *                     command); duty_bot / duty_top: the duties written to the PWM; tv: the telemetry values
 *                     (struct, telem_values_t fields; t_exec_us, t_period_us, duty (MCPWM read-back), adc_raw
 *                     are hardware and stay 0).
 */
#include "mex.h"
#include <string.h>
#include "control_step.h"

static control_params_t s_params;
static control_state_t s_state;
static bool s_ready = false;

static void get_field(const mxArray *P, const char *name, float *dst, size_t n)
{
    const mxArray *f = mxGetField(P, 0, name);
    if (f == NULL)
        return; // keep the default
    if (!mxIsDouble(f) && !mxIsLogical(f))
        mexErrMsgIdAndTxt("firmware_control:param", "Field %s must be double or logical.", name);
    if (mxGetNumberOfElements(f) != n)
        mexErrMsgIdAndTxt("firmware_control:param", "Field %s must have %d elements.", name, (int)n);
    if (mxIsLogical(f))
    {
        const mxLogical *v = mxGetLogicals(f);
        for (size_t i = 0; i < n; i++)
            dst[i] = v[i] ? 1.0f : 0.0f;
    }
    else
    {
        const double *v = mxGetDoubles(f);
        for (size_t i = 0; i < n; i++)
            dst[i] = (float)v[i];
    }
}

static void init(const mxArray *P)
{
    control_params_default(&s_params);
    if (P != NULL)
    {
        if (!mxIsStruct(P))
            mexErrMsgIdAndTxt("firmware_control:param", "fw('init', P): P must be a struct.");
        float b;
        get_field(P, "Ts", &s_params.Ts, 1);
        get_field(P, "L", s_params.L, PHASES_COUNT);
        get_field(P, "C", &s_params.C, 1);
        get_field(P, "RL0", &s_params.RL0, 1);
        get_field(P, "VD0", &s_params.VD0, 1);
        get_field(P, "VI", &s_params.VI, 1);
        get_field(P, "R_igbt", &s_params.R_igbt, 1);
        get_field(P, "R_diode", &s_params.R_diode, 1);
        get_field(P, "Kp_pi", &s_params.Kp_pi, 1);
        get_field(P, "Ti_pi", &s_params.Ti_pi, 1);
        get_field(P, "Kp_fbl", &s_params.Kp_fbl, 1);
        get_field(P, "Ti_fbl", &s_params.Ti_fbl, 1);
        get_field(P, "Kp_V", &s_params.Kp_V, 1);
        get_field(P, "Ti_V", &s_params.Ti_V, 1);
        get_field(P, "R_meas", s_params.R_meas, SIG_COUNT);
        get_field(P, "Q_val", s_params.Q_val, SIG_COUNT);
        get_field(P, "Q_dot", s_params.Q_dot, SIG_COUNT);
        b = s_params.plant_id;
        get_field(P, "plant_id", &b, 1);
        s_params.plant_id = b != 0.0f;
        b = s_params.load_id;
        get_field(P, "load_id", &b, 1);
        s_params.load_id = b != 0.0f;
    }
    control_init(&s_state, &s_params);
    s_ready = true;
}

static mxArray *vec(const float *v, size_t rows, size_t cols)
{
    mxArray *a = mxCreateDoubleMatrix(rows, cols, mxREAL);
    double *d = mxGetDoubles(a);
    for (size_t i = 0; i < rows * cols; i++)
        d[i] = v[i];
    return a;
}

static mxArray *telemetry_struct(const telem_values_t *tv)
{
    static const char *names[] = {"state", "z", "x", "IL_ref", "duty_ctrl", "d_cmd", "x_pred", "x_dot",
                                  "x_dot_model", "theta_sys", "theta_load", "err_I", "int_err_I",
                                  "p11", "p12", "p22"};
    mxArray *s = mxCreateStructMatrix(1, 1, sizeof(names) / sizeof(names[0]), names);
    float theta_sys_cm[PHASES_COUNT * PARAMS_SYS_COUNT]; // phases x [RL VD], column-major
    for (int i = 0; i < PHASES_COUNT; i++)
        for (int j = 0; j < PARAMS_SYS_COUNT; j++)
            theta_sys_cm[i + PHASES_COUNT * j] = tv->theta_sys[i][j];
    mxSetField(s, 0, "state", mxCreateDoubleScalar(tv->state));
    mxSetField(s, 0, "z", vec(tv->z, SIG_COUNT, 1));
    mxSetField(s, 0, "x", vec(tv->x, SIG_COUNT, 1));
    mxSetField(s, 0, "IL_ref", mxCreateDoubleScalar(tv->IL_ref));
    mxSetField(s, 0, "duty_ctrl", vec(tv->duty_ctrl, PHASES_COUNT, 2));
    mxSetField(s, 0, "d_cmd", vec(tv->d_cmd, PHASES_COUNT, 1));
    mxSetField(s, 0, "x_pred", vec(tv->x_pred, SIG_COUNT, 1));
    mxSetField(s, 0, "x_dot", vec(tv->x_dot, SIG_COUNT, 1));
    mxSetField(s, 0, "x_dot_model", vec(tv->x_dot_model, PHASES_COUNT + 1, 1));
    mxSetField(s, 0, "theta_sys", vec(theta_sys_cm, PHASES_COUNT, PARAMS_SYS_COUNT));
    mxSetField(s, 0, "theta_load", vec(tv->theta_load, PARAMS_LOAD_COUNT, 1));
    mxSetField(s, 0, "err_I", vec(tv->err_I, PHASES_COUNT, 1));
    mxSetField(s, 0, "int_err_I", vec(tv->int_err_I, PHASES_COUNT, 1));
    mxSetField(s, 0, "p11", vec(tv->p11, SIG_COUNT, 1));
    mxSetField(s, 0, "p12", vec(tv->p12, SIG_COUNT, 1));
    mxSetField(s, 0, "p22", vec(tv->p22, SIG_COUNT, 1));
    return s;
}

static void read_vec(const mxArray *a, float *dst, size_t n, const char *what)
{
    if (!mxIsDouble(a) || mxIsComplex(a) || mxGetNumberOfElements(a) != n)
        mexErrMsgIdAndTxt("firmware_control:step", "%s must be a real double vector of %d elements.", what, (int)n);
    const double *v = mxGetDoubles(a);
    for (size_t i = 0; i < n; i++)
        dst[i] = (float)v[i];
}

void mexFunction(int nlhs, mxArray *plhs[], int nrhs, const mxArray *prhs[])
{
    char cmd[8];
    if (nrhs < 1 || !mxIsChar(prhs[0]) || mxGetString(prhs[0], cmd, sizeof(cmd)) != 0) // a char command
        mexErrMsgIdAndTxt("firmware_control:usage", "fw('init', P) or fw('step', z, ctrl_mode, IL_ref, d_cmd, Vout_ref)");

    if (strcmp(cmd, "init") == 0)
    {
        init(nrhs > 1 ? prhs[1] : NULL);
        return;
    }
    if (strcmp(cmd, "info") == 0) // compile-time settings of this binary
    {
        static const char *names[] = {"pwm_mode", "control_rate_hz", "z_count", "sig_count", "phases",
                                      "duty_min", "duty_max", "plant_id", "load_id", "voltage_ctrl"};
        mxArray *s = mxCreateStructMatrix(1, 1, sizeof(names) / sizeof(names[0]), names);
        const double v[] = {PWM_MODE, CONTROL_RATE_HZ, Z_COUNT, SIG_COUNT, PHASES_COUNT, DUTY_MIN, DUTY_MAX,
                            PLANT_ID, LOAD_ID, VOLTAGE_CTRL};
        for (int i = 0; i < (int)(sizeof(v) / sizeof(v[0])); i++)
            mxSetFieldByNumber(s, 0, i, mxCreateDoubleScalar(v[i]));
        plhs[0] = s;
        return;
    }
    if (strcmp(cmd, "step") != 0)
        mexErrMsgIdAndTxt("firmware_control:usage", "Unknown command '%s' (init | step | info).", cmd);
    if (nrhs != 6)
        mexErrMsgIdAndTxt("firmware_control:usage", "fw('step', z, ctrl_mode, IL_ref, d_cmd, Vout_ref)");
    if (!s_ready)
        init(NULL);

    float z[Z_COUNT];
    control_refs_t r;
    read_vec(prhs[1], z, Z_COUNT, "z");
    r.ctrl_mode = (uint8_t)mxGetScalar(prhs[2]);
    r.IL_ref = (float)mxGetScalar(prhs[3]);
    read_vec(prhs[4], r.d_cmd, PHASES_COUNT, "d_cmd");
    r.Vout_ref = (float)mxGetScalar(prhs[5]);

    telem_values_t tv;
    memset(&tv, 0, sizeof(tv));
    control_step(&s_state, &s_params, &r, z, &tv);

    plhs[0] = vec(s_state.duty_bot, PHASES_COUNT, 1);
    if (nlhs > 1)
        plhs[1] = vec(s_state.duty_top, PHASES_COUNT, 1);
    if (nlhs > 2)
        plhs[2] = telemetry_struct(&tv);
}
