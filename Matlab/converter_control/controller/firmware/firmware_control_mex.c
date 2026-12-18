/*
 * MEX gateway of the firmware's control core (Firmware/main/control_step.c): the code that runs on the ESP32, one
 * control period per call. Built by build_firmware_control.m, one binary per PWM mode and control rate (the
 * firmware's compile-time choices); called by firmware_control_task.m.
 *
 *   fw('init', P)     reset the state; P: struct of control_params_t fields (missing ones: control_params_default,
 *                     the firmware's values). L, R_meas, Q_val, Q_dot are vectors.
 *   [duty_bot, duty_top, tv] = fw('step', z, ctrl_mode, IL_ref, d_cmd, Vout_ref, observer)
 *                     z: Z_COUNT measurements (control direction), d_cmd: PHASES_COUNT duties (firmware D
 *                     command), observer: observer_type_t (0 none, 1 KF, 2 model-based KF); duty_bot / duty_top: the duties written to the PWM; tv: the telemetry values
 *                     (struct, telem_values_t fields; t_exec_us, t_period_us, duty (MCPWM read-back), adc_raw
 *                     are hardware and stay 0).
 *   lines = fw('telem')  the firmware's INFO answer (Firmware/main/telemetry.c telem_info_line), one char row per line
 *   bytes = fw('encode', seq, mask, t_exec_us, t_period_us)
 *                     the telemetry frame of the last step as the firmware sends it (telem_encode: uint8 row), mask
 *                     the groups (TELEM_ALWAYS_MASK added); the applied duty as the MCPWM reads it back (truncated to
 *                     whole ticks), adc_raw 0 (no ADC model). For the emulated bench (Matlab/bench_emulator).
 */
#include "mex.h"
#include <string.h>
#include "control_step.h"
#include "telemetry.h" // the firmware's frame format (Firmware/main/telemetry.c)
#include <math.h>

static control_params_t s_params;
static control_state_t s_state;
static bool s_ready = false;
static telem_values_t s_tv; // the last step's telemetry values (fw('encode', ...))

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
        get_field(P, "Kp_i", &s_params.Kp_i, 1);
        get_field(P, "Ti_i", &s_params.Ti_i, 1);
        get_field(P, "Kp_V", &s_params.Kp_V, 1);
        get_field(P, "Ti_V", &s_params.Ti_V, 1);
        get_field(P, "R_meas", s_params.R_meas, SIG_COUNT);
        get_field(P, "Q_val", s_params.Q_val, SIG_COUNT);
        get_field(P, "Q_dot", s_params.Q_dot, SIG_COUNT);
        get_field(P, "mkf_r", s_params.mkf_r, SIG_COUNT);
        get_field(P, "mkf_q", s_params.mkf_q, SIG_COUNT);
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
                                  "p11", "p12", "p22", "Kp_i", "Ki_i"};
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
    mxSetField(s, 0, "Kp_i", mxCreateDoubleScalar(tv->Kp_i));
    mxSetField(s, 0, "Ki_i", mxCreateDoubleScalar(tv->Ki_i));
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
        mexErrMsgIdAndTxt("firmware_control:usage", "fw('init', P) or fw('step', z, ctrl_mode, IL_ref, d_cmd, Vout_ref, observer)");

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
    if (strcmp(cmd, "telem") == 0) // the INFO answer of the firmware: one string per line
    {
        char line[TELEM_INFO_LINE_MAX];
        int n = 0;
        while (telem_info_line(n, line, sizeof(line)) >= 0)
            n++;
        mxArray *c = mxCreateCellMatrix(n, 1);
        for (int k = 0; k < n; k++)
        {
            telem_info_line(k, line, sizeof(line));
            mxSetCell(c, k, mxCreateString(line));
        }
        plhs[0] = c;
        return;
    }
    if (strcmp(cmd, "encode") == 0) // fw('encode', seq, mask, t_exec_us, t_period_us): the last step's frame
    {
        if (nrhs != 5)
            mexErrMsgIdAndTxt("firmware_control:usage", "fw('encode', seq, mask, t_exec_us, t_period_us)");
        telem_snapshot_t snap;
        snap.seq = (uint16_t)mxGetScalar(prhs[1]);
        snap.v = s_tv;
        snap.v.t_exec_us = (float)mxGetScalar(prhs[3]);
        snap.v.t_period_us = (float)mxGetScalar(prhs[4]);
        // applied duty as pwm_get_duty_applied reads it back: mcpwm_set_duty truncates to whole timer ticks
        for (int i = 0; i < PHASES_COUNT; i++)
        {
#if PWM_MODE == PWM_MODE_BUCK
            snap.v.duty[i] = 0.0f;
            snap.v.duty[PHASES_COUNT + i] = floorf(s_state.duty_top[i] * PWM_PERIOD_TICKS) / PWM_PERIOD_TICKS;
#else
            float bot = floorf(s_state.duty_bot[i] * PWM_PERIOD_TICKS) / PWM_PERIOD_TICKS;
#endif
#if PWM_MODE == PWM_MODE_BUCK
#elif PWM_MODE == PWM_MODE_BOOST
            snap.v.duty[i] = bot;
            snap.v.duty[PHASES_COUNT + i] = 0.0f;
#else
            snap.v.duty[i] = bot;
            snap.v.duty[PHASES_COUNT + i] = 1.0f - bot;
#endif
        }
        // adc_raw: no ADC in the simulation (left at 0)
        uint16_t mask = (uint16_t)mxGetScalar(prhs[2]) | TELEM_ALWAYS_MASK;
        uint8_t buf[TELEM_FRAME_MAX];
        size_t n = telem_encode(buf, &snap, (uint16_t)(mask & TELEM_VALID_MASK));
        plhs[0] = mxCreateNumericMatrix(1, n, mxUINT8_CLASS, mxREAL);
        memcpy(mxGetUint8s(plhs[0]), buf, n);
        return;
    }
    if (strcmp(cmd, "step") != 0)
        mexErrMsgIdAndTxt("firmware_control:usage", "Unknown command '%s' (init | step | info | telem | encode).", cmd);
    if (nrhs != 7)
        mexErrMsgIdAndTxt("firmware_control:usage", "fw('step', z, ctrl_mode, IL_ref, d_cmd, Vout_ref, observer)");
    if (!s_ready)
        init(NULL);

    float z[Z_COUNT];
    control_refs_t r;
    read_vec(prhs[1], z, Z_COUNT, "z");
    r.ctrl_mode = (uint8_t)mxGetScalar(prhs[2]);
    r.IL_ref = (float)mxGetScalar(prhs[3]);
    read_vec(prhs[4], r.d_cmd, PHASES_COUNT, "d_cmd");
    r.Vout_ref = (float)mxGetScalar(prhs[5]);
    r.observer = (uint8_t)mxGetScalar(prhs[6]);

    telem_values_t tv;
    memset(&tv, 0, sizeof(tv));
    control_step(&s_state, &s_params, &r, z, &tv);
    s_tv = tv;

    plhs[0] = vec(s_state.duty_bot, PHASES_COUNT, 1);
    if (nlhs > 1)
        plhs[1] = vec(s_state.duty_top, PHASES_COUNT, 1);
    if (nlhs > 2)
        plhs[2] = telemetry_struct(&tv);
}
