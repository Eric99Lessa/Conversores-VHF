#include "telemetry.h"

#include <string.h>
#include <math.h>
#include <stdio.h>
#ifdef ESP_PLATFORM
#include "esp_crc.h"
#endif

// Telemetry frame format and layout, without hardware dependencies: the control ESP32 encodes its frames with it
// (communication.c) and the simulation's emulated bench too (the MEX of Matlab/converter_control/controller/firmware),
// so both send the same bytes.

// ── Telemetry groups ─────────────────────────────────────────────────────────
// One column per float of telem_values_t, same order. Each column goes into the frame as raw = round(value / scale)
// (saturated to the type) or as float32. Scales: LSB of each value type (task_plan.md #39).
#define TS_I 0.005f                         // A: +-163 A
#define TS_V 0.01f                          // V: +-327 V
#define TS_DOT 0.5f                         // A/s, V/s: +-16 kA/s, kV/s
#define TS_DUTY 1e-4f                       // fraction
#define TS_TICK (1.0f / PWM_PERIOD_TICKS)   // MCPWM ticks -> fraction of the period
#define TS_RL 1e-4f                         // Ohm (RL_MAX 1)
#define TS_VD 1e-4f                         // V (VD_MAX 2)
#define TS_G 1e-4f                          // S (G_LOAD_MAX 2)
#define TS_INT 1e-4f                        // A s: +-3.3 A s
#define TS_ADC 0.125f                       // ADC counts (mean of ADC_SAMPLES_PER_CH)

typedef enum
{
    TT_U8,
    TT_U16,
    TT_I16,
    TT_F32
} telem_type_t;

static const uint8_t telem_type_size[] = {1, 2, 2, 4};
static const char *const telem_type_name[] = {"u8", "u16", "i16", "f32"};

typedef struct
{
    const char *name;
    uint8_t type;
    float scale;
} telem_col_t;

typedef struct
{
    const char *name;
    uint8_t count; // columns
} telem_group_desc_t;

_Static_assert(SIG_COUNT == 6 && PHASES_COUNT == 3 && PARAMS_SYS_COUNT == 2 && PARAMS_LOAD_COUNT == 2,
               "telem_cols lists the signals, phases and parameters one by one");

// Signals in adc_signal_t order
#define SIG_COLS(p, t, sI, sV) \
    {p "IL1", t, sI}, {p "IL2", t, sI}, {p "IL3", t, sI}, {p "V_LV", t, sV}, {p "V_HV", t, sV}, {p "I_HV", t, sI}
#define PH_COLS(p, t, s) {p "U", t, s}, {p "V", t, s}, {p "W", t, s}

static const telem_col_t telem_cols[] = {
    // G0
    {"state", TT_U16, 1.0f},
    {"t_exec_us", TT_U16, 1.0f},
    {"t_period_us", TT_U16, 1.0f},
    SIG_COLS("z_", TT_I16, TS_I, TS_V),                                  // G1
    SIG_COLS("x_", TT_I16, TS_I, TS_V),                                  // G2
    {"IL_ref", TT_I16, TS_I},                                            // G3
    PH_COLS("d_bot_", TT_U16, TS_TICK), PH_COLS("d_top_", TT_U16, TS_TICK), // G4
    PH_COLS("d_bot_ctrl_", TT_I16, TS_DUTY), PH_COLS("d_top_ctrl_", TT_I16, TS_DUTY), // G5
    PH_COLS("d_cmd_", TT_I16, TS_DUTY),                                  // G6
    SIG_COLS("x_pred_", TT_I16, TS_I, TS_V),                             // G7
    SIG_COLS("x_dot_", TT_I16, TS_DOT, TS_DOT),                          // G8
    {"x_dot_model_IL1", TT_I16, TS_DOT}, {"x_dot_model_IL2", TT_I16, TS_DOT}, {"x_dot_model_IL3", TT_I16, TS_DOT},
    {"x_dot_model_Vc", TT_I16, TS_DOT},                                  // G9 (Vc: V_HV, V_LV in Buck)
    {"RL_U", TT_I16, TS_RL}, {"VD_U", TT_I16, TS_VD}, {"RL_V", TT_I16, TS_RL}, {"VD_V", TT_I16, TS_VD},
    {"RL_W", TT_I16, TS_RL}, {"VD_W", TT_I16, TS_VD},                    // G10
    {"G_load", TT_I16, TS_G}, {"IDC_load", TT_I16, TS_I},                // G11
    PH_COLS("err_I_", TT_I16, TS_I), PH_COLS("int_err_I_", TT_I16, TS_INT), // G12
#if IL_OUT_MEAS == IL_OUT_WITH_SENSOR                                    // G13
    SIG_COLS("adc_", TT_U16, TS_ADC, TS_ADC),
#else
    {"adc_IL1", TT_U16, TS_ADC}, {"adc_IL2", TT_U16, TS_ADC}, {"adc_IL3", TT_U16, TS_ADC},
    {"adc_V_LV", TT_U16, TS_ADC}, {"adc_V_HV", TT_U16, TS_ADC},
#endif
    SIG_COLS("p11_", TT_F32, 1.0f, 1.0f), SIG_COLS("p12_", TT_F32, 1.0f, 1.0f), SIG_COLS("p22_", TT_F32, 1.0f, 1.0f), // G14
    {"Kp_i", TT_F32, 1.0f}, {"Ki_i", TT_F32, 1.0f},                      // G15
};

static const telem_group_desc_t telem_groups[TG_COUNT] = {
    [TG_STATE] = {"state", 3},
    [TG_Z] = {"z", SIG_COUNT},
    [TG_X] = {"x", SIG_COUNT},
    [TG_IL_REF] = {"IL_ref", 1},
    [TG_DUTY] = {"duty", 2 * PHASES_COUNT},
    [TG_DUTY_CTRL] = {"duty_ctrl", 2 * PHASES_COUNT},
    [TG_D_CMD] = {"d_cmd", PHASES_COUNT},
    [TG_X_PRED] = {"x_pred", SIG_COUNT},
    [TG_X_DOT] = {"x_dot", SIG_COUNT},
    [TG_X_DOT_MODEL] = {"x_dot_model", PHASES_COUNT + 1},
    [TG_THETA_SYS] = {"theta_sys", PHASES_COUNT * PARAMS_SYS_COUNT},
    [TG_THETA_LOAD] = {"theta_load", PARAMS_LOAD_COUNT},
    [TG_ERR_I] = {"err_I", 2 * PHASES_COUNT},
    [TG_ADC_RAW] = {"adc_raw", Z_COUNT},
    [TG_KF_P] = {"kf_p", 3 * SIG_COUNT},
    [TG_GAINS] = {"gains", 2},
};

#define TELEM_COLS (sizeof(telem_cols) / sizeof(telem_cols[0]))
_Static_assert(sizeof(telem_values_t) == TELEM_COLS * sizeof(float), "telem_cols must match telem_values_t");
_Static_assert(TG_COUNT <= 16, "the group mask is 16 bits");

size_t telem_frame_len(uint16_t mask)
{
    size_t n = TELEM_HEADER_BYTES + 2;
    int c = 0;
    for (int g = 0; g < TG_COUNT; g++)
        for (int k = 0; k < telem_groups[g].count; k++, c++)
            if (mask & (1u << g))
                n += telem_type_size[telem_cols[c].type];
    return n;
}

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static int32_t telem_quantize(float v, float scale, int32_t lo, int32_t hi)
{
    float r = roundf(v / scale);
    if (!(r >= lo)) // also NaN
        return lo;
    return r > hi ? hi : (int32_t)r;
}

size_t telem_encode(uint8_t *buf, const telem_snapshot_t *s, uint16_t mask)
{
    const float *v = (const float *)&s->v;
    uint8_t *p = buf + TELEM_HEADER_BYTES;
    int c = 0;

    put16(buf, FRAME_MAGIC);
    put16(buf + 2, s->seq);
    put16(buf + 4, mask);
    for (int g = 0; g < TG_COUNT; g++)
    {
        for (int k = 0; k < telem_groups[g].count; k++, c++)
        {
            if (!(mask & (1u << g)))
                continue;
            const telem_col_t *col = &telem_cols[c];
            switch (col->type)
            {
            case TT_U8:
                *p++ = (uint8_t)telem_quantize(v[c], col->scale, 0, UINT8_MAX);
                break;
            case TT_U16:
                put16(p, (uint16_t)telem_quantize(v[c], col->scale, 0, UINT16_MAX));
                p += 2;
                break;
            case TT_I16:
                put16(p, (uint16_t)(int16_t)telem_quantize(v[c], col->scale, INT16_MIN, INT16_MAX));
                p += 2;
                break;
            default:
                memcpy(p, &v[c], 4); // ESP32: little-endian
                p += 4;
                break;
            }
        }
    }
    put16(p, telem_crc16(buf, (size_t)(p - buf)));
    return p + 2 - buf;
}

// Frame layout for the PC (telemetry_frame.py, bench.js): line k of the INFO answer, without its newline: 0 TINFO,
// 1..TG_COUNT one TGROUP per group, TG_COUNT + 1 TINFO_END. Returns the length, -1 past the last line.
int telem_info_line(int k, char *buf, size_t n)
{
    if (k == 0)
        return snprintf(buf, n, "TINFO,ver=%d,ctrl_hz=%d,pwm_hz=%d,period_ticks=%d,duty_min=%.4f,duty_max=%.4f,always=0x%x,vctrl=%d",
                        FRAME_VERSION, CONTROL_RATE_HZ, PWM_FREQUENCY_HZ, PWM_PERIOD_TICKS, DUTY_MIN, DUTY_MAX,
                        (unsigned)TELEM_ALWAYS_MASK, VOLTAGE_CTRL);
    if (k == TG_COUNT + 1)
        return snprintf(buf, n, "TINFO_END");
    if (k < 0 || k > TG_COUNT + 1)
        return -1;
    int g = k - 1, c = 0;
    for (int i = 0; i < g; i++)
        c += telem_groups[i].count;
    int len = snprintf(buf, n, "TGROUP,%d,%s", g, telem_groups[g].name);
    for (int j = 0; j < telem_groups[g].count && len >= 0 && (size_t)len < n; j++, c++)
        len += snprintf(buf + len, n - len, ",%s:%s:%.7g", telem_cols[c].name, telem_type_name[telem_cols[c].type],
                        telem_cols[c].scale);
    return len;
}

// CRC16 of the frames: the ESP32 ROM's crc16_le with init 0 (CRC-16/X-25, check value of "123456789" 0x906E); on the
// host (the simulation's MEX) the same in C
uint16_t telem_crc16(const uint8_t *data, size_t len)
{
#ifdef ESP_PLATFORM
    return esp_crc16_le(0, data, len);
#else
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++)
    {
        crc ^= data[i];
        for (int b = 0; b < 8; b++)
            crc = (crc & 1) ? (crc >> 1) ^ 0x8408 : crc >> 1;
    }
    return (uint16_t)~crc;
#endif
}
