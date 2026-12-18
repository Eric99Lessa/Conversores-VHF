#pragma once

#include <stddef.h>
#include <stdint.h>
#include "control_types.h" // telem_values_t, PHASES_COUNT, SIG_COUNT

// Telemetry frame format, hardware-free (telemetry.c): firmware and the simulation's MEX.

// Protocol version
#define FRAME_MAGIC 0xCAFE
#define FRAME_VERSION 0x02

// Telemetry frame (control ESP32 -> SPI -> communication ESP32 -> UART -> PC, forwarded unchanged), little-endian:
// magic FRAME_MAGIC (2) | seq (2) | mask (2) | the groups of the mask, in id order | CRC16 (2, esp_crc16_le(0, ...)).
// Groups and columns: telem_groups / telem_cols in telemetry.c (same order as telem_values_t); the PC gets them,
// with the scales, from telem_print_info (INFO command).
typedef enum
{
    TG_STATE = 0,  // state word, execution time, period
    TG_Z,          // measurements
    TG_X,          // estimates
    TG_IL_REF,     // IL reference used: I command, or the voltage loop's output (VOLTAGE_CTRL)
    TG_DUTY,       // applied duty read back [ticks]
    TG_DUTY_CTRL,  // controller duty
    TG_D_CMD,      // open-loop command
    TG_X_PRED,     // KF prediction
    TG_X_DOT,      // KF derivatives
    TG_X_DOT_MODEL,
    TG_THETA_SYS,
    TG_THETA_LOAD,
    TG_ERR_I,      // current error and its integral
    TG_ADC_RAW,
    TG_KF_P,       // KF covariances p11, p12, p22 (float32)
    TG_GAINS,      // gains of the current law Kp, Ki (float32)
    TG_COUNT       // 16: the mask is full
} telem_group_t;

#define TELEM_ALWAYS_MASK ((1u << TG_STATE) | (1u << TG_Z) | (1u << TG_X) | (1u << TG_IL_REF) | (1u << TG_DUTY))
#define TELEM_VALID_MASK ((1u << TG_COUNT) - 1u)
#define TELEM_HEADER_BYTES 6
#define TELEM_FRAME_MAX 256 // every group: 220 B (checked at start)

typedef struct
{
    uint16_t seq; // control period counter (wraps)
    telem_values_t v;
} telem_snapshot_t;

#define TELEM_INFO_LINE_MAX 512 // longest INFO line (the kf_p group: ~320 characters)

size_t telem_frame_len(uint16_t mask);
size_t telem_encode(uint8_t *buf, const telem_snapshot_t *s, uint16_t mask);
int telem_info_line(int k, char *buf, size_t n);
uint16_t telem_crc16(const uint8_t *data, size_t len);
