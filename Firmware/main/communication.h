#pragma once

#include <stddef.h>
#include "types.h"

void comm_publish_telemetry(task_params_t *params, uint16_t seq, const telem_values_t *v);

// Protocol version
#define FRAME_MAGIC 0xCAFE
#define FRAME_VERSION 0x02

// Telemetry frame (control ESP32 -> SPI -> communication ESP32 -> UART -> PC, forwarded unchanged), little-endian:
// magic FRAME_MAGIC (2) | seq (2) | mask (2) | the groups of the mask, in id order | CRC16 (2, esp_crc16_le(0, ...)).
// Groups and columns: telem_groups / telem_cols in communication.c (same order as telem_values_t); the PC gets them,
// with the scales, from telem_print_info (INFO command).
typedef enum
{
    TG_STATE = 0,  // state byte, execution time, period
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
    TG_COUNT
} telem_group_t;

#define TELEM_ALWAYS_MASK ((1u << TG_STATE) | (1u << TG_Z) | (1u << TG_X) | (1u << TG_IL_REF) | (1u << TG_DUTY))
#define TELEM_VALID_MASK ((1u << TG_COUNT) - 1u)
#define TELEM_HEADER_BYTES 6
#define TELEM_FRAME_MAX 256 // every group: 211 B (checked at start)

size_t telem_frame_len(uint16_t mask);
size_t telem_encode(uint8_t *buf, const telem_snapshot_t *s, uint16_t mask);
void telem_print_info(void);

typedef enum
{
    FRAME_TYPE_READ = 0x01,
    FRAME_TYPE_CMD = 0x02,
} frame_type_t;

typedef enum
{
    CMD_CTRL_MODE = 0x01,
    CMD_VOUT_REF = 0x02,
    CMD_IL_REF = 0x03,
    CMD_DUTY = 0x04,
    CMD_TELEM_MASK = 0x05 // value: group mask (TELEM_ALWAYS_MASK is always added)
} cmd_id_t;

#pragma pack(push, 1)
typedef struct
{
    uint16_t magic;  // 0xCAFE — identifies a valid frame start
    uint8_t type;    // frame_type_t — identifies the frame content (command frames; telemetry has its own header)
    uint8_t version; // protocol version — future proofing
    uint32_t seq;    // sequence counter — detect dropped frames
} frame_header_t;

typedef struct
{
    frame_header_t header;
    uint8_t cmd_id; // which variable to update
    uint8_t index;  // for arrays: which element (0 if scalar)
    uint8_t index2; // for 2D arrays: second index (0 if not applicable)
    uint8_t reserved;
    float value; // new value
    uint16_t crc16;
} frame_cmd_t;
#pragma pack(pop)

void spi_slave_task(void *arg);
void spi_set_pending_cmd(const frame_cmd_t *cmd);
void spi_master_task(void *arg);
