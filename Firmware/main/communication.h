#pragma once

#include <stddef.h>
#include "types.h"

void comm_publish_telemetry(task_params_t *params, uint16_t seq, const telem_values_t *v);

#include "telemetry.h" // frame format, groups, telem_encode

/** The INFO answer (telemetry.c telem_info_line) to every link (console.c). */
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
    CMD_OBSERVER = 0x06,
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
