#ifndef GSRL_TMF8829_H
#define GSRL_TMF8829_H

#include <stdint.h>

enum { TMF8829_MAX_PIXELS = 48 * 32 };

typedef struct {
    const char *name;
    uint8_t columns;
    uint8_t rows;
    uint16_t period_ms;
    uint8_t preset;
    uint16_t iteration_units;  /* 1 unit = 1024 iterations; 0 uses the preset. */
} TMF8829_Mode;

extern const TMF8829_Mode TMF8829_Modes[];
extern const unsigned TMF8829_ModeCount;
extern const TMF8829_Mode *const TMF8829_DefaultMode;

typedef enum {
    TMF8829_WAITING,
    TMF8829_FRAME_READY,
    TMF8829_FRAME_ERROR,
} TMF8829_Result;

/* 初始化并启动采集。成功时返回 NULL，失败时返回可直接输出的诊断行。 */
const char *TMF8829_Start(const TMF8829_Mode *mode, uint16_t period_ms,
                          uint16_t iteration_units, uint16_t *applied_iterations);
/* 仅在返回 TMF8829_FRAME_READY 时，缓冲区包含一张完整距离图。 */
TMF8829_Result TMF8829_Poll(uint16_t distances_mm[TMF8829_MAX_PIXELS]);

#endif