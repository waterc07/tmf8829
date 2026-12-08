/* USART6 上报距离图，接收 MODE? 和 MODE <模式> [周期毫秒 积分寄存器值]。 */
#include "cmsis_os.h"
#include "drv_uart.h"
#include "tmf8829.h"
#include "usart.h"

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
    START_RETRY_MS = 1000,
    FRAME_TIMEOUT_MS = 1500,
    FPS_REPORT_MS = 1000,
    UART_TIMEOUT_MS = 250,
    UART_RX_CHUNK = 64,
    COMMAND_SIZE = 32,
    FRAME_HEADER_CAPACITY = 32,
};

typedef struct {
    char text[COMMAND_SIZE];
} SerialCommand;

typedef struct {
    const TMF8829_Mode *mode;
    uint16_t period_ms;
    uint16_t iteration_units;
} CaptureSettings;

static osMessageQueueId_t commands;
static uint16_t distances_mm[TMF8829_MAX_PIXELS];
static uint8_t frame_packet[FRAME_HEADER_CAPACITY + TMF8829_MAX_PIXELS * 2];

/* DMA 空闲中断返回的字节可跨越多条命令，也可能只包含半条命令。 */
static void receive_commands(uint8_t *bytes, uint16_t count)
{
    static SerialCommand command;
    static unsigned length;
    static bool overflow;
    if (bytes == NULL) {
        length = 0;
        overflow = false;
        return;
    }
    if (HAL_UARTEx_GetRxEventType(&huart6) == HAL_UART_RXEVENT_HT) {
        return;
    }

    for (unsigned i = 0; i < count; ++i) {
        const uint8_t byte = bytes[i];
        if (byte == '\n') {
            if (!overflow && length > 0) {
                command.text[length] = '\0';
                osMessageQueuePut(commands, &command, 0, 0);
            }
            length = 0;
            overflow = false;
        } else if (byte != '\r') {
            if (length < sizeof(command.text) - 1) {
                command.text[length++] = byte;
            } else {
                overflow = true;
            }
        }
    }
}

static void send_log(const char *message)
{
    // 诊断与二进制帧共用 USART6，等待当前 DMA 帧结束后再发文本。
    const uint32_t start = HAL_GetTick();
    while (huart6.gState != HAL_UART_STATE_READY) {
        if (HAL_GetTick() - start >= UART_TIMEOUT_MS) {
            return;
        }
        osDelay(1);
    }
    HAL_UART_Transmit(&huart6, (const uint8_t *)message, strlen(message), UART_TIMEOUT_MS);
}

static void report_mode(const CaptureSettings *settings, uint16_t applied_iterations, bool confirmed)
{
    char message[64];
    const TMF8829_Mode *mode = settings->mode;
    if (confirmed) {
        snprintf(message, sizeof(message), "# MODE %s %u %u %u %u\r\n", mode->name,
                 (unsigned)mode->columns, (unsigned)mode->rows,
                 (unsigned)settings->period_ms, (unsigned)applied_iterations);
    } else {
        snprintf(message, sizeof(message), "# WAIT %s\r\n", mode->name);
    }
    send_log(message);
}

/* 上报单位为 0.1 Hz。以 SPI 完整帧就绪时间为准，在发送当前串口帧前采样。 */
static void report_capture_fps(uint32_t intervals, uint32_t elapsed_ms)
{
    const uint32_t rate_tenths = (intervals * 10000u + elapsed_ms / 2u) / elapsed_ms;
    char message[32];
    snprintf(message, sizeof(message), "# FPS %lu\r\n", (unsigned long)rate_tenths);
    send_log(message);
}

static const TMF8829_Mode *find_mode(const char *name)
{
    for (unsigned i = 0; i < TMF8829_ModeCount; ++i) {
        if (strcmp(name, TMF8829_Modes[i].name) == 0) {
            return &TMF8829_Modes[i];
        }
    }
    return NULL;
}

static bool parse_settings(char *text, CaptureSettings *settings)
{
    char *period = strchr(text, ' ');
    if (period != NULL) {
        *period++ = '\0';
    }
    const TMF8829_Mode *mode = find_mode(text);
    if (mode == NULL) {
        return false;
    }
    *settings = (CaptureSettings){mode, mode->period_ms, mode->iteration_units};
    if (period == NULL) {
        return true;
    }
    if (*period < '0' || *period > '9') {
        return false;
    }
    char *tail;
    const unsigned long period_ms = strtoul(period, &tail, 10);
    if (*tail != ' ' || period_ms < mode->period_ms || period_ms > UINT16_MAX) {
        return false;
    }
    char *iterations = tail + 1;
    if (*iterations < '0' || *iterations > '9') {
        return false;
    }
    const unsigned long units = strtoul(iterations, &tail, 10);
    if (*tail != '\0' || units > UINT16_MAX) {
        return false;
    }

    settings->period_ms = (uint16_t)period_ms;
    settings->iteration_units = (uint16_t)units;
    return true;
}

/* Frame header: LF @OA8 <points> <CRC16> LF. Payload: uint16 little-endian mm.
 * CRC-16/CCITT-FALSE covers the payload only. DMA keeps SPI polling active.
 */
static uint16_t frame_crc(const uint8_t *payload, unsigned size)
{
    uint16_t crc = 0xffff;
    while (size-- > 0) {
        crc ^= (uint16_t)*payload++ << 8;
        for (unsigned bit = 0; bit < 8; ++bit) {
            const uint16_t polynomial = (crc & 0x8000u) != 0 ? 0x1021u : 0;
            crc = (uint16_t)((crc << 1) ^ polynomial);
        }
    }
    return crc;
}

static HAL_StatusTypeDef send_frame(unsigned pixel_count)
{
    if (huart6.gState != HAL_UART_STATE_READY) {
        return HAL_BUSY;
    }

    uint8_t *const payload = frame_packet + FRAME_HEADER_CAPACITY;
    for (unsigned i = 0; i < pixel_count; ++i) {
        payload[i * 2] = distances_mm[i] & 0xff;
        payload[i * 2 + 1] = distances_mm[i] >> 8;
    }

    const unsigned payload_size = pixel_count * 2;
    const unsigned crc = frame_crc(payload, payload_size);
    char header[FRAME_HEADER_CAPACITY];
    const unsigned header_size = snprintf(header, sizeof(header), "\n@OA8 %u %04X\n", pixel_count, crc);
    uint8_t *const start = payload - header_size;
    memcpy(start, header, header_size);
    return HAL_UART_Transmit_DMA(&huart6, start, (uint16_t)(header_size + payload_size));
}

void test_task(void *argument)
{
    (void)argument;
    commands = osMessageQueueNew(4, sizeof(SerialCommand), NULL);
    if (commands == NULL) {
        send_log("# TMF8829: command queue allocation failed\r\n");
        osThreadExit();
        return;
    }
    UART_Init(&huart6, receive_commands, UART_RX_CHUNK);
    osDelay(20);

    CaptureSettings settings = {TMF8829_DefaultMode, TMF8829_DefaultMode->period_ms,
                                TMF8829_DefaultMode->iteration_units};
    uint16_t applied_iterations = 0;
    bool measuring = false;
    bool confirmed = false;
    uint32_t last_frame = 0;
    uint32_t rate_start = 0;
    uint32_t rate_intervals = 0;
    uint32_t last_attempt = HAL_GetTick() - START_RETRY_MS;
    for (;;) {
        SerialCommand command;
        if (osMessageQueueGet(commands, &command, NULL, 1) == osOK) {
            if (strcmp(command.text, "MODE?") == 0) {
                report_mode(&settings, applied_iterations, confirmed);
            } else if (strncmp(command.text, "MODE ", 5) == 0) {
                CaptureSettings requested;
                if (!parse_settings(command.text + 5, &requested)) {
                    send_log("# TMF8829: invalid mode or timing\r\n");
                } else {
                    if (requested.mode != settings.mode ||
                        requested.period_ms != settings.period_ms ||
                        requested.iteration_units != settings.iteration_units || !confirmed) {
                        settings = requested;
                        measuring = false;
                        confirmed = false;
                        last_attempt = HAL_GetTick() - START_RETRY_MS;
                    }
                    report_mode(&settings, applied_iterations, confirmed);
                }
            }
        }

        if (!measuring) {
            if (HAL_GetTick() - last_attempt >= START_RETRY_MS) {
                const char *error = TMF8829_Start(settings.mode, settings.period_ms,
                                                  settings.iteration_units, &applied_iterations);
                last_attempt = HAL_GetTick();
                if (error != NULL) {
                    send_log(error);
                } else {
                    measuring = true;
                    last_frame = last_attempt;
                }
            }
            continue;
        }

        if (TMF8829_Poll(distances_mm) == TMF8829_FRAME_READY) {
            last_frame = HAL_GetTick();
            if (!confirmed) {
                // 第一帧校验通过才回报实际生效的模式。
                confirmed = true;
                rate_start = last_frame;
                rate_intervals = 0;
                report_mode(&settings, applied_iterations, true);
            } else {
                ++rate_intervals;
                const uint32_t elapsed = last_frame - rate_start;
                if (elapsed >= FPS_REPORT_MS) {
                    report_capture_fps(rate_intervals, elapsed);
                    rate_start = last_frame;
                    rate_intervals = 0;
                }
            }
            const HAL_StatusTypeDef sent = send_frame((unsigned)settings.mode->columns * settings.mode->rows);
            if (sent != HAL_OK && sent != HAL_BUSY) {
                send_log("# TMF8829: UART DMA transmit failed\r\n");
            }
        } else if (HAL_GetTick() - last_frame >= FRAME_TIMEOUT_MS +
                                                2u * settings.period_ms + applied_iterations) {
            measuring = false;
            confirmed = false;
            send_log("# TMF8829: no complete frame, restarting sensor\r\n");
        }
    }
}