/* RAM 补丁及下载命令沿用 RTrobot STM32 示例。
 * FIFO 结果帧结构见 ams OSRAM AN001096 第 4.6 节。
 */
#include "tmf8829.h"
#include "tmf8829_image.h"
#include "spi.h"
#include "cmsis_os.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

enum {
    SPI_READ = 0x03, SPI_WRITE = 0x02, SPI_TIMEOUT_MS = 40,
    REG_APP_ID = 0x00, REG_CMD = 0x08, REG_PERIOD = 0x22, REG_ITERATIONS = 0x24,
    REG_RESULT_FORMAT = 0x2a, REG_DUMP_HISTOGRAMS = 0x2b,
    REG_INT_STATUS = 0xe1, REG_CHIP_ID = 0xe3, REG_RESET = 0xf7,
    REG_ENABLE = 0xf8, REG_FIFO_STATUS = 0xfa,
    CHIP_ID = 0x9e, APP_BOOTLOADER = 0x80, APP_RANGING = 0x01,
    ENABLE_CPU_READY = 0x80, ENABLE_POWER_ON = 0x04,
    ENABLE_BOOTLOADER = 0x14, ENABLE_RAM = 0x24, RESET_SOFT = 0x40,
    BL_SET_RAM_ADDRESS = 0x43, BL_WRITE_RAM_BOTH = 0x42, BL_START_RAM_APP = 0x16,
    RAM_CHUNK_SIZE = 128,
    CMD_WRITE_PAGE_AND_MEASURE = 20,
    STATUS_OK = 0, STATUS_ACCEPTED = 1, INT_RESULT = 1, FIFO_EMPTY = 0x04,
    RESULT_FORMAT = 0x01, RESULT_FRAME_TYPE = 0x10, RESULT_ODD_ROWS_MASK = 0xc0,
    PREHEADER_SIZE = 5, HEADER_SIZE = 16, FOOTER_SIZE = 12, PIXEL_SIZE = 3,
    MAX_SUBFRAME_SIZE = PREHEADER_SIZE + HEADER_SIZE +
                        (TMF8829_MAX_PIXELS / 2) * PIXEL_SIZE + FOOTER_SIZE,
};

/* DS001140: 60 Hz (8x8), 30 Hz (16x16), 15 Hz (32x32/48x32).
 * Period is rounded up to whole milliseconds. Integration can take longer,
 * particularly for the long-range preset. Faster modes use fewer iterations
 * to avoid exceeding the period. Keep long-range integration unchanged.
 */
const TMF8829_Mode TMF8829_Modes[] = {
    {"8x8",       8,  8,  17, 64,  293},
    {"8x8-long",  8,  8,  17, 65, 2000},
    {"16x16",    16, 16,  34, 67,    0},
    {"32x32",    32, 32,  67, 69,  293},
    {"48x32",    48, 32,  67, 71,  195},
    {"48x32-ha", 48, 32,  67, 72,  195},
};
const unsigned TMF8829_ModeCount = sizeof(TMF8829_Modes) / sizeof(TMF8829_Modes[0]);
const TMF8829_Mode *const TMF8829_DefaultMode = &TMF8829_Modes[5];

static const TMF8829_Mode *active_mode;
static uint8_t subframe[MAX_SUBFRAME_SIZE];
static bool have_even_rows;
static uint32_t even_frame_number;
static char diagnostic[96];

/* SPI2 读寄存器时先发命令、地址和一个空字节，收完数据才释放 CS。 */
static bool read_register(uint8_t reg, uint8_t *data, uint16_t size)
{
    uint8_t command[] = {SPI_READ, reg, 0};
    HAL_GPIO_WritePin(SPI2_CS_GPIO_Port, SPI2_CS_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_Transmit(&hspi2, command, sizeof(command), SPI_TIMEOUT_MS);
    if (status == HAL_OK) {
        status = HAL_SPI_Receive(&hspi2, data, size, SPI_TIMEOUT_MS);
    }
    HAL_GPIO_WritePin(SPI2_CS_GPIO_Port, SPI2_CS_Pin, GPIO_PIN_SET);
    return status == HAL_OK;
}

static bool write_register(uint8_t reg, uint8_t *data, uint16_t size)
{
    uint8_t command[] = {SPI_WRITE, reg};
    HAL_GPIO_WritePin(SPI2_CS_GPIO_Port, SPI2_CS_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_Transmit(&hspi2, command, sizeof(command), SPI_TIMEOUT_MS);
    if (status == HAL_OK) {
        status = HAL_SPI_Transmit(&hspi2, data, size, SPI_TIMEOUT_MS);
    }
    HAL_GPIO_WritePin(SPI2_CS_GPIO_Port, SPI2_CS_Pin, GPIO_PIN_SET);
    return status == HAL_OK;
}

static bool write_byte(uint8_t reg, uint8_t value)
{
    return write_register(reg, &value, 1);
}

static bool wait_for_register(uint8_t reg, uint8_t mask, uint8_t expected)
{
    for (unsigned attempt = 0; attempt < 20; ++attempt) {
        uint8_t value = 0;
        if (!read_register(reg, &value, 1)) {
            return false;
        }
        if ((value & mask) == expected) {
            return true;
        }
        osDelay(1);
    }
    return false;
}

/* 向传感器 RAM 分块写入补丁，每块检查状态，通过后启动测距应用。 */
static bool download_patch(void)
{
    const uint32_t start = tmf8829_image_start;
    uint8_t address[] = {BL_SET_RAM_ADDRESS, 4, start, start >> 8, start >> 16, start >> 24};
    if (!write_register(REG_CMD, address, sizeof(address)) ||
        !wait_for_register(REG_CMD, 0xff, STATUS_OK)) {
        return false;
    }

    for (uint32_t offset = 0; offset < tmf8829_image_length; offset += RAM_CHUNK_SIZE) {
        uint32_t remaining = tmf8829_image_length - offset;
        uint8_t size = remaining < RAM_CHUNK_SIZE ? remaining : RAM_CHUNK_SIZE;
        uint8_t chunk[RAM_CHUNK_SIZE + 2] = {BL_WRITE_RAM_BOTH, size};
        memcpy(chunk + 2, tmf8829_image + offset, size);
        if (!write_register(REG_CMD, chunk, size + 2) ||
            !wait_for_register(REG_CMD, 0xff, STATUS_OK)) {
            return false;
        }
    }
    return write_byte(REG_CMD, BL_START_RAM_APP) &&
           wait_for_register(REG_APP_ID, 0xff, APP_RANGING) &&
           write_byte(REG_ENABLE, ENABLE_RAM);
}

/* 配置命令须执行完毕。启动测距也会返回 ACCEPTED，表示正在连续测量。 */
static const char *run_app_command(uint8_t command, bool starts_measurement)
{
    if (!write_byte(REG_CMD, command)) {
        snprintf(diagnostic, sizeof(diagnostic),
                 "# TMF8829: cmd 0x%02X SPI write failed\r\n", (unsigned)command);
        return diagnostic;
    }

    osDelay(2);
    uint8_t status = 0xff;
    for (unsigned attempt = 0; attempt < 50; ++attempt) {
        if (!read_register(REG_CMD, &status, 1)) {
            snprintf(diagnostic, sizeof(diagnostic),
                     "# TMF8829: cmd 0x%02X SPI read failed\r\n", (unsigned)command);
            return diagnostic;
        }
        if (status == STATUS_OK || (starts_measurement && status == STATUS_ACCEPTED)) {
            return NULL;
        }
        // 命令执行期间可能读回命令码。0x02 至 0x0E 是应用错误状态。
        if (status >= 0x02 && status <= 0x0e) {
            break;
        }
        osDelay(1);
    }
    snprintf(diagnostic, sizeof(diagnostic),
             "# TMF8829: cmd 0x%02X failed, status=0x%02X\r\n",
             (unsigned)command, (unsigned)status);
    return diagnostic;
}

static const char *boot_error(const char *stage, uint8_t chip_id)
{
    uint8_t enable = 0;
    uint8_t app_id = 0;
    if (!read_register(REG_ENABLE, &enable, 1) || !read_register(REG_APP_ID, &app_id, 1)) {
        return "# TMF8829: SPI read failed during boot\r\n";
    }

    snprintf(diagnostic, sizeof(diagnostic),
             "# TMF8829: %s ID=0x%02X ENABLE=0x%02X APP_ID=0x%02X\r\n",
             stage, (unsigned)chip_id, (unsigned)enable, (unsigned)app_id);
    return diagnostic;
}

static const char *enter_bootloader(void)
{
    uint8_t chip_id = 0;
    if (!read_register(REG_CHIP_ID, &chip_id, 1)) {
        return "# TMF8829: SPI read failed at ID register 0xE3\r\n";
    }
    if (chip_id != CHIP_ID) {
        return boot_error("unexpected chip ID", chip_id);
    }

    // 冷启动先设 PON 并等待 CPU ready。已在引导程序中时可直接下载补丁。
    if (!write_byte(REG_ENABLE, ENABLE_POWER_ON) ||
        !wait_for_register(REG_ENABLE, ENABLE_CPU_READY, ENABLE_CPU_READY)) {
        return boot_error("CPU not ready", chip_id);
    }
    uint8_t app_id = 0;
    if (!read_register(REG_APP_ID, &app_id, 1)) {
        return "# TMF8829: SPI read failed at APP_ID register 0x00\r\n";
    }
    if (app_id == APP_BOOTLOADER) {
        return NULL;
    }

    // STM32 单独复位时 OA-8 可能仍在测距，此时才强制回到引导程序。
    if (!write_byte(REG_ENABLE, ENABLE_BOOTLOADER)) {
        return boot_error("bootloader select failed", chip_id);
    }
    osDelay(4);
    if (!write_byte(REG_RESET, RESET_SOFT)) {
        return boot_error("soft reset failed", chip_id);
    }
    osDelay(4);
    if (!wait_for_register(REG_APP_ID, 0xff, APP_BOOTLOADER)) {
        return boot_error("no bootloader ID", chip_id);
    }
    return NULL;
}

const char *TMF8829_Start(const TMF8829_Mode *mode, uint16_t period_ms,
                          uint16_t iteration_units, uint16_t *applied_iterations)
{
    active_mode = NULL;
    have_even_rows = false;

    const char *error = enter_bootloader();
    if (error != NULL) {
        return error;
    }
    if (!download_patch()) {
        return "# TMF8829: RAM patch failed\r\n";
    }

    error = run_app_command(mode->preset, false);
    if (error != NULL) {
        return error;
    }

    uint8_t period[] = {period_ms & 0xff, period_ms >> 8};
    if (iteration_units != 0) {
        uint8_t iterations[] = {iteration_units & 0xff, iteration_units >> 8};
        if (!write_register(REG_ITERATIONS, iterations, sizeof(iterations))) {
            return "# TMF8829: iteration register SPI write failed\r\n";
        }
    }
    if (!write_register(REG_PERIOD, period, sizeof(period)) ||
        !write_byte(REG_RESULT_FORMAT, RESULT_FORMAT) ||
        !write_byte(REG_DUMP_HISTOGRAMS, 0) ||
        !write_byte(REG_INT_STATUS, INT_RESULT)) {
        return "# TMF8829: configuration register SPI write failed\r\n";
    }
    // Read back the config page while it is still selected.
    uint8_t timing[4];
    if (!read_register(REG_PERIOD, timing, sizeof(timing))) {
        return "# TMF8829: timing readback failed\r\n";
    }
    const uint16_t actual_period = (uint16_t)timing[0] | (uint16_t)timing[1] << 8;
    const uint16_t actual_iterations = (uint16_t)timing[2] | (uint16_t)timing[3] << 8;
    if (actual_period != period_ms || (iteration_units != 0 && actual_iterations != iteration_units)) {
        return "# TMF8829: timing readback mismatch\r\n";
    }

    error = run_app_command(CMD_WRITE_PAGE_AND_MEASURE, true);
    if (error == NULL) {
        *applied_iterations = actual_iterations;
        active_mode = mode;
    }
    return error;
}

static uint16_t read_le16(const uint8_t *data)
{
    return (uint16_t)data[0] | (uint16_t)data[1] << 8;
}

static uint32_t read_le32(const uint8_t *data)
{
    return read_le16(data) | (uint32_t)read_le16(data + 2) << 16;
}

/* The focal-plane ID distinguishes 8x8 A/B and the two 32x32 layouts. */
static bool mode_matches_frame(const TMF8829_Mode *mode, uint8_t frame_id)
{
    if ((frame_id & 0xf0) != RESULT_FRAME_TYPE) {
        return false;
    }
    const uint8_t focal_plane = frame_id & 0x0f;
    switch (mode->columns) {
    case 8:  return focal_plane <= 1;
    case 16: return focal_plane == 2;
    case 32: return focal_plane == 3 || focal_plane == 4;
    case 48: return focal_plane == 5;
    default: return false;
    }
}

static TMF8829_Result decode_subframe(const TMF8829_Mode *mode, uint16_t size,
                                     uint16_t *distances_mm)
{
    const uint8_t *header = subframe + PREHEADER_SIZE;
    const uint8_t *pixels = header + HEADER_SIZE;
    const uint8_t *footer = subframe + size - FOOTER_SIZE;
    if (!mode_matches_frame(mode, header[0]) || (header[1] & 0x3f) != RESULT_FORMAT ||
        read_le16(header + 2) != size - PREHEADER_SIZE - 4 ||
        (footer[8] & 0xc1) != 1 || read_le16(footer + 10) != 0xe0f7) {
        have_even_rows = false;
        return TMF8829_FRAME_ERROR;
    }

    const unsigned step = mode->rows == 32 ? 2 : 1;
    // DS001140 用 bit 6 标记子帧，兼容 AN001096 示例中的 bit 7。
    const bool odd_rows = step == 2 && (header[1] & RESULT_ODD_ROWS_MASK) != 0;
    const uint32_t frame_number = read_le32(header + 4);
    if (odd_rows && (!have_even_rows ||
                     (frame_number != even_frame_number && frame_number != even_frame_number + 1))) {
        have_even_rows = false;
        return TMF8829_WAITING;
    }

    // 32 行模式分两次返回偶数行和奇数行。其余模式一次返回整帧。
    for (unsigned row = odd_rows; row < mode->rows; row += step) {
        uint16_t *out = distances_mm + row * mode->columns;
        for (unsigned column = 0; column < mode->columns; ++column) {
            out[column] = read_le16(pixels) / 4u;
            pixels += PIXEL_SIZE;
        }
    }

    have_even_rows = step == 2 && !odd_rows;
    even_frame_number = frame_number;
    return have_even_rows ? TMF8829_WAITING : TMF8829_FRAME_READY;
}

TMF8829_Result TMF8829_Poll(uint16_t distances_mm[TMF8829_MAX_PIXELS])
{
    if (active_mode == NULL) {
        return TMF8829_WAITING;
    }
    // 通过 SPI 轮询结果中断状态，无需接模块的 INT 引脚。
    uint8_t status = 0;
    if (!read_register(REG_INT_STATUS, &status, 1)) {
        have_even_rows = false;
        return TMF8829_FRAME_ERROR;
    }
    if ((status & INT_RESULT) == 0) {
        return TMF8829_WAITING;
    }

    const unsigned rows = active_mode->rows == 32 ? 16 : active_mode->rows;
    const uint16_t size = PREHEADER_SIZE + HEADER_SIZE + FOOTER_SIZE +
                          rows * active_mode->columns * PIXEL_SIZE;
    if (!write_byte(REG_INT_STATUS, INT_RESULT) ||
        !read_register(REG_FIFO_STATUS, subframe, size) ||
        (subframe[0] & FIFO_EMPTY) != 0) {
        have_even_rows = false;
        return TMF8829_FRAME_ERROR;
    }
    return decode_subframe(active_mode, size, distances_mm);
}
