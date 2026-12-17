/**
 * @file    stub_oled.c
 * @brief   PC 端测试替身：假 board_i2c_write，把 SSD1306 命令/数据帧记进缓冲区。
 *
 * 只实现 display.c 用到的 board_i2c_write()，因此 test_display 不需要
 * 链接整个 stub_board.c（也不会把电机/按键替身牵进来）。
 *
 * 观测接口（故意不建头文件，测试里 extern 声明；只属于测试，不属于产品接口）：
 *   stub_oled_reset()          清空帧记录、显存镜像与写计数，并复位 fail 设置
 *   stub_oled_write_count()    到目前为止 board_i2c_write 被调用的次数
 *   stub_oled_frame_count()    已保存的帧数（最多 STUB_OLED_MAX_FRAMES）
 *   stub_oled_frame_data(i)    第 i 帧的原始字节（含控制字）
 *   stub_oled_frame_len(i)     第 i 帧长度
 *   stub_oled_frame_addr(i)    第 i 帧的目标 7 位地址
 *   stub_oled_fb()             按页命令重放出来的 1KB 显存镜像
 *   stub_oled_fail_at(n)       让第 n 次写入（0 基）返回 -1，模拟 NACK/超时；
 *                              n < 0 表示恢复正常
 */
#include <string.h>

#include "board.h"

#define STUB_OLED_FB_SIZE    (128u * 8u)
#define STUB_OLED_MAX_FRAMES 64
#define STUB_OLED_MAX_LEN    160

typedef struct {
    uint8_t  addr;
    uint16_t len;
    uint8_t  data[STUB_OLED_MAX_LEN];
} stub_oled_frame;

static uint8_t        s_fb[STUB_OLED_FB_SIZE];
static stub_oled_frame s_frames[STUB_OLED_MAX_FRAMES];
static int            s_frame_count;
static int            s_write_count;
static int            s_fail_at = -1;
static uint8_t        s_page;
static uint8_t        s_col;
static uint8_t        s_page_addressing;

int board_i2c_write(uint8_t addr7, const uint8_t *buf, uint16_t len)
{
    int index = s_write_count;
    stub_oled_frame *frame;

    s_write_count++;

    if (index < STUB_OLED_MAX_FRAMES) {
        frame = &s_frames[index];
        frame->addr = addr7;
        frame->len = len;
        memset(frame->data, 0, sizeof(frame->data));
        if (buf != NULL && len > 0u) {
            uint16_t copy = (len > STUB_OLED_MAX_LEN)
                                ? (uint16_t)STUB_OLED_MAX_LEN
                                : len;
            memcpy(frame->data, buf, copy);
            if (len > STUB_OLED_MAX_LEN) {
                frame->len = STUB_OLED_MAX_LEN;
            }
        }
        s_frame_count++;
    }

    /* 模拟总线故障：本次写入不落到屏幕，由 display.c 决定丢帧。 */
    if (index == s_fail_at) {
        return -1;
    }

    if (buf == NULL || len == 0u) {
        return 0;
    }

    if (buf[0] == 0x00u) {
        /* 命令帧：display.c 每页刷屏前发 00 B0|page x0低 x0高。 */
        uint16_t i;
        for (i = 1u; i < len; i++) {
            if (buf[i] == 0x20u && (uint16_t)(i + 1u) < len) {
                s_page_addressing = (buf[++i] == 0x02u);
            } else if (s_page_addressing && (buf[i] & 0xF0u) == 0xB0u &&
                       (uint16_t)(i + 2u) < len) {
                s_page = (uint8_t)(buf[i] & 0x07u);
                s_col = (uint8_t)(((buf[i + 2u] & 0x0Fu) << 4) |
                                  (buf[i + 1u] & 0x0Fu));
            }
        }
    } else if (buf[0] == 0x40u) {
        /* 数据帧：从当前页 s_col 列开始，最多写到第 127 列。 */
        uint16_t copy = (uint16_t)(len - 1u);
        uint16_t room = (uint16_t)(128u - s_col);

        if (copy > room) {
            copy = room;
        }
        memcpy(&s_fb[(uint16_t)s_page * 128u + s_col], &buf[1], copy);
    }

    return 0;
}

void stub_oled_clear_frames(void)
{
    memset(s_frames, 0, sizeof(s_frames));
    s_frame_count = 0;
    s_write_count = 0;
    s_fail_at = -1;
}

void stub_oled_reset(void)
{
    stub_oled_clear_frames();
    memset(s_fb, 0, sizeof(s_fb));
    s_page = 0u;
    s_col = 0u;
    s_page_addressing = 0u;
}

void stub_oled_fail_at(int write_index)
{
    s_fail_at = write_index;
}

int stub_oled_write_count(void)
{
    return s_write_count;
}

int stub_oled_frame_count(void)
{
    return s_frame_count;
}

const uint8_t *stub_oled_frame_data(int index)
{
    if (index < 0 || index >= s_frame_count || index >= STUB_OLED_MAX_FRAMES) {
        return NULL;
    }
    return s_frames[index].data;
}

int stub_oled_frame_len(int index)
{
    if (index < 0 || index >= s_frame_count || index >= STUB_OLED_MAX_FRAMES) {
        return 0;
    }
    return (int)s_frames[index].len;
}

int stub_oled_frame_addr(int index)
{
    if (index < 0 || index >= s_frame_count || index >= STUB_OLED_MAX_FRAMES) {
        return -1;
    }
    return (int)s_frames[index].addr;
}

const uint8_t *stub_oled_fb(void)
{
    return s_fb;
}
