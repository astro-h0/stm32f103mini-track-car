/**
 * @file    display.c
 * @brief   SSD1306 128x64 I2C OLED 驱动（题目二：屏幕显示计时）。
 *
 * 硬件：0.96 寸 SSD1306，7 位地址 0x3C（config.h 的 OLED_I2C_ADDR），
 *       挂在 I2C1：PB6=SCL / PB7=SDA，由 board.c 初始化。
 *
 * 实现要点：
 *   - 本地 1KB 显存 s_fb[8][128]，所有绘制先落在 RAM，最后一并刷屏；
 *   - 刷屏带脏页/脏列窗口：只给“和上次成功刷过的内容不同”的页、且只发
 *     该页里变化的最左..最右列。满屏 1024B 在 400kHz 下要约 23ms，会压住
 *     5ms 控制拍；只刷新变化的时间数字通常只有几十到一两百字节（约 1~3ms）；
 *   - 任何一次 board_i2c_write 失败就立即放弃这一帧（不重试、不延时），
 *     仅更新已成功发出的页；初始化失败则由下一次刷新重试；
 *   - 时间区占 y=0..15，遥测占 y=16..55，状态条占 y=56..63。
 *
 * 字体：内置 5x7 ASCII 点阵（0x20..0x7E），计时数字为 2 倍大小。
 */
#include "display.h"
#include "board.h"
#include "config.h"

#include <stdio.h>
#include <string.h>

#define OLED_W              128u
#define OLED_H              64u
#define OLED_PAGES          (OLED_H / 8u)
#define OLED_FB_SIZE        (OLED_W * OLED_PAGES)

#define OLED_CTRL_CMD       0x00u   /* 后续字节是命令 */
#define OLED_CTRL_DATA      0x40u   /* 后续字节是显存数据 */

#define OLED_TIME_BOTTOM    16u     /* 时间区 y=0..15 */
#define OLED_READINGS_Y     24u     /* 下方 four 8px rows y=24..55 */
#define OLED_STATUS_Y       56u     /* 状态条起始行（5x7 字模，底边留 1px） */
#define OLED_STATUS_MAX     16u     /* 状态条最多 16 个字符 */
#define OLED_TEXT_COLUMNS   (OLED_W / 6u)

#define OLED_TIME_SCALE     2

/* 内置 5x7 点阵：每个字符 5 列，bit0=最上一行（经典 glcdfont 布局）。
 * 覆盖 0x20(' ')..0x7E('~')，下标 = ASCII - 0x20。 */
static const uint8_t s_font5x7[95][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, /* 0x20 ' '  */
    {0x00, 0x00, 0x5F, 0x00, 0x00}, /* ! */
    {0x00, 0x07, 0x00, 0x07, 0x00}, /* " */
    {0x14, 0x7F, 0x14, 0x7F, 0x14}, /* # */
    {0x24, 0x2A, 0x7F, 0x2A, 0x12}, /* $ */
    {0x23, 0x13, 0x08, 0x64, 0x62}, /* % */
    {0x36, 0x49, 0x55, 0x22, 0x50}, /* & */
    {0x00, 0x05, 0x03, 0x00, 0x00}, /* ' */
    {0x00, 0x1C, 0x22, 0x41, 0x00}, /* ( */
    {0x00, 0x41, 0x22, 0x1C, 0x00}, /* ) */
    {0x14, 0x08, 0x3E, 0x08, 0x14}, /* * */
    {0x08, 0x08, 0x3E, 0x08, 0x08}, /* + */
    {0x00, 0x50, 0x30, 0x00, 0x00}, /* , */
    {0x08, 0x08, 0x08, 0x08, 0x08}, /* - */
    {0x00, 0x60, 0x60, 0x00, 0x00}, /* . */
    {0x20, 0x10, 0x08, 0x04, 0x02}, /* / */
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, /* 0 */
    {0x00, 0x42, 0x7F, 0x40, 0x00}, /* 1 */
    {0x42, 0x61, 0x51, 0x49, 0x46}, /* 2 */
    {0x21, 0x41, 0x45, 0x4B, 0x31}, /* 3 */
    {0x18, 0x14, 0x12, 0x7F, 0x10}, /* 4 */
    {0x27, 0x45, 0x45, 0x45, 0x39}, /* 5 */
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, /* 6 */
    {0x01, 0x71, 0x09, 0x05, 0x03}, /* 7 */
    {0x36, 0x49, 0x49, 0x49, 0x36}, /* 8 */
    {0x06, 0x49, 0x49, 0x29, 0x1E}, /* 9 */
    {0x00, 0x36, 0x36, 0x00, 0x00}, /* : */
    {0x00, 0x56, 0x36, 0x00, 0x00}, /* ; */
    {0x08, 0x14, 0x22, 0x41, 0x00}, /* < */
    {0x14, 0x14, 0x14, 0x14, 0x14}, /* = */
    {0x00, 0x41, 0x22, 0x14, 0x08}, /* > */
    {0x02, 0x01, 0x51, 0x09, 0x06}, /* ? */
    {0x32, 0x49, 0x79, 0x41, 0x3E}, /* @ */
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, /* A */
    {0x7F, 0x49, 0x49, 0x49, 0x36}, /* B */
    {0x3E, 0x41, 0x41, 0x41, 0x22}, /* C */
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, /* D */
    {0x7F, 0x49, 0x49, 0x49, 0x41}, /* E */
    {0x7F, 0x09, 0x09, 0x09, 0x01}, /* F */
    {0x3E, 0x41, 0x41, 0x51, 0x32}, /* G */
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, /* H */
    {0x00, 0x41, 0x7F, 0x41, 0x00}, /* I */
    {0x20, 0x40, 0x41, 0x3F, 0x01}, /* J */
    {0x7F, 0x08, 0x14, 0x22, 0x41}, /* K */
    {0x7F, 0x40, 0x40, 0x40, 0x40}, /* L */
    {0x7F, 0x02, 0x04, 0x02, 0x7F}, /* M */
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, /* N */
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, /* O */
    {0x7F, 0x09, 0x09, 0x09, 0x06}, /* P */
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, /* Q */
    {0x7F, 0x09, 0x19, 0x29, 0x46}, /* R */
    {0x46, 0x49, 0x49, 0x49, 0x31}, /* S */
    {0x01, 0x01, 0x7F, 0x01, 0x01}, /* T */
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, /* U */
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, /* V */
    {0x7F, 0x20, 0x18, 0x20, 0x7F}, /* W */
    {0x63, 0x14, 0x08, 0x14, 0x63}, /* X */
    {0x03, 0x04, 0x78, 0x04, 0x03}, /* Y */
    {0x61, 0x51, 0x49, 0x45, 0x43}, /* Z */
    {0x00, 0x00, 0x7F, 0x41, 0x41}, /* [ */
    {0x02, 0x04, 0x08, 0x10, 0x20}, /* \ */
    {0x41, 0x41, 0x7F, 0x00, 0x00}, /* ] */
    {0x04, 0x02, 0x01, 0x02, 0x04}, /* ^ */
    {0x40, 0x40, 0x40, 0x40, 0x40}, /* _ */
    {0x00, 0x01, 0x02, 0x04, 0x00}, /* ` */
    {0x20, 0x54, 0x54, 0x54, 0x78}, /* a */
    {0x7F, 0x48, 0x44, 0x44, 0x38}, /* b */
    {0x38, 0x44, 0x44, 0x44, 0x20}, /* c */
    {0x38, 0x44, 0x44, 0x48, 0x7F}, /* d */
    {0x38, 0x54, 0x54, 0x54, 0x18}, /* e */
    {0x08, 0x7E, 0x09, 0x01, 0x02}, /* f */
    {0x0C, 0x52, 0x52, 0x52, 0x3E}, /* g */
    {0x7F, 0x08, 0x04, 0x04, 0x78}, /* h */
    {0x00, 0x44, 0x7D, 0x40, 0x00}, /* i */
    {0x20, 0x40, 0x44, 0x3D, 0x00}, /* j */
    {0x7F, 0x10, 0x28, 0x44, 0x00}, /* k */
    {0x00, 0x41, 0x7F, 0x40, 0x00}, /* l */
    {0x7C, 0x04, 0x18, 0x04, 0x78}, /* m */
    {0x7C, 0x08, 0x04, 0x04, 0x78}, /* n */
    {0x38, 0x44, 0x44, 0x44, 0x38}, /* o */
    {0x7C, 0x14, 0x14, 0x14, 0x08}, /* p */
    {0x08, 0x14, 0x14, 0x18, 0x7C}, /* q */
    {0x7C, 0x08, 0x04, 0x04, 0x08}, /* r */
    {0x48, 0x54, 0x54, 0x54, 0x20}, /* s */
    {0x04, 0x3F, 0x44, 0x40, 0x20}, /* t */
    {0x3C, 0x40, 0x40, 0x20, 0x7C}, /* u */
    {0x1C, 0x20, 0x40, 0x20, 0x1C}, /* v */
    {0x3C, 0x40, 0x30, 0x40, 0x3C}, /* w */
    {0x44, 0x28, 0x10, 0x28, 0x44}, /* x */
    {0x0C, 0x50, 0x50, 0x50, 0x3C}, /* y */
    {0x44, 0x64, 0x54, 0x4C, 0x44}, /* z */
    {0x00, 0x08, 0x36, 0x41, 0x00}, /* { */
    {0x00, 0x00, 0x7F, 0x00, 0x00}, /* | */
    {0x00, 0x41, 0x36, 0x08, 0x00}, /* } */
    {0x08, 0x04, 0x08, 0x10, 0x08}  /* ~ */
};

/* 本地显存：地址 = (y/8)*128 + x，bit(y%8) = 该像素。 */
static uint8_t s_fb[OLED_FB_SIZE];

/* 上次成功刷到屏上的内容（影子显存），用来算脏页/脏列。 */
static uint8_t s_shadow[OLED_FB_SIZE];
/* 0 = 上电后还没建立过一次完整显存，第一次刷屏必须整屏发。 */
static uint8_t s_shadow_ready;
static uint8_t s_panel_ready;

/* ---------------------------------------------------------------- 显存绘制 */

static void fb_pixel(int x, int y)
{
    if (x < 0 || x >= (int)OLED_W || y < 0 || y >= (int)OLED_H) {
        return;
    }
    s_fb[((uint16_t)y / 8u) * OLED_W + (uint16_t)x] |=
        (uint8_t)(1u << ((uint16_t)y % 8u));
}

/* 清掉 [y0, y1) 这些行（页对齐操作，避免整屏 memset 冲掉另一半）。 */
static void fb_clear_rows(int y0, int y1)
{
    int page0;
    int page1;

    if (y0 < 0) {
        y0 = 0;
    }
    if (y1 > (int)OLED_H) {
        y1 = (int)OLED_H;
    }
    if (y0 >= y1) {
        return;
    }
    page0 = y0 / 8;
    page1 = (y1 - 1) / 8;
    memset(&s_fb[page0 * (int)OLED_W], 0,
           (size_t)(page1 - page0 + 1) * OLED_W);
}

static const uint8_t *font_glyph(char c)
{
    unsigned int idx;

    if (c < 0x20 || c > 0x7E) {
        c = '?';
    }
    idx = (unsigned int)(c - 0x20);
    return s_font5x7[idx];
}

/* 把一个 5x7 字模按 scale 倍放大画到 (x, y)。 */
static void fb_glyph(int x, int y, const uint8_t *glyph, int scale)
{
    int col;
    int row;
    int dx;
    int dy;

    for (col = 0; col < 5; col++) {
        uint8_t bits = glyph[col];
        for (row = 0; row < 7; row++) {
            if ((bits & (uint8_t)(1u << row)) == 0u) {
                continue;
            }
            for (dy = 0; dy < scale; dy++) {
                for (dx = 0; dx < scale; dx++) {
                    fb_pixel(x + col * scale + dx, y + row * scale + dy);
                }
            }
        }
    }
}

/* ---------------------------------------------------------------- I2C 发送 */

/* 发一帧命令（首字节 0x00 = 命令控制字）。失败直接返回，不重试。 */
static int oled_cmd(const uint8_t *cmds, uint16_t len)
{
    uint8_t buf[1u + 32u];

    if (len > 32u) {
        return -1;
    }
    buf[0] = OLED_CTRL_CMD;
    memcpy(&buf[1], cmds, len);
    return board_i2c_write((uint8_t)OLED_I2C_ADDR, buf, (uint16_t)(len + 1u));
}

/* 整屏刷新：只发脏页；每页只发“变化的列窗口”。任一步失败即丢弃本帧。 */
static int oled_flush(void)
{
    uint8_t buf[1u + OLED_W];
    uint8_t page;
    uint8_t full = (s_shadow_ready == 0u) ? 1u : 0u;

    for (page = 0u; page < OLED_PAGES; page++) {
        uint16_t base = (uint16_t)page * OLED_W;
        int x0 = 0;
        int x1 = (int)OLED_W - 1;
        int x;
        uint16_t count;
        uint8_t addr_cmds[4];

        if (full == 0u) {
            x0 = -1;
            x1 = -1;
            for (x = 0; x < (int)OLED_W; x++) {
                if (s_fb[base + (uint16_t)x] != s_shadow[base + (uint16_t)x]) {
                    if (x0 < 0) {
                        x0 = x;
                    }
                    x1 = x;
                }
            }
            if (x0 < 0) {
                continue; /* 这一页没变，一个字节都不发 */
            }
        }

        addr_cmds[0] = OLED_CTRL_CMD;
        addr_cmds[1] = (uint8_t)(0xB0u | page);          /* 页地址 */
        addr_cmds[2] = (uint8_t)(x0 & 0x0F);             /* 列低 4 位 */
        addr_cmds[3] = (uint8_t)(0x10u | (x0 >> 4));     /* 列高 4 位 */
        if (board_i2c_write((uint8_t)OLED_I2C_ADDR, addr_cmds,
                            (uint16_t)sizeof(addr_cmds)) != 0) {
            return -1;
        }

        count = (uint16_t)(x1 - x0 + 1);
        buf[0] = OLED_CTRL_DATA;
        memcpy(&buf[1], &s_fb[base + (uint16_t)x0], count);
        if (board_i2c_write((uint8_t)OLED_I2C_ADDR, buf,
                            (uint16_t)(count + 1u)) != 0) {
            return -1;
        }

        /* 只有真正发出去的部分才更新影子。 */
        memcpy(&s_shadow[base + (uint16_t)x0], &s_fb[base + (uint16_t)x0],
               count);
    }

    s_shadow_ready = 1u;
    return 0;
}

/* ---------------------------------------------------------------- 时间格式 */

/* 把毫秒格式化成 "SS.mmm"（秒至少两位，超过 99s 自动扩展为三位及以上）。 */
static int format_time(uint32_t elapsed_ms, char *out)
{
    uint32_t sec = elapsed_ms / 1000u;
    uint32_t msec = elapsed_ms % 1000u;
    char digits[10];
    int n = 0;
    int i;

    do {
        digits[n++] = (char)('0' + (sec % 10u));
        sec /= 10u;
    } while (sec != 0u);
    while (n < 2) {
        digits[n++] = '0';
    }
    for (i = n - 1; i >= 0; i--) {
        out[n - 1 - i] = digits[i];
    }
    out[n++] = '.';
    out[n++] = (char)('0' + (msec / 100u));
    out[n++] = (char)('0' + ((msec / 10u) % 10u));
    out[n++] = (char)('0' + (msec % 10u));
    return n;
}

/* ---------------------------------------------------------------- 公共接口 */

static void oled_start_panel(void)
{
    static const uint8_t off_seq[] = {0xAEu};
    /* 时钟分频 / 复用比 / 显示偏移 / 起始行 / 电荷泵 */
    static const uint8_t timing_seq[] = {
        0xD5u, 0x80u,   /* 时钟分频：默认 */
        0xA8u, 0x3Fu,   /* 复用比：64 行 */
        0xD3u, 0x00u,   /* 显示偏移 0 */
        0x40u,          /* 起始行 0 */
        0x8Du, 0x14u    /* 电荷泵开（0.96 寸模块必须） */
    };
    /* 页寻址与刷新使用的 B0..B7 及列地址命令配套。 */
    static const uint8_t memory_seq[] = {
        0x20u, 0x02u,   /* 页寻址模式 */
        0xA1u,          /* 列 127 -> SEG0 */
        0xC8u,          /* COM 反向扫描 */
        0xDAu, 0x12u    /* COM 引脚配置：交替 */
    };
    /* 对比度 / 预充电 / VCOMH / 整屏点亮关 / 正常显示 / 关滚动 */
    static const uint8_t panel_seq[] = {
        0x81u, 0xCFu,   /* 对比度 */
        0xD9u, 0xF1u,   /* 预充电周期 */
        0xDBu, 0x40u,   /* VCOMH */
        0xA4u,          /* 输出跟随显存 */
        0xA6u,          /* 正常显示（非反色） */
        0x2Eu           /* 关滚动 */
    };
    static const uint8_t on_seq[] = {0xAFu};

    /* 初始化失败后，下一帧重试，保留期间绘制的内容。 */
    s_shadow_ready = 0u;
    if (oled_cmd(off_seq, (uint16_t)sizeof(off_seq)) == 0 &&
        oled_cmd(timing_seq, (uint16_t)sizeof(timing_seq)) == 0 &&
        oled_cmd(memory_seq, (uint16_t)sizeof(memory_seq)) == 0 &&
        oled_cmd(panel_seq, (uint16_t)sizeof(panel_seq)) == 0 &&
        oled_flush() == 0 &&
        oled_cmd(on_seq, (uint16_t)sizeof(on_seq)) == 0) {
        s_panel_ready = 1u;
    }
}

static void oled_refresh(void)
{
    if (s_panel_ready) {
        (void)oled_flush();
    } else {
        oled_start_panel();
    }
}

void display_init(void)
{
    memset(s_fb, 0, sizeof(s_fb));
    s_panel_ready = 0u;
    oled_start_panel();
}

void display_clear(void)
{
    memset(s_fb, 0, sizeof(s_fb));
}

static void draw_time(uint32_t elapsed_ms)
{
    char text[12];
    int len = format_time(elapsed_ms, text);
    int stride = 5 * OLED_TIME_SCALE + 1;
    int width = len * stride - 1;
    int x = ((int)OLED_W - width) / 2;
    int y = ((int)OLED_TIME_BOTTOM - 7 * OLED_TIME_SCALE) / 2;
    int i;

    fb_clear_rows(0, (int)OLED_TIME_BOTTOM);
    for (i = 0; i < len; i++) {
        fb_glyph(x + i * stride, y, font_glyph(text[i]), OLED_TIME_SCALE);
    }
}

void display_show_time(uint32_t elapsed_ms)
{
    draw_time(elapsed_ms);
    oled_refresh();
}

static void draw_readings_row(int y, const char *text)
{
    int col;

    for (col = 0; text[col] != '\0'; col++) {
        fb_glyph(1 + col * 6, y, font_glyph(text[col]), 1);
    }
}

void display_show_readings(uint32_t elapsed_ms, const telemetry_frame_t *f)
{
    char line[OLED_TEXT_COLUMNS + 1u];

    draw_time(elapsed_ms);
    fb_clear_rows((int)OLED_READINGS_Y, (int)OLED_STATUS_Y);

    snprintf(line, sizeof(line), "st=%u m=%u e=%d", (unsigned)f->state,
             (unsigned)f->mask, (int)f->err);
    draw_readings_row(OLED_READINGS_Y, line);

    snprintf(line, sizeof(line), "L=%d R=%d", (int)f->pwm_l, (int)f->pwm_r);
    draw_readings_row(OLED_READINGS_Y + 8, line);

    snprintf(line, sizeof(line), "f=%u r=%u c=%u", (unsigned)f->fwd_cnt,
             (unsigned)f->rev_cnt, (unsigned)f->fault);
    draw_readings_row(OLED_READINGS_Y + 16, line);

    snprintf(line, sizeof(line), "v=%u mV", (unsigned)f->battery_mv);
    draw_readings_row(OLED_READINGS_Y + 24, line);
    oled_refresh();
}

static const char *route_cmd_text(route_cmd_t cmd)
{
    switch (cmd) {
    case ROUTE_STRAIGHT: return "STRAIGHT";
    case ROUTE_LEFT:     return "LEFT";
    case ROUTE_RIGHT:    return "RIGHT";
    case ROUTE_LEFT_SLOW: return "LEFT-SLOW";
    case ROUTE_CLIMB:    return "CLIMB";
    case ROUTE_STOP:
    default:             return "STOP";
    }
}

void display_show_progress(uint8_t cross_no, route_cmd_t cmd)
{
    char line[OLED_TEXT_COLUMNS + 1u];

    /* 进度行占 y=24..30（页 3）；顺带清掉页 4（y=32..39），
     * 避免残留旧遥测行。顶部时间区与底部状态条不动。 */
    fb_clear_rows((int)OLED_READINGS_Y, (int)OLED_READINGS_Y + 16);

    if (cross_no == 0u) {
        snprintf(line, sizeof(line), "P=00 ----");
    } else {
        snprintf(line, sizeof(line), "P=%02u %s", (unsigned)cross_no,
                 route_cmd_text(cmd));
    }
    draw_readings_row(OLED_READINGS_Y, line);
    oled_refresh();
}

void display_show_status(const char *status)
{
    char text[OLED_STATUS_MAX];
    int len = 0;
    int x;
    int y;
    int i;

    fb_clear_rows((int)OLED_STATUS_Y, (int)OLED_H);

    if (status != NULL) {
        while (len < (int)OLED_STATUS_MAX && status[len] != '\0') {
            char c = status[len];
            text[len] = (c >= 0x20 && c <= 0x7E) ? c : '?';
            len++;
        }
    }

    if (len > 0) {
        /* 1 倍字模：字宽 5px + 1px 间距，16 字符 = 95px，居中。 */
        x = ((int)OLED_W - (len * 6 - 1)) / 2;
        y = (int)OLED_STATUS_Y;
        for (i = 0; i < len; i++) {
            fb_glyph(x + i * 6, y, font_glyph(text[i]), 1);
        }
    }

    oled_refresh();
}
