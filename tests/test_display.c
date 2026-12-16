/**
 * @file    test_display.c
 * @brief   OLED 显示 PC 单测：用 tests/stub_oled.c 抓 I2C 帧，验证初始化序列、
 *          时间格式（毫秒补零、≥100s 不溢出）、底部状态条、脏页刷屏、失败丢帧。
 *
 * 编译（在 tests/ 下）：
 *   gcc -std=c99 -Wall -Wextra -Werror -O1 -I../Core/Inc \
 *       test_display.c stub_oled.c ../Core/Src/display.c -o build/test_display
 */
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "display.h"

#define FB_W 128
#define FB_H 64
#define FB_SIZE (FB_W * (FB_H / 8))

/* tests/stub_oled.c 的观测接口（测试替身，不建产品头文件）。 */
extern int stub_oled_write_count(void);
extern int stub_oled_frame_count(void);
extern const uint8_t *stub_oled_frame_data(int index);
extern int stub_oled_frame_len(int index);
extern int stub_oled_frame_addr(int index);
extern const uint8_t *stub_oled_fb(void);
extern void stub_oled_reset(void);
extern void stub_oled_fail_at(int write_index);

static int s_checks;
static int s_fails;

static void check_impl(int ok, const char *expr, int line)
{
    s_checks++;
    if (!ok) {
        s_fails++;
        printf("FAIL %s:%d: %s\n", __FILE__, line, expr);
    }
}

#define CHECK(cond) check_impl((cond) != 0, #cond, __LINE__)

typedef struct {
    int x0;
    int y0;
    int x1;
    int y1;
} box;

static int fb_pixel(const uint8_t *fb, int x, int y)
{
    if (x < 0 || x >= FB_W || y < 0 || y >= FB_H) {
        return 0;
    }
    return (fb[(y / 8) * FB_W + x] >> (y % 8)) & 1;
}

static box fb_bbox(const uint8_t *fb, int y0, int y1)
{
    box b;
    int x;
    int y;

    b.x0 = FB_W;
    b.y0 = FB_H;
    b.x1 = -1;
    b.y1 = -1;
    for (y = y0; y < y1; y++) {
        for (x = 0; x < FB_W; x++) {
            if (fb_pixel(fb, x, y) == 0) {
                continue;
            }
            if (x < b.x0) {
                b.x0 = x;
            }
            if (x > b.x1) {
                b.x1 = x;
            }
            if (y < b.y0) {
                b.y0 = y;
            }
            if (y > b.y1) {
                b.y1 = y;
            }
        }
    }
    return b;
}

static int region_ink(const uint8_t *fb, int y0, int y1)
{
    int x;
    int y;
    int count = 0;

    for (y = y0; y < y1; y++) {
        for (x = 0; x < FB_W; x++) {
            count += fb_pixel(fb, x, y);
        }
    }
    return count;
}

static int col_ink(const uint8_t *fb, int x0, int x1, int y0, int y1)
{
    int x;
    int y;
    int count = 0;

    for (y = y0; y < y1; y++) {
        for (x = x0; x < x1; x++) {
            count += fb_pixel(fb, x, y);
        }
    }
    return count;
}

/* 两帧显存的差异范围；完全相同返回 x0=FB_W, x1=-1。 */
static void fb_diff_range(const uint8_t *a, const uint8_t *b, box *out)
{
    int x;
    int y;

    out->x0 = FB_W;
    out->y0 = FB_H;
    out->x1 = -1;
    out->y1 = -1;
    for (y = 0; y < FB_H; y++) {
        for (x = 0; x < FB_W; x++) {
            if (fb_pixel(a, x, y) == fb_pixel(b, x, y)) {
                continue;
            }
            if (x < out->x0) {
                out->x0 = x;
            }
            if (x > out->x1) {
                out->x1 = x;
            }
            if (y < out->y0) {
                out->y0 = y;
            }
            if (y > out->y1) {
                out->y1 = y;
            }
        }
    }
}

static void snapshot(uint8_t *dst)
{
    memcpy(dst, stub_oled_fb(), FB_SIZE);
}

/* 让屏上内容与驱动影子和显存都归零，然后把帧计数清零。 */
static void blank_screen(void)
{
    display_clear();
    display_init();     /* 强制整屏重发全 0 */
    stub_oled_reset();  /* 之后的帧计数从 0 开始 */
}

static int frame_page(const uint8_t *frame, int len)
{
    int i;

    for (i = 1; i < len; i++) {
        if ((frame[i] & 0xF0) == 0xB0) {
            return frame[i] & 0x07;
        }
    }
    return -1;
}

/* [from, to) 之间所有 I2C 帧的字节数（含控制字），用来证明只发脏窗口。 */
static int frames_bytes(int from, int to)
{
    int i;
    int total = 0;

    for (i = from; i < to; i++) {
        total += stub_oled_frame_len(i);
    }
    return total;
}

/* 初始化：关显示 -> 配置 -> 清屏 -> 开显示，全部发往 0x3C。 */
static void test_init(void)
{
    int i;
    int data_frames = 0;
    int saw_off = 0;
    int saw_on = 0;
    int nonzero = 0;
    const uint8_t *f;

    display_clear();
    stub_oled_reset();
    display_init();

    CHECK(stub_oled_write_count() >= 10);
    CHECK(stub_oled_frame_len(0) == 2);
    f = stub_oled_frame_data(0);
    CHECK(f[0] == 0x00 && f[1] == 0xAE);           /* 第一帧关显示 */
    CHECK(stub_oled_frame_addr(0) == (int)OLED_I2C_ADDR);

    for (i = 0; i < stub_oled_frame_count(); i++) {
        int len = stub_oled_frame_len(i);

        f = stub_oled_frame_data(i);
        CHECK(stub_oled_frame_addr(i) == (int)OLED_I2C_ADDR);

        if (len == 129 && f[0] == 0x40) {
            int k;
            for (k = 1; k < len; k++) {
                if (f[k] != 0x00) {
                    nonzero++;
                }
            }
            data_frames++;
        } else if (len == 2 && f[0] == 0x00 && f[1] == 0xAE) {
            saw_off = 1;
        } else if (len == 2 && f[0] == 0x00 && f[1] == 0xAF) {
            saw_on = 1;
        }
    }

    CHECK(data_frames == 8);   /* 上电后第一次整屏清空：8 页 */
    CHECK(nonzero == 0);       /* 初值全 0 */
    CHECK(saw_off == 1);
    CHECK(saw_on == 1);

    /* 最后一帧必须是开显示（清屏之后）。 */
    i = stub_oled_frame_count() - 1;
    f = stub_oled_frame_data(i);
    CHECK(stub_oled_frame_len(i) == 2);
    CHECK(f[0] == 0x00 && f[1] == 0xAF);
    CHECK(region_ink(stub_oled_fb(), 0, FB_H) == 0);

    /* 重复 init 安全：仍然以开显示收尾。 */
    stub_oled_reset();
    display_init();
    display_init();
    i = stub_oled_frame_count() - 1;
    f = stub_oled_frame_data(i);
    CHECK(stub_oled_frame_len(i) == 2 && f[0] == 0x00 && f[1] == 0xAF);
}

/* 时间区：6 位大字 "SS.mmm"；毫秒/秒位权正确；≥100s 自动降倍不溢出。 */
static void test_time(void)
{
    uint8_t a[FB_SIZE];
    uint8_t b[FB_SIZE];
    box bb;
    box diff;

    blank_screen();

    /* 刷屏帧结构：只发有墨迹的页（1..4），每页先定位命令再发变化列窗口。 */
    display_show_time(12345u);
    CHECK(stub_oled_frame_count() == 8);     /* 4 页 × (定位 + 数据) */
    {
        int expect_page = -1;
        int data_frames = 0;
        int seen[8] = {0};
        int i;

        for (i = 0; i < stub_oled_frame_count(); i++) {
            const uint8_t *f = stub_oled_frame_data(i);
            int len = stub_oled_frame_len(i);

            CHECK(stub_oled_frame_addr(i) == (int)OLED_I2C_ADDR);

            if (len == 4 && f[0] == 0x00) {
                CHECK(expect_page < 0);
                expect_page = frame_page(f, len);
                CHECK(expect_page >= 1 && expect_page <= 4);
                seen[expect_page] = 1;
            } else {
                CHECK(expect_page >= 0);
                CHECK(len >= 2 && len <= 129);
                CHECK(f[0] == 0x40);
                expect_page = -1;
                data_frames++;
            }
        }
        CHECK(data_frames == 4);
        CHECK(expect_page == -1);
        CHECK(seen[1] && seen[2] && seen[3] && seen[4]);
    }

    /* 同样的内容再刷一次：脏页检测应该一个字节都不发。 */
    {
        int before = stub_oled_write_count();
        display_show_time(12345u);
        CHECK(stub_oled_write_count() == before);
    }

    /* 6 个字符按 4 倍放大：字宽 20、间距 1 -> 总宽 125，居中 x=1..125。
     * 首字符 '1' 的墨迹从字模第 2 列开始，所以左边界是 1+4=5。 */
    snapshot(a);
    bb = fb_bbox(a, 0, 48);
    CHECK(bb.x0 == 5);
    CHECK(bb.x1 == 125);
    CHECK(bb.y0 >= 8 && bb.y0 <= 12);
    CHECK(bb.y1 - bb.y0 + 1 == 28);          /* '1' 是满高字模 */
    CHECK(region_ink(a, 48, FB_H) == 0);     /* 不侵占状态条 */

    /* 位权：改毫秒个位只动第 6 槽（x=106..125）。 */
    display_show_time(0u);
    snapshot(a);
    {
        int f0 = stub_oled_frame_count();
        int f1;

        display_show_time(1u);
        f1 = stub_oled_frame_count();
        snapshot(b);
        CHECK(frames_bytes(f0, f1) <= 200);   /* 脏窗口刷屏，不是整屏 1032B */
        CHECK(frames_bytes(f0, f1) >= 4);
    }
    fb_diff_range(a, b, &diff);
    CHECK(diff.x0 >= 106 && diff.x1 <= 125);

    /* 毫秒十位：第 5 槽 x=85..104。 */
    display_show_time(0u);
    snapshot(a);
    display_show_time(10u);
    snapshot(b);
    fb_diff_range(a, b, &diff);
    CHECK(diff.x0 >= 85 && diff.x1 <= 104);

    /* 毫秒百位：第 4 槽 x=64..83。 */
    display_show_time(0u);
    snapshot(a);
    display_show_time(100u);
    snapshot(b);
    fb_diff_range(a, b, &diff);
    CHECK(diff.x0 >= 64 && diff.x1 <= 83);

    /* 秒个位：第 2 槽 x=22..41（"SS.mmm" 的字符序：S0 S1 . m m m）。 */
    display_show_time(0u);
    snapshot(a);
    display_show_time(1000u);
    snapshot(b);
    fb_diff_range(a, b, &diff);
    CHECK(diff.x0 >= 22 && diff.x1 <= 41);

    /* 秒十位：第 1 槽 x=1..20。 */
    display_show_time(0u);
    snapshot(a);
    display_show_time(10000u);
    snapshot(b);
    fb_diff_range(a, b, &diff);
    CHECK(diff.x0 >= 1 && diff.x1 <= 20);

    /* 零补位："00.000" 必须是 6 个字符宽，上面 x0=5/x1=125 已经验证。 */

    /* ≥100s：7 个字符（"123.456"）自动降到 3 倍，仍居中且不溢出。 */
    display_show_time(123456u);
    snapshot(a);
    bb = fb_bbox(a, 0, 48);
    CHECK(bb.x0 >= 7 && bb.x0 <= 13);
    CHECK(bb.x1 <= 122);
    CHECK(bb.y0 == 13 && bb.y1 == 33);       /* 21px 高 */
    CHECK(region_ink(a, 48, FB_H) == 0);

    /* 999.999 也不越界。 */
    display_show_time(999999u);
    snapshot(a);
    bb = fb_bbox(a, 0, 48);
    CHECK(bb.x0 >= 7 && bb.x1 <= 120);
    CHECK(region_ink(a, 48, FB_H) == 0);

    /* 极大值（秒 7 位）继续降倍，不能写穿 128 像素。 */
    display_show_time(0xFFFFFFFFu);
    snapshot(a);
    bb = fb_bbox(a, 0, 48);
    CHECK(bb.x0 >= 0 && bb.x1 <= FB_W - 1);
    CHECK(bb.y0 >= 12 && bb.y1 <= 36);
    CHECK(region_ink(a, 48, FB_H) == 0);

    /* 从 6 字符切到 7 字符：宽字换窄字后，左侧旧墨迹必须清掉。 */
    display_show_time(0u);          /* 6 字符，x=1..125 */
    display_show_time(123456u);     /* 7 字符，x=8..118 */
    snapshot(a);
    CHECK(col_ink(a, 0, 8, 0, 48) == 0);
}

/* 状态条：只写最底一行，16 字符截断，顶部时间区不被擦除。 */
static void test_status(void)
{
    uint8_t a[FB_SIZE];
    uint8_t b[FB_SIZE];
    box bb;

    blank_screen();
    display_show_status("RUN");
    CHECK(stub_oled_frame_count() == 2);     /* 底部只有第 7 页有字 */
    snapshot(a);
    CHECK(region_ink(a, 0, 48) == 0);        /* 不写时间区 */
    bb = fb_bbox(a, 48, FB_H);
    CHECK(bb.y0 >= 48 && bb.y0 <= 56);
    CHECK(bb.y1 == 62);                      /* 5x7 字模，底边留 1px */
    CHECK(bb.x0 >= 50 && bb.x0 <= 60);       /* "RUN" 3 字符居中 */
    CHECK(bb.y1 - bb.y0 + 1 == 7);

    /* 写状态条不能清掉时间区。 */
    blank_screen();
    display_show_time(12345u);
    snapshot(a);
    display_show_status("STOP");
    snapshot(b);
    CHECK(memcmp(a, b, 6 * FB_W) == 0);      /* y=0..47 的 6 页不变 */

    /* 超过 16 字符截断。 */
    blank_screen();
    display_show_status("ABCDEFGHIJKLMNOPQRST");
    snapshot(a);
    blank_screen();
    display_show_status("ABCDEFGHIJKLMNOP");
    snapshot(b);
    CHECK(memcmp(a, b, FB_SIZE) == 0);
    bb = fb_bbox(a, 48, FB_H);
    CHECK(bb.x0 == 16 && bb.x1 == 110);      /* 16*6-1 = 95px 居中 */

    /* 空串 = 只清底部。 */
    blank_screen();
    display_show_time(777u);
    snapshot(a);
    display_show_status("");
    snapshot(b);
    CHECK(region_ink(b, 48, FB_H) == 0);
    CHECK(memcmp(a, b, 6 * FB_W) == 0);

    /* 小写也走同一套 ASCII 字模。 */
    blank_screen();
    display_show_status("ready");
    snapshot(a);
    CHECK(region_ink(a, 48, FB_H) > 0);
}

/* I2C 写失败：立即丢帧，不重试、不续发剩余页，屏幕保持上一帧。 */
static void test_failure_drop(void)
{
    uint8_t a[FB_SIZE];
    int base;

    blank_screen();
    display_show_time(4321u);
    snapshot(a);
    CHECK(stub_oled_write_count() == 8);

    /* 第 1 页的数据帧失败：后面的页一帧都不许再发。 */
    base = stub_oled_write_count();
    stub_oled_fail_at(base + 1);
    display_show_time(9876u);
    CHECK(stub_oled_write_count() == base + 2);
    CHECK(memcmp(a, stub_oled_fb(), FB_SIZE) == 0);

    /* 第一帧命令就失败：只尝试一次。 */
    base = stub_oled_write_count();
    stub_oled_fail_at(base);
    display_show_time(1111u);
    CHECK(stub_oled_write_count() == base + 1);
    CHECK(memcmp(a, stub_oled_fb(), FB_SIZE) == 0);

    /* 恢复总线后正常补刷。 */
    stub_oled_fail_at(-1);
    base = stub_oled_write_count();
    display_show_time(2222u);
    CHECK(stub_oled_write_count() > base);
    CHECK(memcmp(a, stub_oled_fb(), FB_SIZE) != 0);
}

int main(void)
{
    test_init();
    test_time();
    test_status();
    test_failure_drop();

    if (s_fails != 0) {
        printf("test_display: %d/%d checks FAILED\n", s_fails, s_checks);
        return 1;
    }
    printf("test_display: PASS (%d checks)\n", s_checks);
    return 0;
}