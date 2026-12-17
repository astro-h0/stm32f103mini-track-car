/**
 * @file    telemetry.c
 * @brief   串口遥测模块：固定周期输出一行文本，字段含义见 telemetry.h。
 *
 * 发送节拍用“下一次允许发送的时刻”而非累加，避免偶发阻塞后突然连发多行。
 * 只在到达周期时组装并发送，未到周期立即返回，对 5ms 控制环影响可忽略。
 */
#include "telemetry.h"
#include "config.h"
#include "board.h"

static uint32_t s_next;     /* 下一次允许发送的毫秒时刻 */

void telemetry_init(uint32_t now_ms)
{
    s_next = now_ms;
}

void telemetry_task(uint32_t now_ms, const telemetry_frame_t *f)
{
    /* 无符号差值比较，天然处理 millis() 回绕 */
    if ((uint32_t)(now_ms - s_next) < TELEMETRY_PERIOD_MS) {
        return;
    }
    s_next = now_ms;

    /* 单行格式：st=状态 m=掩码 e=误差 l/r=左右PWM f/r=正反圈数 v=电池mV c=故障码
     * 只发 '\n'，换行前的 '\r' 由 dbg_write 统一补（USB 端收到 \r\n） */
    dbg_printf("st=%u m=%u e=%d l=%d r=%d f=%u r=%u v=%u c=%u\n",
               (unsigned)f->state, (unsigned)f->mask, (int)f->err,
               (int)f->pwm_l, (int)f->pwm_r,
               (unsigned)f->fwd_cnt, (unsigned)f->rev_cnt,
               (unsigned)f->battery_mv, (unsigned)f->fault);
}
