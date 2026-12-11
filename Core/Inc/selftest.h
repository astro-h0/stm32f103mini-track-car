/**
 * @file    selftest.h
 * @brief   电机 + 红外模块自检程序入口（由 config.h 的 SELF_TEST_MODE 打开）。
 */
#ifndef SELFTEST_H
#define SELFTEST_H

/** 电机/红外自检主循环；不返回（内部死循环），只用 millis() 非阻塞调度。 */
void selftest_run(void);

#endif /* SELFTEST_H */
