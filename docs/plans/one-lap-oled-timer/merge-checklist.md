# 合并检查清单

按顺序执行；每组合入后跑一次 `bash tests/run_tests.sh`。

## 0. 合并前（主会话）

- [ ] `git status` 干净；`git log --oneline -1` 是预期提交
- [ ] 分支基于 `baseline-20261216-2`（`git merge-base --is-ancestor baseline-20261216-2 <分支>`）
- [ ] 合并前看一遍 `git diff baseline-20261216-2...<分支>`，确认只动了允许路径
- [ ] 分支的 `status/<slug>.md` 已更新：测试命令 + 输出摘要 + 上板结论（或 unverified）

## 1. 合并 B1 feat/oled-timer

- [ ] `git merge --no-ff feat/oled-timer`
- [ ] 主会话接线（B1 不允许做的两件事）：
  - [ ] `tests/run_tests.sh` 增加 display/run_timer 两个 case 行
  - [ ] `Project/BH-F103.uvprojx` 加 `display.c`、`run_timer.c` 文件条目（Keil 里编译通过）
- [ ] `bash tests/run_tests.sh` 全绿（含 B1 新增的 2 项）
- [ ] 提交接线：`master: 接入 OLED/计时模块（run_tests + Keil 工程）`

## 2. 合并 B2 feat/cross-stop

- [ ] 确认 B2 的 `status/cross-stop.md` 写了“已交还样机”与本轮 3 次停车距离
- [ ] `git merge --no-ff feat/cross-stop`
- [ ] 接线：`run_tests.sh` 加 stop_run case；`uvprojx` 加 `stop_run.c`
- [ ] `bash tests/run_tests.sh` 全绿
- [ ] 提交接线：`master: 接入十字停车模块（run_tests + Keil 工程）`
- [ ] `git tag baseline-20261217-1`（或当日下一个序号）——B3 的起点

## 3. 合并 B3 feat/one-lap-run

- [ ] B3 基于最新 master/tag 拉出；`git merge --no-ff feat/one-lap-run`
- [ ] `bash tests/run_tests.sh` 全绿（含 1 圈流程仿真）
- [ ] 上板 3 次，记录：用时、停车距离、是否按时停表
- [ ] 检查 `ST_DONE` 行为：不再前进、计时冻结、屏幕保持最终时间
- [ ] 提交 + `git tag release-20261217-1`（或当日下一个序号）

## 4. 收尾

- [ ] README/文档与实际行为一致（启动键、OLED 布局、停车参数）
- [ ] `git branch -d feat/*`（确认都已合入）
- [ ] 把 3 次成绩写进 `docs/plans/one-lap-oled-timer/status/` 或 README 末尾
- [ ] 若 5cm 未达标：记录当前距离与下一步参数（RAMP/HOLD/进弯降速），不要写“通过”