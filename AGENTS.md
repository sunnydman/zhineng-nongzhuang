# 项目协作与改动规范（适用于所有 AI 助手）

本仓库为智能农装芒果疏果机器人三板工程：`chassis/`（Mega 2560，PlatformIO）、`openmv/`（左相机，看果树/青果）、`openmv_carpet/`（右相机，看毛毯）。

## 1. 改动前先讲清，单次只解决一件事
- 改代码前先用大白话说明：**准备改哪几个文件、大概改什么、会不会影响其他功能**，经确认后再动手。
- 每次只解决一个明确问题（不要一次同时大改巡线、平移和视觉三个模块）。
- 改完后必须给出简洁的 **改动清单**（文件名 + 参数旧值 → 新值，或新增/修改的逻辑要点）。

## 2. 调参与目录边界
- 现场底盘与击打调参只改 [chassis/include/tune_params.h](chassis/include/tune_params.h)，不要在无关驱动文件里硬编码魔数。
- 引脚与物理常数锁在 [chassis/include/board_pins.h](chassis/include/board_pins.h)，除非改硬件接线否则不动。
- 比赛固件用 PlatformIO 环境 `match`（`chassis/src/apps/match/main.cpp`）；硬件体检/单步测试用 `diag`（`chassis/src/apps/diag/main.cpp`，永远上电安全待机）。**严禁为了测试去临时改 `AUTO_START_MODE`，直接烧 `diag` 即可。**
- 视觉参数只改 [openmv/config.py](openmv/config.py) 与 [openmv_carpet/main.py](openmv_carpet/main.py)。

## 3. 安全红线与版本管理
- 烧录 `env:match`（默认 `AUTO_START_MODE = 2` 自动发车）前，必须先确认 **12V 电池开关已关闭**；架空测轮子前，必须先确认 **四轮已离地**。
- 未经明确确认，禁止执行 `git commit`、`git push`、`git reset --hard`、`git clean -fd` 或修改已有版本标签（如 `v1`、`v2`）。
- 大重构或试验新策略时，先开新分支验证，绝不破坏已验证的稳定标签。
- 不提交 `compile_commands.json`、`.pio/` 等本地构建产物。
