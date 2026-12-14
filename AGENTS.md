# 工作区与 AI 协作硬规则（适用于所有 AI 助手）

本仓库为智能农装芒果疏果机器人三板工程：`chassis/`（Mega 2560，PlatformIO）、`openmv/`（左相机，看果树/青果）、`openmv_carpet/`（右相机，看毛毯）。

## 1. 严禁制造垃圾与无意义备份
- **禁止副本备份**：严禁新建 `*.bak`、`*.old`、`*.orig`、`*.tmp`、`*_bak*`、`*_old*`、`*_backup*`、`*_v[0-9]*`、`*_copy*`、`*_new*`、`backup/` 等任何备份文件或目录；历史版本全部由 Git 管理。
- **禁止注释存档**：删除旧逻辑时直接删除，不要保留大段注释掉的死代码“以防万一”。
- **禁止随地落盘**：代码分析、排查结论、修改总结与方案对比一律在对话中输出；未经明确要求，禁止在仓库内新建总结 `.md`、测试脚本或日志文件。
- **临时文件隔离**：确需临时脚本、串口日志或抓拍图时，只允许放在本地忽略目录 `_scratch/`，任务结束及时清理，严禁污染仓库根目录或源码目录。

## 2. 最小 Diff 与改动审批
- **先讲清再动手**：涉及逻辑改动或多文件变更前，先用大白话说明 **准备改哪几个文件、改什么、是否影响其他功能**，经确认后再改。
- **单次只解决一件事**：每次只处理一个明确问题，不要一次同时大改巡线、平移和视觉，也不要顺手重构无关模块。
- **最小 Diff 铁律**：只改动与当前任务直接相关的行；严禁顺手格式化未修改代码、重排无关 include/import、批量改无关注释或擅自重命名已有文件/符号。

## 3. 目录修改边界（红 / 黄 / 绿）
- **绿区（日常调参）**：底盘与击打参数只改 [chassis/include/tune_params.h](chassis/include/tune_params.h)；视觉参数只改 [openmv/config.py](openmv/config.py) 与 [openmv_carpet/main.py](openmv_carpet/main.py)。
- **黄区（受控逻辑）**：`chassis/src/**`、`chassis/include/**`（除参数与引脚外）、`openmv/*.py`。改动需先说明方案，禁止在无关驱动里硬编码应放入参数表的魔数。
- **红区（默认只读）**：[chassis/include/board_pins.h](chassis/include/board_pins.h)（引脚与物理常数，不改线不动）、`chassis/platformio.ini`、`.github/**`、`.githooks/**` 及仓库外层任何文件，非明确点名禁止修改。
- **固件环境隔离**：比赛固件用 PlatformIO 环境 `match`（`chassis/src/apps/match/main.cpp`）；硬件体检/单步测试用 `diag`（`chassis/src/apps/diag/main.cpp`，永远上电安全待机）。**严禁为了测试临时改 `AUTO_START_MODE`，直接烧 `diag` 即可。**

## 4. Git、硬件安全与收尾自检
- **动手前查状态**：开始修改前先看 `git status -s` 与当前分支；若处于 `detached HEAD`，先提示切回分支，不在游离态直接改代码。
- **大改走分支**：重构或试验新策略时先开 `exp/*` 或 `feat/*` 分支，绝不破坏 `main` 与已验证的稳定 Tag。
- **破坏性操作需确认**：未经明确同意，禁止执行 `git commit`、`git push`、`git reset --hard`、`git clean -fd` 或修改/删除已有版本标签（如 `v1`、`v2`、`v1.1`）。
- **不提交本地产物**：不提交 `.pio/`、`.cache/`、`_scratch/`、`compile_commands.json` 等本地构建或临时产物（本仓库已通过 `.githooks/pre-commit` 做机械拦截；新克隆环境可执行 `git config core.hooksPath .githooks` 启用）。
- **硬件安全红线**：烧录 `env:match`（默认 `AUTO_START_MODE = 2` 自动发车）前，必须确认 **12V 电池开关已关闭**；架空测轮子前，必须确认 **四轮已离地**。
- **收尾必检**：每次改完代码必须核对 `git status -s` 与 `git diff --stat`，给出简洁的 **改动清单**（文件名 + 参数旧值 → 新值，或逻辑要点），并确认无计划外残留文件。
