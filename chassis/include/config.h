// ============================================================================
// 【全局配置汇总入口】统一引入硬件锁定表 + 现场调参表 + 编译版本水印
//   - 现场调参请改：include/tune_params.h
//   - 硬件改线请改：include/board_pins.h
//   - 切换比赛版/体检版请直接在 PlatformIO 选 [env:match] 或 [env:diag]
// ============================================================================
#pragma once

#include "board_pins.h"
#include "tune_params.h"

#ifndef CHASSIS_SLIM_ACTIVE
#define CHASSIS_SLIM_ACTIVE 1
#endif

#ifndef FW_GIT_REV
#define FW_GIT_REV "nogit"
#endif

#ifndef FW_BUILD_TIME
#define FW_BUILD_TIME "unknown"
#endif

#ifndef FW_ENV_NAME
#define FW_ENV_NAME "custom"
#endif

constexpr bool HARVEST_WORK_READY =
    HARVEST_WORK_HOME_DEG >= 0 && HARVEST_WORK_HOME_DEG <= 180 &&
    HARVEST_WORK_HIGH_DEG >= 0 && HARVEST_WORK_HIGH_DEG <= 180 &&
    HARVEST_WORK_LOW_DEG >= 0 && HARVEST_WORK_LOW_DEG <= 180 &&
    HARVEST_WORK_HOME_DEG != HARVEST_WORK_HIGH_DEG &&
    HARVEST_WORK_HOME_DEG != HARVEST_WORK_LOW_DEG &&
    HARVEST_WORK_HIGH_DEG != HARVEST_WORK_LOW_DEG;
