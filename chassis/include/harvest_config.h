#pragma once

#include "harvest_run.h"

// 单边停车版使用的一台相机。2=D17，3=D15，以实际接线为准。
constexpr uint8_t HARVEST_CAMERA_PORT = 2;
// 新机构由同一舵机选高低角。已按实车台架标定填入绝对角度（0..180），-1 禁用出杆。
constexpr uint8_t HARVEST_WORK_SERVO_CHANNEL = 3;  // 左上舵机实际接 D35，同一路处理高低果
constexpr int16_t HARVEST_WORK_HOME_DEG = 150;     // 实测初始收回角 150°
constexpr int16_t HARVEST_WORK_HIGH_DEG = 25;      // 实测上方果击打角 25° (150°->25° 一杆打落)
constexpr int16_t HARVEST_WORK_LOW_DEG = 55;       // 实测下方果击打角 55° (150°->55° 一杆打落)
constexpr bool HARVEST_WORK_READY = HARVEST_WORK_HOME_DEG >= 0 && HARVEST_WORK_HOME_DEG <= 180 &&
    HARVEST_WORK_HIGH_DEG >= 0 && HARVEST_WORK_HIGH_DEG <= 180 &&
    HARVEST_WORK_LOW_DEG >= 0 && HARVEST_WORK_LOW_DEG <= 180 &&
    HARVEST_WORK_HOME_DEG != HARVEST_WORK_HIGH_DEG &&
    HARVEST_WORK_HOME_DEG != HARVEST_WORK_LOW_DEG && HARVEST_WORK_HIGH_DEG != HARVEST_WORK_LOW_DEG;
// 单边单沟工位表。按行车方向填写 {开始, 最迟减速, 结束}，从发车点量，单位 mm。
// 默认放开全沟首测窗口 {50, 60, 2600}，起步 6cm 即进入慢速扫描，适合“慢行 -> 对中刹停 -> 45°/60°击打收回”最小单元验证
constexpr HarvestStation HARVEST_LANE_STATIONS[] = {{50, 60, 2600}};
constexpr size_t HARVEST_LANE_STATION_COUNT = sizeof(HARVEST_LANE_STATIONS) / sizeof(HARVEST_LANE_STATIONS[0]);
constexpr bool harvestLaneStationsValid(size_t index = 0) {
  return index == HARVEST_LANE_STATION_COUNT ||
      (HARVEST_LANE_STATIONS[index].valid() &&
       (index == 0 || HARVEST_LANE_STATIONS[index - 1].endMm <= HARVEST_LANE_STATIONS[index].startMm) &&
       harvestLaneStationsValid(index + 1));
}
static_assert(harvestLaneStationsValid() || (HARVEST_LANE_STATION_COUNT == 1 &&
              HARVEST_LANE_STATIONS[0].startMm == -1 && HARVEST_LANE_STATIONS[0].slowByMm == -1 &&
              HARVEST_LANE_STATIONS[0].endMm == -1), "Invalid or overlapping harvest stations");
// 比赛全程视觉击打总开关（接入 MS_TRACK_LANE 的第 2~7 垄；第 1 垄/7号沟无果树保持高速直冲）
// 高准确率策略：慢速稳巡防拖影 -> 见绿果首帧即电磁刹停 -> 3帧静止均值确认 + ±12px 死区精微调到视觉中心 -> 击打 -> 静止复核确认打落(未落自动补打1次)
constexpr bool HARVEST_FULL_MATCH_ENABLED = true;     // true=全程 L2~L7 自动见绿果刹停对中击打；false=纯巡线
constexpr uint8_t HARVEST_MATCH_FIRST_LANE = 2;       // 从第 2 垄起开启视觉击打（左侧始终朝上 +Y 面对田垄）
constexpr int16_t HARVEST_MATCH_CRUISE_PWM = 65;      // L2~L7 视觉在线时的慢稳巡航 (~230 mm/s，无拖影、刹停距 <12mm)
constexpr int16_t HARVEST_MATCH_NEAR_PWM = 45;        // 看到果树(nearFruit=1)进一步降速 (~160 mm/s，刹停距 <5mm，见绿即停)
constexpr int16_t HARVEST_ALIGN_TOL_PX = 12;          // Mega 端精对中容差 (±12px ≈ ±8.5mm，紧贴视觉中心线 HARVEST_CENTER_X_PX)
constexpr uint8_t HARVEST_ALIGN_CONFIRM_FRAMES = 3;   // 静止复核需连续 3 帧一致才微调或击打，剔除反光抖动
constexpr uint8_t HARVEST_ALIGN_MAX_STEPS = 8;        // 单棵树最多允许 8 次微步对中（不求快只求精准居中）
constexpr float HARVEST_ALIGN_MAX_RANGE_MM = 260.0f;  // 单棵树对中最大允许前后微调范围 (mm)
constexpr int16_t HARVEST_NUDGE_PWM = 42;             // 微步对中速度 (~148 mm/s，平地/毛毯均不打滑且刹停利落)
constexpr float HARVEST_LOST_BACKTRACK_MM = 45.0f;    // 首停后若因刹停略过画面边缘看不见果，自动逆行进方向回拉 45mm 找回
constexpr uint8_t HARVEST_MAX_STRIKES_PER_TREE = 2;   // 击打收回后静止视觉复核：若绿果仍在(或同树有第二颗)自动再对中补打 1 次
constexpr uint8_t HARVEST_VERIFY_CLEAR_FRAMES = 3;    // 击打后连续 3 帧无绿果即确认已打落，立刻恢复巡线
constexpr uint32_t HARVEST_VERIFY_TIMEOUT_MS = 900;   // 击打后复核最大等待时长 (ms)
constexpr float HARVEST_TREE_COOLDOWN_MM = 260.0f;    // 击打完一棵树后走满 260mm 才允许再次触发，防重复打同一棵树
constexpr float HARVEST_FAIL_COOLDOWN_MM = 180.0f;    // 单次复核超时/跳过后的冷却距离，确保不卡死整场
constexpr float HARVEST_LANE_ENTRY_GUARD_MM = 150.0f; // 刚进新沟前 150mm 屏蔽触发，确保车身完全进沟

// 比赛单工位接入。0 禁用；填写任务内沟序号（第一条实际为 7 号沟）及从入沟起量的三点。
constexpr uint8_t HARVEST_MISSION_LANE = 0;
constexpr HarvestStation HARVEST_STATION{-1, -1, -1};
constexpr int16_t HARVEST_SCAN_PWM = 26;  // 慢速扫描档 (~92 mm/s)，留足 OpenMV 确认与电磁刹停余量
// 以下均为首轮试验初值。以装车录像、轮速及黄果净空调整。
constexpr uint32_t HARVEST_FRAME_FRESH_MS = 350;
constexpr uint32_t HARVEST_SCAN_MAX_MS = 30000;
constexpr uint32_t HARVEST_STRIKE_CYCLE_MS = 1000;
constexpr uint8_t HARVEST_NEAR_FRAMES = 3;
constexpr float HARVEST_STOPPED_WHEEL_MMS = 8.0f;
constexpr uint32_t HARVEST_SETTLE_MIN_MS = 250;
constexpr uint32_t HARVEST_SETTLE_MAX_MS = 1300;
constexpr uint8_t HARVEST_STOPPED_ALIGNED_FRAMES = 2;
constexpr uint32_t HARVEST_TREE_HOLD_MS = 500;
constexpr float HARVEST_MIN_MOVING_MMS = 10.0f;
constexpr float HARVEST_MAX_STRIKE_MMS = 120.0f;

// 双边/单边单沟测试初值。巡航档低于比赛档，留出相机确认和减速距离。
constexpr int16_t HARVEST_TEST_CRUISE_PWM = 45;  // 慢速单沟测试巡航档 (~159 mm/s)
constexpr uint8_t HARVEST_CLEAR_FRAMES = 5;
constexpr float HARVEST_CLEAR_TRAVEL_MM = 45.0f;
constexpr uint32_t HARVEST_START_GAP_MS = 100;
constexpr uint16_t HARVEST_END_BRAKE_MS = 220;
constexpr uint16_t HARVEST_END_RESERVE_MM = 20;
constexpr uint32_t HARVEST_TEST_MAX_MS = 60000;
// 只作故障上界，走到端头时仍用前超声停车。场地沟长约 3000 mm。
constexpr float HARVEST_TEST_MAX_MM = 3300.0f;
constexpr bool HARVEST_LEFT_IS_PORT2 = true;
