// ============================================================================
// 【现场调参总表】平时比赛调参只需改这一个文件！（约 90 行，改完重烧即生效）
//   - 硬件引脚、电机极性、编码器规格等固定配置已锁在 board_pins.h，无需翻找；
//   - 比赛版 (env:match) 不加载 EEPROM，保证“这里写的数字 = 板子实际跑的数字”。
// ============================================================================
#pragma once

#include <Arduino.h>

// ----------------------------------------------------------------------------
// 1. 比赛发车与核心功能开关（仅 env:match 生效；env:diag 永远上电安全待机）
// ----------------------------------------------------------------------------
constexpr uint8_t AUTO_START_MODE = 2;          // 2=上电3秒收回D35后自动跑7垄全程；7=单次平移测试；0=上电待机
constexpr uint16_t AUTO_START_DELAY_MS = 3000;  // 上电发车倒计时 (ms)
constexpr uint8_t AUTO_START_LANES = 7;         // 全程遍历垄沟数（专本组 7 条沟）
constexpr bool KEEP_HEADING_NO_UTURN = true;    // true=进沟不掉头(前进/倒车交替，左侧始终朝+Y面对田垄)
constexpr bool CROSS_BY_STRAFE = true;          // true=端头锁-90°直接向右麦轮平移跨垄

constexpr bool HARVEST_FULL_MATCH_ENABLED = true;  // true=L2~L7 自动视觉停打；false=纯巡线跑图
constexpr uint8_t HARVEST_MATCH_FIRST_LANE = 2;    // 从第 2 垄起启用视觉击打（第 1 垄无果树高速直冲）

// ----------------------------------------------------------------------------
// 2. 直行 / 倒车速度与端头停距
// ----------------------------------------------------------------------------
constexpr int16_t DEFAULT_FAST_L_PWM = 210;       // L0 出库 + L1(7号沟) 无果树高速巡航 (~741 mm/s)
constexpr uint16_t DEFAULT_FAST_L_SLOW_MM = 700;  // 高速段提前减速距离 (mm)
constexpr int16_t DEFAULT_BASE_PWM = 170;         // 常规正向巡航指令 (~600 mm/s)
constexpr int16_t DEFAULT_REVERSE_PWM = 130;      // 倒车过沟与回库速度 (~459 mm/s)
constexpr int16_t DEFAULT_SLOW_PWM = 75;          // 接近端头或开阔区降速指令 (~265 mm/s)

constexpr uint16_t DEFAULT_FRONT_SLOW_MM = 580;   // 前向端头开始线性减速距离 (mm)
constexpr uint16_t DEFAULT_FRONT_STOP_MM = 155;   // 前向端头停机触发距 (mm)
constexpr uint16_t DEFAULT_REAR_STOP_MM = 135;    // 倒车端头/回库停机触发距 (mm)

// ----------------------------------------------------------------------------
// 3. 垄沟居中与贴墙目标（已按 5 垄静止实测 L+R≈199mm 标定为 100mm）
// ----------------------------------------------------------------------------
constexpr uint16_t DEFAULT_SINGLE_WALL_MM = 100;      // 400mm 通道通用单壁贴墙目标 (mm)
constexpr uint16_t DEFAULT_LANE1_LEFT_WALL_MM = 100;  // 第 1 垄(7号沟)单壁贴上方围栏目标 (mm)
constexpr uint16_t DEFAULT_EXIT_OUTER_WALL_MM = 100;  // L0 出库贴左外围栏目标 (mm)
constexpr uint16_t DEFAULT_CROSS_OUTER_WALL_MM = 100; // 跨垄贴外围栏目标 (mm)
constexpr uint16_t DEFAULT_HOME_OUTER_WALL_MM = 100;  // 入库过门贴左外围栏目标 (mm)

constexpr int16_t DEFAULT_ERR_DEADBAND_MM = 5;        // 横向居中死区 (±mm)
constexpr float CASCADE_MAX_YAW_DEG = 5.0f;           // 串级纠偏最大切入角 (±deg)
constexpr float CASCADE_KP_DEG_PER_MM = 0.16f;        // 横向偏心(mm) -> 切入角比例
constexpr float CASCADE_KD_DEG_PER_MMS = 0.03f;       // 横向误差微分阻尼，抑制画龙
constexpr float DEFAULT_KP_YAW_HOLD = 2.60f;          // IMU 锁直航向比例

// ----------------------------------------------------------------------------
// 4. 端头平移跨垄（平地档 / 毛毯档）、P1 避墙与回库入区
// ----------------------------------------------------------------------------
constexpr int16_t DEFAULT_STRAFE_CROSS_PWM = 118;          // 平地档：右移巡航速度 (PWM)
constexpr uint16_t DEFAULT_STRAFE_CENTER_MM = 35;          // 平地档：过垄边后额外右移对中里程 (mm)
constexpr uint16_t DEFAULT_STRAFE_MAX_MM = 650;            // 平地档：横向编码器上限 (mm)

constexpr int16_t DEFAULT_STRAFE_CARPET_PWM = 135;         // 毛毯档：右移巡航速度 (PWM)
constexpr int16_t DEFAULT_STRAFE_CARPET_MIN_PWM = 110;     // 毛毯档：末段保底速度 (PWM)
constexpr int16_t DEFAULT_STRAFE_STALL_BOOST_PWM = 40;     // 毛毯档：掉速(<160mm/s)时自动增扭 (PWM)
constexpr uint16_t DEFAULT_STRAFE_CARPET_CENTER_MM = 25;   // 毛毯档：过垄边后额外右移对中里程 (mm)
constexpr uint16_t DEFAULT_STRAFE_CARPET_MAX_MM = 725;     // 毛毯档：横向编码器上限 (mm)
constexpr uint8_t CARPET_MAX_TRIGGERS = 2;                 // 全场毛毯块数上限（满 2 次后其余锁平地档）

constexpr uint16_t DEFAULT_STRAFE_WALL_MM = 81;            // 平移时贴端头外墙目标 (mm)
constexpr uint16_t DEFAULT_STRAFE_END_STOP_MM = 125;       // 进平移端头停机触发距 (mm，刹稳落 ~81mm)

constexpr uint16_t DEFAULT_P1_SPIN_LEFT_MM = 135;          // L0 末端 P1 自旋前右移后的左墙安全目标 (mm)
constexpr uint16_t DEFAULT_P1_SHIFT_MAX_MM = 45;           // P1 右移最大距离保护 (mm)
constexpr uint16_t DEFAULT_HOME_DIST_MM = 650;             // 对准入口后直行入库距离 (mm)

// ----------------------------------------------------------------------------
// 5. L2~L7 视觉击打与 D35 单工作舵机角度
// ----------------------------------------------------------------------------
constexpr int16_t HARVEST_WORK_HOME_DEG = 150;       // D35 竖直收回角 (°)
constexpr int16_t HARVEST_WORK_HIGH_DEG = 25;        // D35 上方青果击打角 (°)
constexpr int16_t HARVEST_WORK_LOW_DEG = 55;         // D35 下方青果击打角 (°)
constexpr uint16_t SERVO_STRIKE_HOLD_MS = 450;       // 出杆到位后保持再收回时长 (ms)
constexpr uint32_t HARVEST_STRIKE_CYCLE_MS = 1000;   // 单次击打+收回总等待周期 (ms)

constexpr int16_t HARVEST_MATCH_CRUISE_PWM = 65;     // L2~L7 视觉巡果速度 (~230 mm/s)
constexpr int16_t HARVEST_MATCH_NEAR_PWM = 45;       // 见树/果(nearFruit=1)降速 (~160 mm/s)
constexpr int16_t HARVEST_NUDGE_PWM = 42;            // 闭环前后微调对中速度 (~148 mm/s)
constexpr int16_t HARVEST_ALIGN_TOL_PX = 12;         // 视觉精对中容差 (±12 px ≈ ±8.5 mm)
constexpr uint8_t HARVEST_ALIGN_CONFIRM_FRAMES = 3;  // 静止确认帧数（防反光抖动）
constexpr uint8_t HARVEST_ALIGN_MAX_STEPS = 8;       // 单棵树最大微调次数
constexpr float HARVEST_ALIGN_MAX_RANGE_MM = 260.0f; // 单棵树最大前后微调范围 (mm)
constexpr float HARVEST_LOST_BACKTRACK_MM = 45.0f;   // 刹停略冲过边缘时自动回拉距离 (mm)
constexpr uint8_t HARVEST_MAX_STRIKES_PER_TREE = 2;  // 击打后复核未落(或同树第二果)最多补打至 2 次
constexpr uint8_t HARVEST_VERIFY_CLEAR_FRAMES = 3;   // 复核连续无青果确认帧数
constexpr uint32_t HARVEST_VERIFY_TIMEOUT_MS = 900;  // 复核最长等待时长 (ms)
constexpr float HARVEST_TREE_COOLDOWN_MM = 260.0f;   // 打完一棵树后的冷却里程 (mm)
constexpr float HARVEST_FAIL_COOLDOWN_MM = 180.0f;   // 跳过/超时后的冷却里程 (mm)
constexpr float HARVEST_LANE_ENTRY_GUARD_MM = 150.0f;// 刚进新沟前屏蔽触发里程 (mm)
