// ============================================================================
// 【文件作用】全局参数与硬件引脚总控表（平时调参主要改这一个文件！）
//   - 包括：速度、贴墙距离、端头停距、转弯弧线/自旋参数、跨垄里程、回库距离、
//     四路电机/编码器/超声/陀螺仪/OpenMV 引脚、四路击打舵机角度、上电模式。
// ============================================================================
#pragma once

#include <Arduino.h>

// ============================================================================
// 芒果疏果四轮差速底盘 —— 全局硬件引脚与控制参数总表
// 适配主板：Arduino Mega 2560 + Pro Max 扩展板 (25.11.19 - V3.3)
// 实车尺寸：长 290 mm × 宽 290 mm（对角线 410
// mm），四路超声波均相对车身最外围内缩 20 mm 场地规格：7 条 400 mm 宽垄沟、6 条
// 300 mm 宽 × 120 mm 高田垄（短垄 R4 端头 600 mm）
//
// 【现场调参速查】
// - 车在沟内画龙/左右摆动：调小 DEFAULT_KP_CENTER 或调大 DEFAULT_KD_CENTER
// - 车贴墙回正太慢：        调大 DEFAULT_KP_CENTER
// - 90° 拐角外角擦到围栏：  调大 DEFAULT_FRONT_STOP_MM (如 145) 或微调
// DEFAULT_TURN_ARC_RATIO (0.35~0.45)
// - 90° 转弯过冲/欠转：     过冲调小 DEFAULT_TURN_KP；毛毯上转不动调大
// DEFAULT_TURN_MAX_PWM / MIN_PWM
// - 换垄后进新沟偏早/偏晚： 偏早(靠上一条垄)调大
// DEFAULT_CROSS_CENTER_MM；偏晚调小
// - 回启动区停得太浅/太深： 调大/调小 DEFAULT_HOME_DIST_MM (编码器闭环毫米数)
//   以上参数均可在串口用 SET 在线修改，调好后发 SAVE 存入 EEPROM 掉电不丢！
// ============================================================================

// ============================================================================
// 1. 四路直流电机驱动 (两块 L298N，180° 新车头方向实车实测确认)
//    注意：两块 L298N 上 4 个 ENA/ENB 黑色跳帽必须全部拔掉！
// ============================================================================

// 新左前轮 (FL)：接扩展板左上 "直流 E5 24 25 GND" <-> 配对编码器 A12/A13
constexpr uint8_t PIN_MOTOR_FL_EN = 5;
constexpr uint8_t PIN_MOTOR_FL_IN1 = 24;
constexpr uint8_t PIN_MOTOR_FL_IN2 = 25;

// 新左后轮 (RL)：接扩展板左中 "直流 E6 22 23 GND" <-> 配对编码器 A8/A9
constexpr uint8_t PIN_MOTOR_RL_EN = 6;
constexpr uint8_t PIN_MOTOR_RL_IN1 = 22;
constexpr uint8_t PIN_MOTOR_RL_IN2 = 23;

// 新右前轮 (FR)：接扩展板右上 "直流 E7 26 27 GND" <-> 配对编码器 A14/A15
constexpr uint8_t PIN_MOTOR_FR_EN = 7;
constexpr uint8_t PIN_MOTOR_FR_IN1 = 26;
constexpr uint8_t PIN_MOTOR_FR_IN2 = 27;

// 新右后轮 (RR)：接扩展板右中 "直流 E8 28 29 GND" <-> 配对编码器 A10/A11
constexpr uint8_t PIN_MOTOR_RR_EN = 8;
constexpr uint8_t PIN_MOTOR_RR_IN1 = 28;
constexpr uint8_t PIN_MOTOR_RR_IN2 = 29;

// 电机转向修正：正指令必须使对应车轮朝【新车头前进方向】转动（已逐轮实测确认）
constexpr bool MOTOR_FL_REVERSED = false;
constexpr bool MOTOR_RL_REVERSED = false;
constexpr bool MOTOR_FR_REVERSED = true;
constexpr bool MOTOR_RR_REVERSED = true;

// 单轮 PWM 前馈比例系数（已按新 333RPM 电机实测空转脉冲
// FL=9723/RL=7978/FR=7981/RR=8531 标定对齐）
constexpr float MOTOR_FL_SCALE = 0.84f;
constexpr float MOTOR_RL_SCALE = 0.92f;
constexpr float MOTOR_FR_SCALE = 0.91f;
constexpr float MOTOR_RR_SCALE = 1.00f;

// 电机输出保护参数
constexpr int16_t MOTOR_PWM_MAX =
    255; // PWM 输出满幅上限（发挥 110RPM 电机全部余量）
constexpr int16_t MOTOR_PWM_MIN_EFFECTIVE =
    35; // 非零最小有效占空比，防止死区嗡鸣不转
constexpr uint16_t MOTOR_DIR_DEADTIME_US =
    100; // 换向前先拉低 EN 的保护死区 (us)，保护 L298N

// ============================================================================
// 2. 四路超声波传感器 (HC-SR04，接扩展板上方 "超声" 4P 座：+5V | Trig | Echo |
// GND)
// ============================================================================
constexpr uint8_t PIN_US_FRONT_TRIG = A4; // 前 (F): A4 / A5
constexpr uint8_t PIN_US_FRONT_ECHO = A5;

constexpr uint8_t PIN_US_REAR_TRIG = A2; // 后 (B): A2 / A3
constexpr uint8_t PIN_US_REAR_ECHO = A3;

constexpr uint8_t PIN_US_LEFT_TRIG = A0; // 左 (L): A0 / A1
constexpr uint8_t PIN_US_LEFT_ECHO = A1;

constexpr uint8_t PIN_US_RIGHT_TRIG = A6; // 右 (R): A6 / A7
constexpr uint8_t PIN_US_RIGHT_ECHO = A7;

// 超声波防串扰分时采样与滤波参数
// 注意：Mega 2560 的 A0-A7(Port F) 无硬件中断，故采用分时单路触发 + 10ms 限超时
// 10ms 超时上限同时保护 Serial1(64B 硬件缓冲) 在 25Hz IMU 数据流下绝不溢出
constexpr uint16_t US_SLOT_INTERVAL_MS =
    28; // 相邻两路触发间隔 (ms)，四路一圈约 112 ms
constexpr uint32_t US_TIMEOUT_US = 10000;  // 单次测距超时上限 (~1715 mm)
constexpr uint16_t US_MIN_VALID_MM = 25;   // 小于 25 mm 视为 HC-SR04 盲区/异常
constexpr uint16_t US_MAX_VALID_MM = 1700; // 大于 1700 mm 视为开阔无遮挡
constexpr uint8_t US_STALE_LIMIT = 3; // 连续无效 3 次后清空滤波并标记为开阔

// ============================================================================
// 3. 上电自启模式与物理按钮配置
//    AUTO_START_MODE:
//      0 = 上电待机（仅串口或 D2 按钮触发，插 USB 调参时用）
//      1 = 上电倒计时后自动跑【直行 -> 90°转弯 -> 直行】测试（拔掉 USB
//      放地上即走） 2 = 上电倒计时后自动跑【完整 7 垄比赛闭环】（自动先收拢 4
//      根击打杆） 3 = 上电脱机循环测试舵机（底盘轮子全程停机，拔掉 USB
//      放心拿万用表调 6V 供电） 4 =
//      上电倒计时后自动跑【单垄居中循迹，到端头停稳】（放进任意垄沟首测居中与停距）
//      7 = 上电倒计时后自动跑【单次向右平移跨垄并刹停】（专用于现场实测平地/毛毯单次平移距离）
// ============================================================================
// 精简比赛固件开关：1 = 只保留最终 7 垄巡线（双超声居中+平地/毛毯平移）与 L2~L7 视觉击打及基础串口，大幅缩小体积加快烧录；0 = 完整调试固件
#define MATCH_SLIM_BUILD 1
#if MATCH_SLIM_BUILD && !defined(HARVEST_STOP_LANE_AUTOSTART) && !defined(HARVEST_SINGLE_LANE_AUTOSTART)
#define CHASSIS_SLIM_ACTIVE 1
#else
#define CHASSIS_SLIM_ACTIVE 0
#endif

constexpr uint8_t AUTO_START_MODE =
    2; // 模式 2：上电 3 秒先收回 D35(150°)，再自动跑完整 7 垄不掉头巡线+视觉击打并回库（烧录前务必关 12V！）
constexpr uint16_t AUTO_START_DELAY_MS = 3000; // 上电发车倒计时 (ms)
constexpr uint8_t AUTO_START_LANES =
    7; // 模式 2（全程比赛）遍历垄沟数（专本组为 7 条沟）
constexpr bool KEEP_HEADING_NO_UTURN =
    true; // true=进沟后永不180°掉头(前进/倒车交替,车身左侧始终朝同一方向); false=传统U弯掉头
constexpr bool CROSS_BY_STRAFE =
    true; // true=端头无毛毯区不转弯,锁死-90°直接向右麦轮平移跨垄(彻底消除410mm对角线撞墙); false=右转90°->直行->左转90°
constexpr uint8_t AUTO_SERVO_TEST_PIN =
    35; // 模式 3 自动循环测试的舵机引脚（当前左上工作舵机接 D35）

// 模式 1（上电自动 L 形测试）参数：后续可直接在这里改距离和左右转方向
constexpr int16_t AUTO_LTEST_LEG1_MM = 800;  // 第 1 段直行距离 (mm)
constexpr bool AUTO_LTEST_TURN_LEFT = false; // false=右转 90°，true=左转 90°
constexpr int16_t AUTO_LTEST_LEG2_MM = 800;  // 第 2 段直行距离 (mm)
constexpr int8_t AUTO_LTEST_ARC_SIGN =
    0; // 0=原地 90°转（空地直观测直线+转角），+1=前向弧线 90°转

// 物理启动/急停按钮（接扩展板 "5V 2" 接口的 D2 与
// GND，内部上拉；不接按键无任何影响） 空闲时按一下 -> LED 急闪倒计时 1.5s
// 后跑完全程；运行中再按一下 -> 立即急停！
constexpr bool ENABLE_START_BUTTON = true;
constexpr uint8_t PIN_START_BTN = 2;
constexpr uint16_t BTN_DEBOUNCE_MS = 40;
constexpr uint16_t BTN_START_DELAY_MS = 1500;

// ============================================================================
// 4. 垄沟居中循迹参数（实战 7 号沟双超声居中实测 L=77 / R=79 mm -> 单侧目标
// 76mm，对齐 290mm 车宽）
//    适配新动力总成：JGB37-520 12V 333RPM (1:30) + 75mm 麦轮，VelPID 满幅 900
//    mm/s (3.53 mm/s per PWM)
// ============================================================================
constexpr int16_t DEFAULT_FAST_L_PWM =
    210; // 第一个 L 型（出库直冲顶围栏 + 第 1 垄 7 号沟，无果树）专属提速指令 (VelPID 约 741 mm/s)
constexpr uint16_t DEFAULT_FAST_L_SLOW_MM =
    700; // 第一个 L 型高速段提前至 700mm 线性平顺减速，防端头过冲
constexpr int16_t DEFAULT_BASE_PWM =
    170; // 后续 2~7 垄正向巡航指令 (VelPID 下约 600 mm/s ≈ 0.60 m/s，保留充足纠偏余量)
constexpr int16_t DEFAULT_REVERSE_PWM =
    130; // 倒车过沟与回库专用速度 (约 459 mm/s，IMU 强锁直稳过毛毯)
constexpr int16_t DEFAULT_SLOW_PWM =
    75; // 接近端头或开阔区降速指令 (约 265 mm/s，平顺刹停)
constexpr uint16_t DRIVE_SOFT_START_MS = 180; // 兼容保留：起步斜坡参考时长 (ms)
constexpr int16_t DRIVE_SOFT_START_PWM = 75;  // 平滑起步初始速度指令 (PWM，一步越过静摩擦死区防喘振)
constexpr float SPEED_ACCEL_PWM_PER_SEC =
    340.0f; // 统一平滑加速斜率 (PWM/s，75->210 约 0.40s，连贯丝滑无顿挫)
constexpr float SPEED_DECEL_PWM_PER_SEC =
    380.0f; // 统一平滑减速斜率 (PWM/s，兼顾端头安全刹车与柔和手感)
constexpr uint16_t DEFAULT_FRONT_SLOW_MM =
    580; // 提速至 0.60m/s 后提前至 580mm 线性平滑减速，杜绝冲撞围栏
constexpr uint16_t DEFAULT_FRONT_STOP_MM =
    155; // 前超声 <=155mm (适配提速滑行 + 纯原地转弯零碰墙)
constexpr uint16_t DEFAULT_REAR_STOP_MM =
    160; // 最终倒车回库后超声停机阈值 (mm，配合提前至 720mm 线性减速到 50PWM + 电磁刹停，稳停在 ~120mm 绝不撞左外围栏)
constexpr uint16_t DEFAULT_REVERSE_SLOW_MM =
    720; // 最终倒车回库提前线性减速距离 (mm，由 455mm 大幅提前至 720mm)
constexpr int16_t DEFAULT_RETURN_CREEP_PWM =
    50; // 最终倒车回库末段蠕行速度 (PWM，约 175 mm/s，大幅降低惯性滑行)
constexpr uint16_t DEFAULT_SIDE_WALL_MAX_MM =
    240; // 居中 82mm、贴对侧墙 ~137mm（+5%公差约 160mm）；>240mm
         // 判定该侧开阔无墙
constexpr uint16_t DEFAULT_SINGLE_WALL_MM =
    100; // 400mm 通道通用单侧贴墙居中目标 (mm，按实测 3~7 垄均值 L+R≈199mm 标定为 100mm，与双墙居中无缝衔接)
constexpr uint16_t DEFAULT_LANE1_LEFT_WALL_MM =
    100; // 第 1 垄(7号沟)左侧单壁贴上方围栏居中目标 (mm，按 7 号沟实测 L=104/R=97 标定为 100mm)
constexpr int16_t DEFAULT_ERR_DEADBAND_MM = 5; // 横向居中死区 (±5mm)
constexpr float DEFAULT_KP_CENTER = 0.30f; // 侧向超声控距比例 (IMU 离线备用)
constexpr float DEFAULT_KD_CENTER = 0.08f; // 侧向超声控距微分阻尼，防画龙
constexpr int16_t DEFAULT_MAX_STEER_PWM =
    58; // 差速纠偏最大输出限幅 (适配 115 巡航柔和纠偏)
// 麦轮横移方向开关（顶视 X / 底视 O 麦轮默认 false：strafe > 0 向右平移；若实测
// ST 90 向左移则改为 true）
constexpr bool MECANUM_STRAFE_INVERT = false;
constexpr float MECANUM_STRAFE_SCALE = 0.92f; // 麦轮横向平移编码器里程标定系数(光滑地面实测)

// 融合方案（方案1 串级限幅 + 方案2 麦轮横移）：
//   1) 发车前原地麦轮微横移对中（MS_ALIGN_START）：锁死 0° 航向，先平移对齐左侧
//   76mm 再出库 2) 行进中串级偏航角限幅：超声误差仅生成 ±5°
//   内的温和目标切入角，杜绝猛打方向甩头撞墙 3)
//   行进中叠合轻度麦轮横移辅助（限幅 ±20 PWM，四轮全保持正转不丢毛毯抓地力） 4)
//   出库前 500mm 若尚未回中则保持慢速 55 PWM 平稳对中，回中后再提速冲刺
constexpr int16_t ALIGN_STRAFE_MAX_PWM = 95; // 发车前原地横移最大指令
constexpr int16_t ALIGN_STRAFE_MIN_PWM =
    65; // 发车前原地横移最小起移指令（克服花纹垫静摩擦）
constexpr int16_t ALIGN_TOL_MM = 6;     // 原地横移对中到位容差 (±6mm)
constexpr uint16_t ALIGN_HOLD_MS = 120; // 进容差后稳停确认时长 (ms)
constexpr uint16_t ALIGN_MAX_MS =
    1200; // 发车前原地对中最大限时保护 (ms，超时自动转入柔和出库)
constexpr float CASCADE_MAX_YAW_DEG =
    5.0f; // 串级外环允许的最大纠偏切入角 (±5°，物理防猛打方向撞墙)
constexpr float CASCADE_KP_DEG_PER_MM =
    0.16f; // 横向偏心误差(mm) -> 切入角比例 (双墙 (L-R)/2 与单墙同量纲，15mm -> 2.4°, >=31mm 封顶 5°)
constexpr float CASCADE_KD_DEG_PER_MMS =
    0.03f; // 横向误差微分 -> 切入角阻尼，抑制回中过冲画龙
constexpr float DRIVE_STRAFE_KP =
    0.00f; // 最终版关闭行进间麦轮横移（0.0 = 纯差速 + 串级 ±5°
           // 柔和限幅，不挑地面毛毯）
constexpr int16_t DRIVE_STRAFE_MAX_PWM =
    20; // 行进间微横移限幅 (±20 PWM，保证巡航时四轮均正转)
constexpr uint16_t EXIT_CALM_DIST_MM = 500; // 出库前 500mm 大偏差温和降速保护区 (mm)
constexpr int16_t EXIT_CALM_PWM =
    120; // 出库大偏差时温和限速指令 (~424 mm/s，配合平滑斜坡无突兀跳变)

constexpr uint8_t END_STOP_CONFIRM_COUNT =
    2; // 端头停车需连续 2 帧超声确认，防单帧杂波误停
constexpr uint16_t LANE_END_GUARD_MS =
    400; // 刚进入新沟前 400ms 屏蔽端头停车，防止入口误触发

// ============================================================================
// 5. 串口陀螺仪 / IMU 配置（接左下角 "陀螺仪" -> Serial1: RX1=D19, TX1=D18）
//    支持两种协议一键切换：
//      IMU_PROTO_WIT_HWT101 (当前启用): 维特单轴高精度 HWT101CT-TTL
//        - 供电：9~36V（接 12V 电池 + 与 Mega 共地），TTL 电平接 R19/T18
//        - 协议：11 字节定长帧 0x55 0x52(Z轴角速度) / 0x55
//        0x53(Z轴偏航角)，已实测 9600 bps 连通
//      IMU_PROTO_YAHBOOM (备用): 原雅博六轴串口 IMU (0x7E 0x23, 115200 bps)
// ============================================================================
constexpr uint8_t IMU_PROTO_YAHBOOM = 0;
constexpr uint8_t IMU_PROTO_WIT_HWT101 = 1;
constexpr uint8_t IMU_PROTOCOL = IMU_PROTO_WIT_HWT101;

constexpr uint32_t IMU_BAUD_RATE =
    (IMU_PROTOCOL == IMU_PROTO_WIT_HWT101) ? 9600UL : 115200UL;
constexpr uint8_t IMU_FRAME_HEAD1 = 0x7E; // 雅博协议帧头1（备用）
constexpr uint8_t IMU_FRAME_HEAD2 = 0x23; // 雅博协议帧头2（备用）
constexpr uint8_t IMU_FUNC_VERSION = 0x01;
constexpr uint8_t IMU_FUNC_RAW_ACCEL = 0x04;
constexpr uint8_t IMU_FUNC_QUAT = 0x16;
constexpr uint8_t IMU_FUNC_EULER = 0x26;
constexpr uint8_t IMU_FUNC_BARO = 0x32;
constexpr uint8_t IMU_FUNC_SET_RATE = 0x60;
constexpr uint8_t IMU_FUNC_CALIB_IMU = 0x70;
constexpr uint8_t IMU_FUNC_REQ_VERSION = 0x80;
constexpr uint8_t IMU_FUNC_RETURN_STATE = 0x81;
constexpr bool IMU_EULER_IS_RADIANS = true;
constexpr uint16_t IMU_ONLINE_TIMEOUT_MS =
    500; // 超过 500ms 无有效偏航帧则判定离线
// 方向约定：车头逆时针(向左)转 90° 时 yaw 应增大到 +90°；烧录后实测若显示 -90°
// 则改为 true
constexpr bool IMU_YAW_INVERT = false;
constexpr float DEFAULT_KP_YAW_HOLD =
    2.60f; // 直行串级内环航向锁定比例 (适配 0.60m/s 高速，精准稳锁切入角)

// ============================================================================
// 6. 端头 90° 轻弧线零碰墙过弯、跨垄换沟与全程回库参数
// ============================================================================
constexpr int16_t DEFAULT_TURN_MAX_PWM =
    185; // 90° 转向最大差速指令（提速，配加大阻尼防过冲）
constexpr int16_t DEFAULT_TURN_MIN_PWM =
    95; // 接近目标角时的最小起转指令（利落对正不磨蹭）
constexpr float DEFAULT_TURN_KP = 2.50f; // 陀螺仪闭环转向比例 (PWM / deg)
constexpr float DEFAULT_TURN_KD =
    0.42f; // 陀螺仪 Z 轴角速度阻尼 (PWM / (deg/s))，高速转向提前刹稳防过冲
constexpr float DEFAULT_TURN_ARC_RATIO =
    0.00f; // 纯原地 90° 旋转（已取消弧线前/后偏置）
constexpr float DEFAULT_TURN_TOL_DEG = 2.0f; // 转向到位判定容差 (±deg)
constexpr uint16_t DEFAULT_TURN_HOLD_MS =
    100; // 进入容差后短刹稳停确认时间 (ms)
constexpr uint16_t DEFAULT_TURN_FALLBACK_90_MS =
    550; // IMU 离线时的定时 90° 回退时长 (ms)
constexpr uint16_t DEFAULT_TURN_TIMEOUT_MS = 3500; // 单次转向最大超时保护 (ms)

constexpr int16_t DEFAULT_CROSS_PWM =
    120; // 沿端头通道跨垄与入库速度指令 (VelPID 下约 424 mm/s)
constexpr uint16_t DEFAULT_EXIT_OUTER_WALL_MM =
    100; // 出库沿左通道直冲顶围栏时，左侧贴左外围栏居中目标 (mm，对齐实测 400mm 通道居中 100mm)
constexpr uint16_t DEFAULT_CROSS_OUTER_WALL_MM =
    100; // 端头跨垄换沟时，外侧贴外围栏目标 (mm)
constexpr uint16_t DEFAULT_HOME_OUTER_WALL_MM =
    100; // 最后入库过门时，右侧贴左外围栏居中目标 (mm，对齐实测 400mm 通道居中 100mm)
constexpr uint16_t DEFAULT_CROSS_RIDGE_MAX_MM =
    420; // 内侧超声识别垄端面阈值 (普通垄 ~82mm, 短垄 R4 ~282mm)
constexpr uint16_t DEFAULT_CROSS_OPEN_MIN_MM =
    550; // 内侧超声判定离开垄端面、到达新沟口阈值 (>550mm 或 ---)
constexpr uint8_t DEFAULT_CROSS_DEBOUNCE_CNT =
    2; // 边沿跳变连续确认次数，防单帧误触发
constexpr uint16_t DEFAULT_CROSS_MIN_MS =
    220; // 刚启动跨垄后前 220ms 不判边沿，避开转弯残留区
constexpr uint16_t DEFAULT_CROSS_CENTER_MM =
    35; // 适配纯原地转 + 去重复防抖(3帧约142mm)：离开垄边再走 35mm 精准落新沟正中
constexpr uint16_t DEFAULT_CROSS_MAX_DIST_MM =
    625; // 跨垄编码器总里程硬兜底 (防冲过头撞下一条垄)
// 端头向右平移跨垄：平地档 / 毛毯档双参数（右侧 OpenMV Serial3 $CP1 实时切换，离线时编码器掉速自动兜底）
constexpr int16_t DEFAULT_STRAFE_CROSS_PWM =
    118; // 平地档：向右平移巡航速度 (PWM，较 105 提速，末段 180mm 线性减速至 slowPwm=75)
constexpr uint16_t DEFAULT_STRAFE_CENTER_MM =
    35; // 平地档：离开垄端面后额外右移对中里程 (mm，恢复实测锁定值 35)
constexpr uint16_t DEFAULT_STRAFE_MAX_MM =
    580; // 平地档：横向编码器上限 (mm，恢复实测锁定值 650)
constexpr int16_t DEFAULT_STRAFE_CARPET_PWM =
    135; // 毛毯档：向右平移巡航速度 (PWM，全局速度环调柔后小幅补齐过毯动力)
constexpr int16_t DEFAULT_STRAFE_CARPET_MIN_PWM =
    110; // 毛毯档：末段 140mm 保底速度 (PWM，避免压毯边降速卡顿)
constexpr int16_t DEFAULT_STRAFE_STALL_BOOST_PWM =
    40; // 毛毯档：实测横向速度掉到 <160mm/s 时自动叠加的过毯增扭指令 (PWM)
constexpr uint16_t DEFAULT_STRAFE_CARPET_CENTER_MM =
    25; // 毛毯档：离开垄端面后额外右移对中里程 (mm，按实测偏长 3cm 由 55 下调至 25)
constexpr uint16_t DEFAULT_STRAFE_CARPET_MAX_MM =
    725; // 毛毯档：横向编码器兜底上限 (mm，按实测偏长 3cm 由 755 下调至 725)
constexpr uint16_t CARPET_CAM_FRESH_MS =
    600; // 右侧 OpenMV(Serial3) $CP1 帧有效保鲜期 (ms，超时视为离线走编码器掉速兜底)
constexpr uint16_t CARPET_DETECT_WINDOW_MM =
    220; // 仅在跨垄起步前及前 220mm 内采样毛毯判定，避免平移后段提前看到“下下垄”毛毯误触发平地垄
constexpr uint8_t CARPET_MAX_TRIGGERS =
    2; // 全场共 2 块毛毯：触发满 2 次后其余垄全部锁定平地档，绝不干扰其他垄
constexpr uint16_t DEFAULT_STRAFE_WALL_MM =
    81; // 端头平移跨垄时贴外墙目标 (mm，现场静止实测理想平移位置 F=81mm 居中)
constexpr uint16_t DEFAULT_STRAFE_END_STOP_MM =
    125; // 进平移端头时的超声停机触发距 (mm，计入双帧确认+电磁刹车约 44mm 后稳停在 ~81mm)
constexpr uint16_t DEFAULT_STRAFE_BOTTOM_STOP_MM =
    125; // 末次平移(L6->L7)右侧接近下外围栏停机距 (mm，保持 125mm 安全停机；+1cm 由编码器上限与对中里程承担)
constexpr uint16_t DEFAULT_LAST_STRAFE_EXTRA_MM =
    10; // 最后一次跨垄平移(L6->L7)额外加长距离 (+10mm = +1cm，对编码器上限与过垄对中同步生效)
constexpr float DEFAULT_STRAFE_YAW_KP =
    5.0f; // 平移跨垄专用强航向锁比例 (抑制靠外侧轮速偏快导致的歪头内切撞垄)
constexpr float DEFAULT_STRAFE_YAW_KD =
    0.22f; // 平移跨垄专用陀螺仪角速度阻尼 (刚起扭就反推纠偏，稳锁 -90°)
constexpr uint16_t DEFAULT_P1_SPIN_LEFT_MM =
    135; // L0 末端 P1 自旋前向右微移的左墙安全目标 (mm，通道居中 100mm + 右移 35mm -> 车心距左墙 ~235mm 零碰左墙)
constexpr uint16_t DEFAULT_P1_SHIFT_MAX_MM =
    45; // L0 末端 P1 自旋前最大允许右移距离保护 (mm，防超声异常漂入 L1)
constexpr int16_t DEFAULT_P1_SHIFT_PWM =
    95; // L0 末端 P1 自旋前单向微右移速度 (PWM)
constexpr uint16_t DEFAULT_P1_SHIFT_MAX_MS =
    800; // L0 末端 P1 自旋前右移最大超时保护 (ms)
constexpr uint16_t DEFAULT_CROSS_CENTER_MS = 1600; // 过垄对中微进超时保护 (ms)
constexpr uint16_t DEFAULT_CROSS_MAX_MS = 4500;    // 跨垄总超时保护 (ms)
constexpr uint16_t DEFAULT_SETTLE_MS =
    90; // 动作切换间短停等待超声清空刷新的时间 (ms)
constexpr uint16_t DEFAULT_EXIT_MAX_MS =
    25000; // 出启动区沿左通道直冲顶围栏 (4.6m) 最大超时保护 (ms)
constexpr uint16_t DEFAULT_HOME_DIST_MM =
    650; // 对准入口后编码器直行 650mm，将 290mm 车体完整停入 1000mm 启动区
constexpr uint16_t DEFAULT_HOME_DRIVE_MS =
    6500; // 回启动区行驶最大超时保护 (ms)

// ============================================================================
// 7. 四路正交编码器与四轮独立速度 PI 闭环 (PCINT2: A8-A15，AB 四倍频)
//    实车确认通道：FL=A12/A13, RL=A8/A9, FR=A14/A15, RR=A10/A11
//    实车电机铭牌：威恒传动 JGB37-520 12V 333RPM (1:30 减速比)，75mm 麦轮
// ============================================================================
constexpr bool ENCODER_FL_REVERSED = true; // 实测确认：前进时四路计数均为正
constexpr bool ENCODER_RL_REVERSED = true;
constexpr bool ENCODER_FR_REVERSED = false;
constexpr bool ENCODER_RR_REVERSED = false;
constexpr float ENCODER_COUNTS_PER_REV =
    1320.0f; // 11 PPR × 4 倍频 × 1:30 减速比 (333RPM 电机)
constexpr float WHEEL_DIAMETER_MM =
    75.0f; // 新麦轮实测外径 (mm)，跑 D 500 可进一步精确校准
constexpr uint16_t ENCODER_SAMPLE_MS = 50; // 测速与速度闭环周期 (50ms = 20Hz)

// 四轮独立速度 PI 闭环（已按 333RPM + 75mm
// 麦轮等效环路增益重标定，自动抗毛毯和电池压降）
constexpr bool DEFAULT_VEL_PID_ENABLED = true;
constexpr float DEFAULT_WHEEL_MAX_MMS =
    900.0f; // 指令满幅 (255) 对应的目标轮速 (mm/s，333RPM 地面稳妥不饱和)
constexpr float DEFAULT_VEL_KP =
    0.10f; // 速度环比例系数 (恢复柔和手感，避免平地平移力矩过猛)
constexpr float DEFAULT_VEL_KI = 0.25f; // 速度环积分系数 (恢复柔和手感)

// ============================================================================
// 8. 四路疏果/击打执行机构舵机配置（接扩展板顶部 12 路舵机排针：D32 / D33 / D34
// / D35）
//    Mega 2560 上 Arduino Servo 库前 12 路独占 Timer5，不干扰
//    D5(Timer3)/D6-D8(Timer4) 电机 PWM
//    实车通道映射（左右各上下错开两根独立外扩击打杆）：
//      LD (左低) = D32
//      RD (右低) = D33
//      LU (左高) = D34
//      RU (右高) = D35
// ============================================================================
constexpr uint8_t SERVO_COUNT = 4;
constexpr bool SERVO_ONLY_D35 =
    true; // 当前仅接左上工作舵机 (通道3 = D35)，retractAll/zero 仅驱动该路不挂载 D32~D34
constexpr uint8_t PIN_SERVO_LD = 32; // 左低 (LD，当前停用)
constexpr uint8_t PIN_SERVO_RD = 33; // 右低 (RD，当前停用)
constexpr uint8_t PIN_SERVO_LU = 34; // 左高 (LU，当前停用)
constexpr uint8_t PIN_SERVO_RU = 35; // 工作舵机通道3 (实车左上舵机接 D35)
constexpr uint16_t SERVO_MIN_US =
    500; // 0° 对应脉宽 (us)，适配 MG996R 180° 舵机
constexpr uint16_t SERVO_MAX_US = 2500;  // 180° 对应脉宽 (us)
constexpr uint8_t SERVO_CENTER_DEG = 90; // 装舵盘调零中位角度 (90°)
constexpr uint8_t SERVO_TEST_OFFSET =
    25; // 方向与连通性测试小幅摆动角度 (±25°，防顶死限位)
constexpr uint16_t SERVO_TEST_STEP_MS = 900; // 测试动作每步停留时间 (ms)

// 四路击打杆独立【竖直收回角】与【外扩击打角】（低位外扩 140°、高位外扩
// 135°，保留机械安全余量）
//   外扩为角度增大 (+): LD(左低/D32) 30°->170° (+140°)、RU(右高/D35) 30°->165°
//   (+135°) 外扩为角度减小 (-): RD(右低/D33) 150°->10° (-140°)、LU(左高/D34)
//   150°->15° (-135°)
constexpr uint8_t SERVO_LD_IDLE_DEG = 30; // 左低 (D32) 竖直收回角
constexpr uint8_t SERVO_LD_STRIKE_DEG =
    170; // 左低 (D32) 外扩 140° 击打角 (+140°)
constexpr uint8_t SERVO_RD_IDLE_DEG = 150; // 右低 (D33) 竖直收回角
constexpr uint8_t SERVO_RD_STRIKE_DEG =
    10; // 右低 (D33) 外扩 140° 击打角 (-140°)
constexpr uint8_t SERVO_LU_IDLE_DEG = 150; // 左高 (D34) 竖直收回角
constexpr uint8_t SERVO_LU_STRIKE_DEG =
    15;                                   // 左高 (D34) 外扩 135° 击打角 (-135°)
constexpr uint8_t SERVO_RU_IDLE_DEG = 150; // 通道3 (D35 左上工作舵机) 初始竖直收回角 150°
constexpr uint8_t SERVO_RU_STRIKE_DEG =
    55; // 通道3 (D35 左上工作舵机) 默认下方果击打角 55° (上方果 25° 见 harvest_config.h)
constexpr uint16_t SERVO_STRIKE_HOLD_MS =
    450; // 150°->25°/55° (95°~125°) 到位即刻收回时长 (ms)

// ============================================================================
// 9. 双路 OpenMV 视觉串口配置（接扩展板左下角 "四组UART串口" 2 和 3）
//    对齐仓库 feat/openmv-v010 (openmv/当前版本/protocol.py & config.py):
//      - 波特率：115200 bps (8N1)，OpenMV 端需将 config.py 的 UART_ENABLED 设为
//      True
//      -
//      协议帧：$MV1,<seq>,<ms>,<state>,<cx>,<cy>,<w>,<h>,<pixels>,<gCnt>,<yCnt>*<XOR_HEX>\n
//      - Serial2 (T16 / R17) <-> 视觉口 2（建议左 OpenMV：P4 TX -> R17, P5 RX
//      -> T16）
//      - Serial3 (T14 / R15) <-> 视觉口 3（建议右 OpenMV：P4 TX -> R15, P5 RX
//      -> T14）
// ============================================================================
constexpr uint32_t OPENMV_BAUD_RATE = 115200;
constexpr uint16_t OPENMV_ONLINE_TIMEOUT_MS =
    1000;                                   // 超过 1s 未收到合法 MV1 帧视为离线
constexpr float VEL_INTEGRAL_LIMIT = 95.0f; // 积分抗饱和限幅 (恢复柔和限幅，不让平地猛给力矩)
constexpr uint16_t VEL_FAULT_MS =
    450; // 编码器断线/反相超过 450ms 自动切回开环防飞车保护

// ============================================================================
// 8. USB 调试串口与遥测
// ============================================================================
constexpr uint32_t SERIAL_BAUD_RATE = 115200;
constexpr uint16_t TELEMETRY_INTERVAL_MS = 200;
constexpr uint16_t TEST_DEFAULT_DUR_MS = 1500;
