// ============================================================================
// 【硬件板级锁定表 (BSP)】引脚映射、物理尺寸、串口协议与底层保护常数
//   - 适配主板：Arduino Mega 2560 + Pro Max V3.3 + 4×333RPM 麦轮 + 4×HC-SR04
//               + HWT101CT IMU + 双 OpenMV + D35 工作舵机
//   - 除非重新改硬件接线或换电机/轮子，否则平时调参无需修改本文件！
// ============================================================================
#pragma once

#include <Arduino.h>

// ============================================================================
// 1. 四路直流电机驱动 (两块 L298N，4 个 ENA/ENB 跳帽均已拔掉)
// ============================================================================
constexpr uint8_t PIN_MOTOR_FL_EN = 5;    // 左前 (FL): E5 / 24 / 25 <-> 编码器 A12/A13
constexpr uint8_t PIN_MOTOR_FL_IN1 = 24;
constexpr uint8_t PIN_MOTOR_FL_IN2 = 25;

constexpr uint8_t PIN_MOTOR_RL_EN = 6;    // 左后 (RL): E6 / 22 / 23 <-> 编码器 A8/A9
constexpr uint8_t PIN_MOTOR_RL_IN1 = 22;
constexpr uint8_t PIN_MOTOR_RL_IN2 = 23;

constexpr uint8_t PIN_MOTOR_FR_EN = 7;    // 右前 (FR): E7 / 26 / 27 <-> 编码器 A14/A15
constexpr uint8_t PIN_MOTOR_FR_IN1 = 26;
constexpr uint8_t PIN_MOTOR_FR_IN2 = 27;

constexpr uint8_t PIN_MOTOR_RR_EN = 8;    // 右后 (RR): E8 / 28 / 29 <-> 编码器 A10/A11
constexpr uint8_t PIN_MOTOR_RR_IN1 = 28;
constexpr uint8_t PIN_MOTOR_RR_IN2 = 29;

// 转向极性：正指令对应前进方向（实测锁定）
constexpr bool MOTOR_FL_REVERSED = false;
constexpr bool MOTOR_RL_REVERSED = false;
constexpr bool MOTOR_FR_REVERSED = true;
constexpr bool MOTOR_RR_REVERSED = true;

// 单轮 PWM 前馈比例（按 333RPM 实测空转脉冲标定对齐）
constexpr float MOTOR_FL_SCALE = 0.84f;
constexpr float MOTOR_RL_SCALE = 0.92f;
constexpr float MOTOR_FR_SCALE = 0.91f;
constexpr float MOTOR_RR_SCALE = 1.00f;

constexpr int16_t MOTOR_PWM_MAX = 255;
constexpr int16_t MOTOR_PWM_MIN_EFFECTIVE = 35;
constexpr uint16_t MOTOR_DIR_DEADTIME_US = 100;

// ============================================================================
// 2. 四路超声波传感器 (HC-SR04，分时轮询防串扰)
// ============================================================================
constexpr uint8_t PIN_US_FRONT_TRIG = A4; // 前 (F): A4 / A5
constexpr uint8_t PIN_US_FRONT_ECHO = A5;
constexpr uint8_t PIN_US_REAR_TRIG = A2;  // 后 (B): A2 / A3
constexpr uint8_t PIN_US_REAR_ECHO = A3;
constexpr uint8_t PIN_US_LEFT_TRIG = A0;  // 左 (L): A0 / A1
constexpr uint8_t PIN_US_LEFT_ECHO = A1;
constexpr uint8_t PIN_US_RIGHT_TRIG = A6; // 右 (R): A6 / A7
constexpr uint8_t PIN_US_RIGHT_ECHO = A7;

constexpr uint16_t US_SLOT_INTERVAL_MS = 28;
constexpr uint32_t US_TIMEOUT_US = 10000;  // ~1715 mm
constexpr uint16_t US_MIN_VALID_MM = 25;
constexpr uint16_t US_MAX_VALID_MM = 1700;
constexpr uint8_t US_STALE_LIMIT = 3;

// ============================================================================
// 3. 物理启动/急停按钮 (D2) 与通用辅助测试默认值
// ============================================================================
constexpr bool ENABLE_START_BUTTON = true;
constexpr uint8_t PIN_START_BTN = 2;
constexpr uint16_t BTN_DEBOUNCE_MS = 40;
constexpr uint16_t BTN_START_DELAY_MS = 1500;

constexpr uint8_t AUTO_SERVO_TEST_PIN = 35;
constexpr int16_t AUTO_LTEST_LEG1_MM = 800;
constexpr bool AUTO_LTEST_TURN_LEFT = false;
constexpr int16_t AUTO_LTEST_LEG2_MM = 800;
constexpr int8_t AUTO_LTEST_ARC_SIGN = 0;

// ============================================================================
// 4. 加减速斜率、串级限幅与麦轮底层运动学保护常数
// ============================================================================
constexpr uint16_t DRIVE_SOFT_START_MS = 180;
constexpr int16_t DRIVE_SOFT_START_PWM = 75;
constexpr float SPEED_ACCEL_PWM_PER_SEC = 340.0f;
constexpr float SPEED_DECEL_PWM_PER_SEC = 380.0f;

constexpr uint16_t DEFAULT_SIDE_WALL_MAX_MM = 240;
constexpr float DEFAULT_KP_CENTER = 0.30f;
constexpr float DEFAULT_KD_CENTER = 0.08f;
constexpr int16_t DEFAULT_MAX_STEER_PWM = 58;

constexpr bool MECANUM_STRAFE_INVERT = false;
constexpr float MECANUM_STRAFE_SCALE = 0.92f;

constexpr int16_t ALIGN_STRAFE_MAX_PWM = 95;
constexpr int16_t ALIGN_STRAFE_MIN_PWM = 65;
constexpr int16_t ALIGN_TOL_MM = 6;
constexpr uint16_t ALIGN_HOLD_MS = 120;
constexpr uint16_t ALIGN_MAX_MS = 1200;

constexpr float DRIVE_STRAFE_KP = 0.00f;
constexpr int16_t DRIVE_STRAFE_MAX_PWM = 20;
constexpr uint16_t EXIT_CALM_DIST_MM = 500;
constexpr int16_t EXIT_CALM_PWM = 120;

constexpr uint8_t END_STOP_CONFIRM_COUNT = 2;
constexpr uint16_t LANE_END_GUARD_MS = 400;

// ============================================================================
// 5. 串口陀螺仪 / IMU (Serial1: RX1=D19, TX1=D18, 维特 HWT101CT-TTL @ 9600)
// ============================================================================
constexpr uint8_t IMU_PROTO_YAHBOOM = 0;
constexpr uint8_t IMU_PROTO_WIT_HWT101 = 1;
constexpr uint8_t IMU_PROTOCOL = IMU_PROTO_WIT_HWT101;

constexpr uint32_t IMU_BAUD_RATE =
    (IMU_PROTOCOL == IMU_PROTO_WIT_HWT101) ? 9600UL : 115200UL;
constexpr uint8_t IMU_FRAME_HEAD1 = 0x7E;
constexpr uint8_t IMU_FRAME_HEAD2 = 0x23;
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
constexpr uint16_t IMU_ONLINE_TIMEOUT_MS = 500;
constexpr bool IMU_YAW_INVERT = false;

// ============================================================================
// 6. 转向、跨垄边沿与安全超时底层常数
// ============================================================================
constexpr int16_t DEFAULT_TURN_MAX_PWM = 185;
constexpr int16_t DEFAULT_TURN_MIN_PWM = 95;
constexpr float DEFAULT_TURN_KP = 2.50f;
constexpr float DEFAULT_TURN_KD = 0.42f;
constexpr float DEFAULT_TURN_ARC_RATIO = 0.00f;
constexpr float DEFAULT_TURN_TOL_DEG = 2.0f;
constexpr uint16_t DEFAULT_TURN_HOLD_MS = 100;
constexpr uint16_t DEFAULT_TURN_FALLBACK_90_MS = 550;
constexpr uint16_t DEFAULT_TURN_TIMEOUT_MS = 3500;

constexpr int16_t DEFAULT_CROSS_PWM = 120;
constexpr uint16_t DEFAULT_CROSS_RIDGE_MAX_MM = 420;
constexpr uint16_t DEFAULT_CROSS_OPEN_MIN_MM = 550;
constexpr uint8_t DEFAULT_CROSS_DEBOUNCE_CNT = 2;
constexpr uint16_t DEFAULT_CROSS_MIN_MS = 220;
constexpr uint16_t DEFAULT_CROSS_CENTER_MM = 35;
constexpr uint16_t DEFAULT_CROSS_MAX_DIST_MM = 625;

constexpr uint16_t CARPET_CAM_FRESH_MS = 600;
constexpr uint16_t CARPET_DETECT_WINDOW_MM = 220;
constexpr float DEFAULT_STRAFE_YAW_KP = 5.0f;
constexpr float DEFAULT_STRAFE_YAW_KD = 0.22f;

constexpr int16_t DEFAULT_P1_SHIFT_PWM = 95;
constexpr uint16_t DEFAULT_P1_SHIFT_MAX_MS = 800;

constexpr uint16_t DEFAULT_CROSS_CENTER_MS = 1600;
constexpr uint16_t DEFAULT_CROSS_MAX_MS = 4500;
constexpr uint16_t DEFAULT_SETTLE_MS = 90;
constexpr uint16_t DEFAULT_EXIT_MAX_MS = 25000;
constexpr uint16_t DEFAULT_HOME_DRIVE_MS = 6500;

// ============================================================================
// 7. 四路正交编码器 (PCINT2: A8-A15) 与四轮独立速度 PI 闭环
// ============================================================================
constexpr bool ENCODER_FL_REVERSED = true;
constexpr bool ENCODER_RL_REVERSED = true;
constexpr bool ENCODER_FR_REVERSED = false;
constexpr bool ENCODER_RR_REVERSED = false;
constexpr float ENCODER_COUNTS_PER_REV = 1320.0f; // 11 PPR x4 x 1:30 (333RPM)
constexpr float WHEEL_DIAMETER_MM = 75.0f;
constexpr uint16_t ENCODER_SAMPLE_MS = 50;

constexpr bool DEFAULT_VEL_PID_ENABLED = true;
constexpr float DEFAULT_WHEEL_MAX_MMS = 900.0f;
constexpr float DEFAULT_VEL_KP = 0.10f;
constexpr float DEFAULT_VEL_KI = 0.25f;
constexpr float VEL_INTEGRAL_LIMIT = 95.0f;
constexpr uint16_t VEL_FAULT_MS = 450;

// ============================================================================
// 8. 舵机硬件引脚与通道映射 (当前仅使用 D35 通道 3)
// ============================================================================
constexpr uint8_t SERVO_COUNT = 4;
constexpr bool SERVO_ONLY_D35 = true;
constexpr uint8_t PIN_SERVO_LD = 32;
constexpr uint8_t PIN_SERVO_RD = 33;
constexpr uint8_t PIN_SERVO_LU = 34;
constexpr uint8_t PIN_SERVO_RU = 35;
constexpr uint16_t SERVO_MIN_US = 500;
constexpr uint16_t SERVO_MAX_US = 2500;
constexpr uint8_t SERVO_CENTER_DEG = 90;
constexpr uint8_t SERVO_TEST_OFFSET = 25;
constexpr uint16_t SERVO_TEST_STEP_MS = 900;

constexpr uint8_t SERVO_LD_IDLE_DEG = 30;
constexpr uint8_t SERVO_LD_STRIKE_DEG = 170;
constexpr uint8_t SERVO_RD_IDLE_DEG = 150;
constexpr uint8_t SERVO_RD_STRIKE_DEG = 10;
constexpr uint8_t SERVO_LU_IDLE_DEG = 150;
constexpr uint8_t SERVO_LU_STRIKE_DEG = 15;
constexpr uint8_t SERVO_RU_IDLE_DEG = 150;
constexpr uint8_t SERVO_RU_STRIKE_DEG = 55;

// ============================================================================
// 9. 双路 OpenMV 串口与视觉底层保护常数
//    Serial2 (R17/T16): 左 OpenMV ($HV3 芒果/果树)
//    Serial3 (R15/T14): 右 OpenMV ($CP1 地面毛毯)
// ============================================================================
constexpr uint32_t OPENMV_BAUD_RATE = 115200;
constexpr uint16_t OPENMV_ONLINE_TIMEOUT_MS = 1000;
constexpr uint8_t HARVEST_CAMERA_PORT = 2;
constexpr uint8_t HARVEST_WORK_SERVO_CHANNEL = 3; // D35
constexpr uint32_t HARVEST_FRAME_FRESH_MS = 350;
constexpr float HARVEST_STOPPED_WHEEL_MMS = 8.0f;
constexpr uint16_t HARVEST_END_BRAKE_MS = 220;

// ============================================================================
// 10. USB 调试串口与遥测
// ============================================================================
constexpr uint32_t SERIAL_BAUD_RATE = 115200;
constexpr uint16_t TELEMETRY_INTERVAL_MS = 200;
constexpr uint16_t TEST_DEFAULT_DUR_MS = 1500;
