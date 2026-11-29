// ============================================================================
// 【视觉疏果控制器】L2~L7 垄见青果刹停 -> 3帧静止均值 -> 微步对中 -> D35 击打复核
//   - 从 main.cpp 独立拆出，便于阅读、维护和在比赛主循环中一键挂载。
// ============================================================================
#pragma once

#include <Arduino.h>

#include "config.h"
#include "encoder_array.h"
#include "imu_serial.h"
#include "mission.h"
#include "motor_driver.h"
#include "openmv_serial.h"
#include "servo_controller.h"
#include "tracker.h"
#include "ultrasonic_array.h"

class HarvestAlignController {
 public:
  enum State : uint8_t {
    HA_OFF = 0,
    HA_PEEK,
    HA_NUDGE,
    HA_STRIKE,
    HA_VERIFY
  };

  void begin(MotorDriver* motors,
             UltrasonicArray* ultrasonics,
             EncoderArray* encoders,
             ImuSerial* imu,
             OpenMvManager* openmv,
             CorridorTracker* tracker,
             MissionController* mission,
             ServoController* servos);

  void reset();
  void update(uint32_t nowMs);

  State state() const { return state_; }
  const HarvestFrame& activeFrame(uint32_t nowMs) const;
  static bool isCameraFresh(const HarvestFrame& frame, uint32_t nowMs);

 private:
  void enterPeek(uint32_t nowMs, bool brakeNow);
  void resumeAfterHarvest(float odomMm, float cooldownMm);

  MotorDriver* motors_ = nullptr;
  UltrasonicArray* ultrasonics_ = nullptr;
  EncoderArray* encoders_ = nullptr;
  ImuSerial* imu_ = nullptr;
  OpenMvManager* openmv_ = nullptr;
  CorridorTracker* tracker_ = nullptr;
  MissionController* mission_ = nullptr;
  ServoController* servos_ = nullptr;

  State state_ = HA_OFF;
  uint32_t stateMs_ = 0;
  uint32_t brakeMs_ = 0;
  bool braking_ = false;
  bool laneForward_ = true;
  bool backtracked_ = false;
  uint8_t strikeCount_ = 0;
  float originMm_ = 0.0f;
  float nudgeStartMm_ = 0.0f;
  float nudgeTargetMm_ = 0.0f;
  float yawDeg_ = 0.0f;
  bool useImu_ = false;
  uint8_t steps_ = 0;
  uint16_t lastSeq_ = 0;
  bool hasSeq_ = false;
  uint8_t confirmStreak_ = 0;
  uint8_t clearStreak_ = 0;
  int32_t errSum_ = 0;
  char confirmTarget_ = 'N';
  int8_t strikeChannel_ = -1;

  uint8_t harvestLane_ = 0;
  float laneStartMm_ = 0.0f;
  bool cooldownActive_ = false;
  float cooldownStartMm_ = 0.0f;
  float cooldownDistMm_ = HARVEST_TREE_COOLDOWN_MM;
};
