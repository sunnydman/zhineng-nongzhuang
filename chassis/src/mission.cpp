// ============================================================================
// 【文件作用】全程 7 垄比赛与 U 形换垄任务状态机实现
//   - 串起整场比赛的每一步：启动区柔和出库直冲顶围栏 -> 90° 过弯进第 7 沟 ->
//     7 垄蛇形遍历（每次端头 90° -> 扫垄边沿+里程兜底跨垄 -> 90° 进新沟）->
//     第 1 沟倒车对口 -> 90° 对正入口 -> 编码器直行停入启动区。
//   - 所有距离/速度/转弯参数都在 include/config.h 修改，一般不用改此文件。
// ============================================================================
#include "mission.h"

#include <math.h>

// ============================================================================
// 全程比赛与换垄任务状态机（对应专本组 7 条 400mm 垄沟场地）
//
// 【完整比赛闭环路线（串口发 'F' 或按 D2 启动按钮）】
//   1. MS_EXIT_TO_TOP     : 启动区出库，沿左通道(+Y, 0°)仅贴左外围栏(85mm)直冲至顶围栏(Y=4600)
//   2. MS_TURN_ENTER_FIRST: 前向弧线右转 90°(-90°)，车体稳落第 7 垄(+X)
//   3. MS_TRACK_LANE × 7  : 由第 7 垄自上而下蛇形遍历至第 1 垄（右U弯→Ch6→左U弯→Ch5→...→Ch1）
//      - 每次换垄：MS_TURN_1(弧线90°) -> MS_CROSS_RIDGE(超声边沿+140mm编码器对中, 680mm兜底) -> MS_TURN_2(弧线90°)
//   4. MS_RETURN_REVERSE  : 第 1 垄到达右围栏后，沿第 1 垄倒车居中退回，靠后超声(130mm)停在左围栏前
//   5. MS_TURN_HOME       : 后退偏置弧线右转 90°(180°)，车头面向入口(-Y)并对齐 400mm 入口中线
//   6. MS_ENTER_START_ZONE: 编码器闭环直行 650mm，将 320mm 车体完整停入 1000mm 启动区中央
// ============================================================================

void MissionController::begin(
    MotorDriver* motors,
    UltrasonicArray* sensors,
    EncoderArray* encoders,
    ImuSerial* imu,
    CorridorTracker* tracker,
    OpenMvManager* openmv) {
  motors_ = motors;
  sensors_ = sensors;
  encoders_ = encoders;
  imu_ = imu;
  tracker_ = tracker;
  openmv_ = openmv;
  abort();
}

void MissionController::abort() {
  job_ = JOB_NONE;
  state_ = MS_IDLE;
  currentLane_ = 0;
  totalLanes_ = 0;
  carpetCrossUsed_ = 0;
  crossPhase_ = CROSS_SEEK_RIDGE;
  frontStopStreak_ = 0;
  lastFrontMs_ = 0;
  if (tracker_ != nullptr) {
    tracker_->stop();
  } else if (motors_ != nullptr) {
    motors_->stopAll();
  }
}

void MissionController::enterState(MissionState next, uint32_t nowMs) {
  state_ = next;
  stateEnterMs_ = nowMs;
  frontStopStreak_ = 0;
  lastFrontMs_ = 0;
  strafeCarpetMode_ = false;
  wallPrevErrValid_ = false;
  wallPrevErrMm_ = 0;
  wallLastUpdateMs_ = 0;
  wallFilteredDErr_ = 0.0f;
  smoothSpeedPwm_ = 0.0f;
  lastSpeedRampMs_ = 0;
}

bool MissionController::isRightCarpetDetected(uint32_t nowMs, bool* camOnline) const {
  if (openmv_ == nullptr) {
    if (camOnline != nullptr) *camOnline = false;
    return false;
  }
  const auto& cp = openmv_->port3().carpet();
  const bool online = cp.received && ((nowMs - cp.rxMs) <= CARPET_CAM_FRESH_MS);
  if (camOnline != nullptr) {
    *camOnline = online;
  }
  return online && cp.carpet;
}

int16_t MissionController::rampSpeed(int16_t targetPwm, uint32_t nowMs) {
  if (lastSpeedRampMs_ == 0) {
    lastSpeedRampMs_ = nowMs;
    smoothSpeedPwm_ = static_cast<float>(min(targetPwm, DRIVE_SOFT_START_PWM));
    return static_cast<int16_t>(smoothSpeedPwm_);
  }
  uint32_t dtMs = nowMs - lastSpeedRampMs_;
  if (dtMs > 0) {
    lastSpeedRampMs_ = nowMs;
    float dtSec = min(static_cast<float>(dtMs) * 0.001f, 0.10f);
    float target = static_cast<float>(targetPwm);
    if (target > smoothSpeedPwm_) {
      smoothSpeedPwm_ = min(target, smoothSpeedPwm_ + SPEED_ACCEL_PWM_PER_SEC * dtSec);
    } else if (target < smoothSpeedPwm_) {
      smoothSpeedPwm_ = max(target, smoothSpeedPwm_ - SPEED_DECEL_PWM_PER_SEC * dtSec);
    }
  }
  return static_cast<int16_t>(smoothSpeedPwm_);
}

void MissionController::startDriveDistanceMm(int16_t distMm, uint32_t nowMs) {
  abort();
  if (distMm == 0 || encoders_ == nullptr) {
    return;
  }
  job_ = JOB_DRIVE_DIST;
  driveTargetMm_ = distMm;
  driveStartDistMm_ = encoders_->avgDistanceMm();
  nominalHeadingDeg_ = (imu_ != nullptr && imu_->isOnline(nowMs)) ? imu_->yawDeg() : 0.0f;
  Serial.print(F("[DRIVE] 开始编码器定距直行，目标: "));
  Serial.print(distMm);
  Serial.println(F(" mm"));
  enterState(MS_DRIVE_DIST, nowMs);
}

void MissionController::startLTest(
    int16_t leg1Mm, bool turnLeft, int16_t leg2Mm, int8_t arcSign, uint32_t nowMs) {
  abort();
  if (leg1Mm <= 0 || leg2Mm <= 0 || encoders_ == nullptr) {
    return;
  }
  job_ = JOB_L_TEST;
  currentTurnLeft_ = turnLeft;
  driveTargetMm_ = leg1Mm;
  ltestLeg2Mm_ = leg2Mm;
  ltestArcSign_ = arcSign;
  driveStartDistMm_ = encoders_->avgDistanceMm();

  // 以发车瞬间朝向作为 0.0° 参考基准，便于直接读取第 1 段、转向、第 2 段的航向误差
  if (imu_ != nullptr && imu_->isOnline(nowMs)) {
    imu_->zeroYaw();
  }
  nominalHeadingDeg_ = 0.0f;

  Serial.print(F("[LTEST] === 启动 直线->转弯->直行 测试: 直行 "));
  Serial.print(leg1Mm);
  Serial.print(F("mm -> "));
  Serial.print(turnLeft ? F("左转90°") : F("右转90°"));
  Serial.print((arcSign != 0) ? F("(弧线)") : F("(原地)"));
  Serial.print(F(" -> 直行 "));
  Serial.print(leg2Mm);
  Serial.println(F("mm ==="));
  enterState(MS_LTEST_LEG1, nowMs);
}

void MissionController::startTurnStep(
    MissionState turnState, float targetYawDeg, bool turnLeft, int8_t arcSign, uint32_t nowMs) {
  turnLeft_ = turnLeft;
  turnArcSign_ = arcSign;
  turnTargetYawDeg_ = ImuSerial::wrapAngleDeg(targetYawDeg);
  turnUseImu_ = (imu_ != nullptr) && imu_->isOnline(nowMs);
  turnInTolSinceMs_ = 0;
  enterState(turnState, nowMs);

  Serial.print(F("[MISSION] "));
  Serial.print(stateName(turnState));
  Serial.print(turnLeft ? F(" 左转90° ") : F(" 右转90° "));
  if (arcSign > 0 && params_.turnArcRatio > 0.01f) Serial.print(F("[前向弧线] "));
  else if (arcSign < 0 && params_.turnArcRatio > 0.01f) Serial.print(F("[后退弧线] "));
  else Serial.print(F("[原地旋转] "));

  if (turnUseImu_) {
    Serial.print(F("目标航向="));
    Serial.print(turnTargetYawDeg_, 1);
    Serial.println(F("°"));
  } else {
    Serial.print(F("IMU离线，降级定时="));
    Serial.print(params_.turnFallback90Ms);
    Serial.println(F(" ms"));
  }
}

void MissionController::startTurn90(bool turnLeft, int8_t arcSign, uint32_t nowMs) {
  abort();
  job_ = JOB_TURN_ONLY;
  currentTurnLeft_ = turnLeft;
  nominalHeadingDeg_ = (imu_ != nullptr && imu_->isOnline(nowMs)) ? imu_->yawDeg() : 0.0f;
  float target = ImuSerial::wrapAngleDeg(nominalHeadingDeg_ + (turnLeft ? 90.0f : -90.0f));
  nominalHeadingDeg_ = target;
  startTurnStep(MS_TURN_1, target, turnLeft, arcSign, nowMs);
}

void MissionController::startLaneChange(bool turnLeft, uint32_t nowMs) {
  abort();
  job_ = JOB_LANE_CHANGE;
  currentTurnLeft_ = turnLeft;
  nominalHeadingDeg_ = (imu_ != nullptr && imu_->isOnline(nowMs)) ? imu_->yawDeg() : 0.0f;
  float target = ImuSerial::wrapAngleDeg(nominalHeadingDeg_ + (turnLeft ? 90.0f : -90.0f));
  nominalHeadingDeg_ = target;
  startTurnStep(MS_TURN_1, target, turnLeft, +1, nowMs);
}

void MissionController::startStrafeCrossTest(uint32_t nowMs) {
  abort();
  job_ = JOB_STRAFE_TEST;
  if (imu_ != nullptr && imu_->isOnline(nowMs)) {
    imu_->zeroYaw();
  }
  nominalHeadingDeg_ = 0.0f;

  // 自动识别当前停在右端头(车头近外墙)还是左端头(车尾近外墙)，空地默认按右端头处理
  bool atRightEnd = true;
  if (sensors_ != nullptr) {
    const auto& f = sensors_->get(US_FRONT);
    const auto& b = sensors_->get(US_REAR);
    const uint16_t wallMax = tracker_->params().sideWallMaxMm;
    const bool rearWall = b.valid && (b.filteredMm <= wallMax);
    const bool frontWall = f.valid && (f.filteredMm <= wallMax);
    if (rearWall && !frontWall) {
      atRightEnd = false;
    }
  }
  currentTurnLeft_ = !atRightEnd;
  Serial.print(F("[STRAFE_TEST] 启动单次向右平移跨垄测试（自动识别="));
  Serial.print(atRightEnd ? F("右端头/空地 F贴外墙") : F("左端头 B贴外墙"));
  Serial.println(F("）"));
  enterState(MS_SETTLE_BEFORE_CROSS, nowMs);
}

void MissionController::startSnakeMission(uint8_t totalLanes, bool firstTurnLeft, uint32_t nowMs) {
  abort();
  if (totalLanes == 0) {
    return;
  }
  job_ = JOB_SNAKE;
  totalLanes_ = totalLanes;
  currentLane_ = 1;
  currentTurnLeft_ = firstTurnLeft;
  nominalHeadingDeg_ = (imu_ != nullptr && imu_->isOnline(nowMs)) ? imu_->yawDeg() : 0.0f;

  Serial.print(F("[MISSION] 启动多垄蛇形遍历：共 "));
  Serial.print(totalLanes_);
  Serial.print(F(" 垄，首端头="));
  Serial.println(firstTurnLeft ? F("左转") : F("右转"));

  if (imu_ != nullptr && imu_->isOnline(nowMs)) {
    tracker_->startForwardWithHeading(nominalHeadingDeg_);
  } else {
    tracker_->startForward(nowMs);
  }
  enterState(MS_TRACK_LANE, nowMs);
}

void MissionController::startFullMatch(uint8_t totalLanes, uint32_t nowMs) {
  abort();
  if (totalLanes == 0) {
    return;
  }
  job_ = JOB_FULL_MATCH;
  totalLanes_ = totalLanes;
  currentLane_ = 0;
  currentTurnLeft_ = false;

  // 发车瞬间把当前朝向锁定为 0° 全局参考零点，后续所有转向均按 90° 整数步进不累积误差
  if (imu_ != nullptr && imu_->isOnline(nowMs)) {
    imu_->zeroYaw();
  }
  nominalHeadingDeg_ = 0.0f;

  Serial.print(F("[MISSION] === 启动完整比赛闭环 ("));
  Serial.print(totalLanes_);
  Serial.println(F(" 垄) === 串级柔和出库(无平移) -> 轻弧线0碰墙蛇形 -> 倒车回库"));
  exitStartDistMm_ = (encoders_ != nullptr) ? encoders_->avgDistanceMm() : 0.0f;
  enterState(MS_EXIT_TO_TOP, nowMs);
}

void MissionController::update(uint32_t nowMs) {
  if (state_ == MS_IDLE || motors_ == nullptr || sensors_ == nullptr || tracker_ == nullptr) {
    return;
  }

  switch (state_) {
    case MS_IDLE:
      return;

#if !CHASSIS_SLIM_ACTIVE
    case MS_DRIVE_DIST:
      if (stepDriveDist(nowMs)) {
        motors_->stopAll();
        Serial.print(F("[DRIVE] 结束，编码器实走: "));
        if (encoders_ != nullptr) {
          Serial.print(encoders_->avgDistanceMm() - driveStartDistMm_, 1);
        }
        Serial.println(F(" mm"));
        abort();
      }
      return;

    // ---------------------- L 形测试：直行 -> 90°转弯 -> 直行 ----------------------
    case MS_LTEST_LEG1:
      if (stepDriveDist(nowMs)) {
        bool hitObstacle = (frontStopStreak_ >= END_STOP_CONFIRM_COUNT);
        motors_->stopAll();
        Serial.print(F("[LTEST] 第1段直行完成: 实走="));
        if (encoders_ != nullptr) {
          Serial.print(encoders_->avgDistanceMm() - driveStartDistMm_, 1);
        }
        Serial.print(F(" mm, 当前航向="));
        if (imu_ != nullptr && imu_->isOnline(nowMs)) {
          Serial.print(imu_->yawDeg(), 1);
          Serial.println(F("° (目标 0.0°)"));
        } else {
          Serial.println(F("IMU离线"));
        }
        if (hitObstacle) {
          Serial.println(F("[LTEST] 第1段触发前方超声防撞 -> 安全中止测试"));
          abort();
          return;
        }
        enterState(MS_LTEST_PAUSE1, nowMs);
      }
      return;

    case MS_LTEST_PAUSE1:
      motors_->stopAll();
      if ((nowMs - stateEnterMs_) >= params_.settleMs) {
        nominalHeadingDeg_ = ImuSerial::wrapAngleDeg(
            nominalHeadingDeg_ + (currentTurnLeft_ ? 90.0f : -90.0f));
        startTurnStep(MS_LTEST_TURN, nominalHeadingDeg_, currentTurnLeft_, ltestArcSign_, nowMs);
      }
      return;

    case MS_LTEST_TURN:
      if (stepTurn(nowMs)) {
        motors_->stopAll();
        sensors_->clearFilters();
        Serial.print(F("[LTEST] 90°转向完成: 当前航向="));
        if (imu_ != nullptr && imu_->isOnline(nowMs)) {
          Serial.print(imu_->yawDeg(), 1);
          Serial.print(F("° (目标 "));
          Serial.print(nominalHeadingDeg_, 1);
          Serial.println(F("°)"));
        } else {
          Serial.println(F("IMU离线"));
        }
        enterState(MS_LTEST_PAUSE2, nowMs);
      }
      return;

    case MS_LTEST_PAUSE2:
      motors_->stopAll();
      if ((nowMs - stateEnterMs_) >= params_.settleMs && sensors_->allSampledOnce()) {
        driveTargetMm_ = ltestLeg2Mm_;
        driveStartDistMm_ = (encoders_ != nullptr) ? encoders_->avgDistanceMm() : 0.0f;
        Serial.print(F("[LTEST] 开始第2段直行，目标: "));
        Serial.print(driveTargetMm_);
        Serial.println(F(" mm"));
        enterState(MS_LTEST_LEG2, nowMs);
      }
      return;

    case MS_LTEST_LEG2:
      if (stepDriveDist(nowMs)) {
        motors_->stopAll();
        Serial.print(F("[LTEST] === 第2段直行完成: 实走="));
        if (encoders_ != nullptr) {
          Serial.print(encoders_->avgDistanceMm() - driveStartDistMm_, 1);
        }
        Serial.print(F(" mm, 最终航向="));
        if (imu_ != nullptr && imu_->isOnline(nowMs)) {
          Serial.print(imu_->yawDeg(), 1);
          Serial.print(F("° (目标 "));
          Serial.print(nominalHeadingDeg_, 1);
          Serial.println(F("°) ==="));
        } else {
          Serial.println(F("IMU离线 ==="));
        }
        abort();
      }
      return;

    // 阶段 0：发车前原地麦轮微横移对中（锁死 0° 航向，先对齐左外围栏 76mm 再柔和出库）
    case MS_ALIGN_START:
      if (stepAlignStart(nowMs)) {
        motors_->stopAll();
        exitStartDistMm_ = (encoders_ != nullptr) ? encoders_->avgDistanceMm() : 0.0f;
        enterState(MS_EXIT_TO_TOP, nowMs);
      }
      return;
#endif

    // 阶段 1：启动区出发，沿左通道(+Y)串级限幅直冲至顶围栏(Y=4600)
    case MS_EXIT_TO_TOP:
      if (stepExitToTop(nowMs)) {
        motors_->brakeAll();
        sensors_->clearFilters();
        enterState(MS_SETTLE_BEFORE_ENTER, nowMs);
      }
      return;

    case MS_SETTLE_BEFORE_ENTER:
      if ((nowMs - stateEnterMs_) < 60UL) {
        motors_->brakeAll();
      } else {
        motors_->stopAll();
      }
      if ((nowMs - stateEnterMs_) >= params_.settleMs && sensors_->allSampledOnce()) {
        motors_->stopAll();
        crossTotalStartDistMm_ = (encoders_ != nullptr) ? encoders_->strafeDistanceMm() : 0.0f;
        Serial.print(F("[MISSION] L0 末端右移拉开左墙 (目标 L>="));
        Serial.print(DEFAULT_P1_SPIN_LEFT_MM);
        Serial.print(F("mm, 上限 "));
        Serial.print(DEFAULT_P1_SHIFT_MAX_MM);
        Serial.println(F("mm)"));
        enterState(MS_P1_SHIFT_RIGHT, nowMs);
      }
      return;

    // 阶段 1B：L0 末端单向向右微平移拉开左墙，防止自旋右转 90° 时左端碰墙
    case MS_P1_SHIFT_RIGHT:
      if (stepP1ShiftRight(nowMs)) {
        motors_->brakeAll();
        enterState(MS_SETTLE_BEFORE_TURN_ENTER, nowMs);
      }
      return;

    case MS_SETTLE_BEFORE_TURN_ENTER:
      if ((nowMs - stateEnterMs_) < 60UL) {
        motors_->brakeAll();
      } else {
        motors_->stopAll();
      }
      if ((nowMs - stateEnterMs_) >= params_.settleMs) {
        motors_->stopAll();
        nominalHeadingDeg_ = ImuSerial::wrapAngleDeg(nominalHeadingDeg_ - 90.0f);
        startTurnStep(MS_TURN_ENTER_FIRST, nominalHeadingDeg_, false, 0, nowMs);
      }
      return;

    // 阶段 2：顶围栏前向弧线右转 90° 进入第 7 垄 (+X)
    case MS_TURN_ENTER_FIRST:
      if (stepTurn(nowMs)) {
        motors_->stopAll();
        sensors_->clearFilters();  // 清空转向前的近墙滤波残留
        enterState(MS_SETTLE_AFTER_ENTER, nowMs);
      }
      return;

    case MS_SETTLE_AFTER_ENTER:
      motors_->stopAll();
      if ((nowMs - stateEnterMs_) >= params_.settleMs && sensors_->allSampledOnce()) {
        currentLane_ = 1;
        currentTurnLeft_ = false;  // 第 7 垄(+X)到右围栏后先右U弯进第 6 垄
        Serial.print(F("[MISSION] 进入第 1/"));
        Serial.print(totalLanes_);
        Serial.println(F(" 垄（场地 7 号沟）"));
        if (imu_ != nullptr && imu_->isOnline(nowMs)) {
          tracker_->startForwardWithHeading(nominalHeadingDeg_);
        } else {
          tracker_->startForward(nowMs);
        }
        // 第一个 L 型第 2 边（第 1 垄/7 号沟，无果树）：独立高速巡航 + 左侧贴上方围栏居中目标
        tracker_->setSpeedOverridePwm(DEFAULT_FAST_L_PWM);
        tracker_->setSingleWallOverrideMm(DEFAULT_LANE1_LEFT_WALL_MM);
        if (CROSS_BY_STRAFE && KEEP_HEADING_NO_UTURN && currentLane_ < totalLanes_) {
          tracker_->setLeadStopOverrideMm(DEFAULT_STRAFE_END_STOP_MM);
        }
        enterState(MS_TRACK_LANE, nowMs);
      }
      return;

    // 阶段 3：垄沟内双环居中直行，到达端头围栏后转入 U 形换垄或回库
    case MS_TRACK_LANE:
      if (tracker_->hasReachedEnd()) {
        if (currentLane_ >= totalLanes_) {
          if (job_ == JOB_FULL_MATCH) {
            if ((totalLanes_ % 2) == 1) {
              // 奇数条沟(如 7 沟)结束于 1 号沟右围栏 -> 先刹稳清滤波，再沿 1 号沟笔直倒车退回左围栏入口
              Serial.println(F("[MISSION] 最后一条沟完成 -> 停稳后沿 1 号沟倒车对准左围栏入口"));
              motors_->stopAll();
              sensors_->clearFilters();
              enterState(MS_SETTLE_BEFORE_REVERSE, nowMs);
            } else {
              // 偶数条沟结束于左围栏 -> 直接左转 90° 面向启动区
              Serial.println(F("[MISSION] 最后一条沟完成(左围栏) -> 准备左转入库"));
              enterState(MS_SETTLE_BEFORE_HOME, nowMs);
            }
            return;
          }
          Serial.print(F("[MISSION] 已跑完全部 "));
          Serial.print(totalLanes_);
          Serial.println(F(" 垄 -> 任务完成停机"));
          abort();
          return;
        }
        motors_->brakeAll();
        if (CROSS_BY_STRAFE && KEEP_HEADING_NO_UTURN && job_ != JOB_LANE_CHANGE) {
          Serial.print(F("[MISSION] 第 "));
          Serial.print(currentLane_);
          Serial.println(F(" 垄到端头 -> 电磁刹停并锁死航向准备向右平移跨垄（零转弯防撞墙）"));
          sensors_->clearFilters();
          enterState(MS_SETTLE_BEFORE_CROSS, nowMs);
        } else {
          Serial.print(F("[MISSION] 第 "));
          Serial.print(currentLane_);
          Serial.println(F(" 垄到端头 -> 准备弧线换垄"));
          enterState(MS_SETTLE_BEFORE_TURN1, nowMs);
        }
      }
      return;

#if !CHASSIS_SLIM_ACTIVE
    case MS_SETTLE_BEFORE_TURN1:
      motors_->stopAll();
      if ((nowMs - stateEnterMs_) >= params_.settleMs) {
        // 不掉头模式：无论在右端头还是左端头，车头均朝 -90°(+X)，统一右转 90° 到 180°(-Y) 直行跨垄
        bool turn1Left = (KEEP_HEADING_NO_UTURN && job_ != JOB_LANE_CHANGE) ? false : currentTurnLeft_;
        nominalHeadingDeg_ = ImuSerial::wrapAngleDeg(
            nominalHeadingDeg_ + (turn1Left ? 90.0f : -90.0f));
        startTurnStep(MS_TURN_1, nominalHeadingDeg_, turn1Left, +1, nowMs);
      }
      return;

    case MS_TURN_1:
      if (stepTurn(nowMs)) {
        motors_->stopAll();
        if (job_ == JOB_TURN_ONLY) {
          Serial.println(F("[MISSION] 单次 90° 转向完成"));
          abort();
          return;
        }
        sensors_->clearFilters();
        enterState(MS_SETTLE_BEFORE_CROSS, nowMs);
      }
      return;
#endif

    case MS_SETTLE_BEFORE_CROSS: {
      if ((nowMs - stateEnterMs_) < 60UL) {
        motors_->brakeAll();
      } else {
        motors_->stopAll();
      }
      const bool useStrafePre = CROSS_BY_STRAFE && KEEP_HEADING_NO_UTURN && job_ != JOB_LANE_CHANGE;
      // 仅在刚要平移前且尚未用满 2 块毛毯时，多稳停到 180ms 等右侧 OpenMV 拍满端头静止新帧，绝不误用沟内行进时的旧帧
      const uint32_t crossSettleMs =
          (useStrafePre && carpetCrossUsed_ < CARPET_MAX_TRIGGERS)
              ? max(static_cast<uint32_t>(params_.settleMs), 180UL)
              : static_cast<uint32_t>(params_.settleMs);
      if ((nowMs - stateEnterMs_) >= crossSettleMs && sensors_->allSampledOnce()) {
        motors_->stopAll();
        crossPhase_ = CROSS_SEEK_RIDGE;
        crossEdgeStreak_ = 0;
        crossLastInnerMs_ = 0;
        crossCenterStartMs_ = 0;
        const bool useStrafe = useStrafePre;
        crossTotalStartDistMm_ = (encoders_ != nullptr)
            ? (useStrafe ? encoders_->strafeDistanceMm() : encoders_->avgDistanceMm())
            : 0.0f;
        crossCenterStartDistMm_ = crossTotalStartDistMm_;
        bool startCarpet = false;
        if (useStrafe) {
          bool camOnline = false;
          const bool freshAtEnd =
              (openmv_ != nullptr) && openmv_->port3().carpet().received &&
              (openmv_->port3().carpet().rxMs >= stateEnterMs_ + 100UL);
          if (carpetCrossUsed_ < CARPET_MAX_TRIGGERS && freshAtEnd) {
            startCarpet = isRightCarpetDetected(nowMs, &camOnline);
          } else {
            isRightCarpetDetected(nowMs, &camOnline);
          }
          const bool isLastStrafe = (job_ == JOB_FULL_MATCH || job_ == JOB_SNAKE) &&
                                    (totalLanes_ > 0) && ((currentLane_ + 1) >= totalLanes_);
          const uint16_t lastExtraMm = isLastStrafe ? DEFAULT_LAST_STRAFE_EXTRA_MM : 0U;
          Serial.print(F("[MISSION] 开始向右平移跨垄 ["));
          Serial.print(startCarpet ? F("毛毯档-OpenMV")
                                   : (carpetCrossUsed_ >= CARPET_MAX_TRIGGERS
                                          ? F("平地档-已用满2毯")
                                          : (camOnline ? F("平地档-OpenMV") : F("平地档-无右相机兜底"))));
          Serial.print(F("]（外墙="));
          Serial.print(DEFAULT_STRAFE_WALL_MM);
          Serial.print(F("mm, 对中+"));
          Serial.print((startCarpet ? DEFAULT_STRAFE_CARPET_CENTER_MM : DEFAULT_STRAFE_CENTER_MM) + lastExtraMm);
          Serial.print(F("mm / 上限 "));
          Serial.print((startCarpet ? DEFAULT_STRAFE_CARPET_MAX_MM : DEFAULT_STRAFE_MAX_MM) + lastExtraMm);
          if (isLastStrafe) {
            Serial.print(F("mm [末次+1cm]"));
          } else {
            Serial.print(F("mm"));
          }
          Serial.println(F("）"));
        } else {
          Serial.print(F("[MISSION] 开始跨垄（内侧扫垄 + 编码器 "));
          Serial.print(params_.crossCenterMm);
          Serial.print(F("mm 对中 / "));
          Serial.print(params_.crossMaxDistMm);
          Serial.println(F("mm 兜底）"));
        }
        enterState(MS_CROSS_RIDGE, nowMs);
        strafeCarpetMode_ = startCarpet;
      }
      return;
    }

    case MS_CROSS_RIDGE: {
#if CHASSIS_SLIM_ACTIVE
      if (stepCrossStrafe(nowMs)) {
        if (strafeCarpetMode_ && carpetCrossUsed_ < 255) {
          carpetCrossUsed_++;
        }
        motors_->brakeAll();
        sensors_->clearFilters();
        enterState(MS_SETTLE_AFTER_TURN2, nowMs);
      }
      return;
#else
      const bool useStrafe = CROSS_BY_STRAFE && KEEP_HEADING_NO_UTURN && job_ != JOB_LANE_CHANGE;
      if (useStrafe ? stepCrossStrafe(nowMs) : stepCrossRidge(nowMs)) {
        if (useStrafe) {
          if (strafeCarpetMode_ && carpetCrossUsed_ < 255) {
            carpetCrossUsed_++;
          }
          motors_->brakeAll();
          sensors_->clearFilters();
          enterState(MS_SETTLE_AFTER_TURN2, nowMs);
        } else {
          motors_->stopAll();
          enterState(MS_SETTLE_BEFORE_TURN2, nowMs);
        }
      }
      return;
#endif
    }

#if !CHASSIS_SLIM_ACTIVE
    case MS_SETTLE_BEFORE_TURN2:
      motors_->stopAll();
      if ((nowMs - stateEnterMs_) >= params_.settleMs) {
        // 不掉头模式：跨垄结束车头朝 180°(-Y)，统一左转 90° 回到 -90°(+X)，保持车身朝向永不翻转
        bool turn2Left = (KEEP_HEADING_NO_UTURN && job_ != JOB_LANE_CHANGE) ? true : currentTurnLeft_;
        nominalHeadingDeg_ = ImuSerial::wrapAngleDeg(
            nominalHeadingDeg_ + (turn2Left ? 90.0f : -90.0f));
        startTurnStep(MS_TURN_2, nominalHeadingDeg_, turn2Left, +1, nowMs);
      }
      return;

    case MS_TURN_2:
      if (stepTurn(nowMs)) {
        motors_->stopAll();
        sensors_->clearFilters();
        enterState(MS_SETTLE_AFTER_TURN2, nowMs);
      }
      return;
#endif

    case MS_SETTLE_AFTER_TURN2:
      if ((nowMs - stateEnterMs_) < 60UL) {
        motors_->brakeAll();
      } else {
        motors_->stopAll();
      }
      if ((nowMs - stateEnterMs_) >= params_.settleMs && sensors_->allSampledOnce()) {
        motors_->stopAll();
        if (job_ == JOB_LANE_CHANGE) {
          Serial.println(F("[MISSION] 单次 U 形换垄完成"));
          abort();
          return;
        }
        if (job_ == JOB_STRAFE_TEST) {
          Serial.print(F("[STRAFE_TEST] 单次平移跨垄完成，编码器横向总距="));
          if (encoders_ != nullptr) {
            Serial.print(encoders_->strafeDistanceMm() - crossTotalStartDistMm_, 1);
          }
          Serial.println(F(" mm -> 已停稳"));
          abort();
          return;
        }
        currentLane_++;
        currentTurnLeft_ = !currentTurnLeft_;
        bool laneReverse = KEEP_HEADING_NO_UTURN && ((currentLane_ % 2) == 0);
        Serial.print(F("[MISSION] 进入第 "));
        Serial.print(currentLane_);
        Serial.print('/');
        Serial.print(totalLanes_);
        Serial.println(laneReverse ? F(" 垄（不掉头倒车过沟）") : F(" 垄（正向过沟）"));
        if (laneReverse) {
          if (imu_ != nullptr && imu_->isOnline(nowMs)) {
            tracker_->startReverseWithHeading(nominalHeadingDeg_);
          } else {
            tracker_->startReverse(nowMs);
          }
        } else {
          if (imu_ != nullptr && imu_->isOnline(nowMs)) {
            tracker_->startForwardWithHeading(nominalHeadingDeg_);
          } else {
            tracker_->startForward(nowMs);
          }
        }
        if (CROSS_BY_STRAFE && KEEP_HEADING_NO_UTURN && job_ != JOB_LANE_CHANGE &&
            currentLane_ < totalLanes_) {
          tracker_->setLeadStopOverrideMm(DEFAULT_STRAFE_END_STOP_MM);
        }
        enterState(MS_TRACK_LANE, nowMs);
      }
      return;

    // 阶段 4：1 号沟端头短停稳车 -> 沿 1 号沟笔直倒车至左围栏前停稳
    case MS_SETTLE_BEFORE_REVERSE:
      motors_->stopAll();
      if ((nowMs - stateEnterMs_) >= params_.settleMs && sensors_->allSampledOnce()) {
        if (imu_ != nullptr && imu_->isOnline(nowMs)) {
          tracker_->startReverseWithHeading(nominalHeadingDeg_);
        } else {
          tracker_->startReverse(nowMs);
        }
        enterState(MS_RETURN_REVERSE, nowMs);
      }
      return;

    case MS_RETURN_REVERSE:
      if (tracker_->hasReachedEnd()) {
        motors_->brakeAll();
        Serial.println(F("[MISSION] 倒车已对齐入口上方 -> 电磁刹停准备转向回库"));
        enterState(MS_SETTLE_BEFORE_HOME, nowMs);
      }
      return;

    case MS_SETTLE_BEFORE_HOME:
      if ((nowMs - stateEnterMs_) < 70UL) {
        motors_->brakeAll();
      } else {
        motors_->stopAll();
      }
      if ((nowMs - stateEnterMs_) >= max(static_cast<uint32_t>(params_.settleMs), 140UL)) {
        motors_->stopAll();
        // 不掉头模式下，无论奇偶沟停在左围栏前车头均朝 -90°(+X)，统一右转 90° 到 180°(-Y) 面向入口
        bool turnLeftToHome = KEEP_HEADING_NO_UTURN ? false : ((totalLanes_ % 2) == 0);
        int8_t arcSign = turnLeftToHome ? +1 : -1;
        nominalHeadingDeg_ = 180.0f;
        startTurnStep(MS_TURN_HOME, nominalHeadingDeg_, turnLeftToHome, arcSign, nowMs);
      }
      return;

    // 阶段 5：转向面向启动区 (-Y, 180°)
    case MS_TURN_HOME:
      if (stepTurn(nowMs)) {
        motors_->stopAll();
        sensors_->clearFilters();
        enterState(MS_SETTLE_BEFORE_PARK, nowMs);
      }
      return;

    case MS_SETTLE_BEFORE_PARK:
      motors_->stopAll();
      if ((nowMs - stateEnterMs_) >= params_.settleMs && sensors_->allSampledOnce()) {
        homeStartDistMm_ = (encoders_ != nullptr) ? encoders_->avgDistanceMm() : 0.0f;
        Serial.print(F("[MISSION] 驶入启动区，编码器目标里程: "));
        Serial.print(params_.homeDistMm);
        Serial.println(F(" mm"));
        enterState(MS_ENTER_START_ZONE, nowMs);
      }
      return;

    // 阶段 6：编码器闭环直行 650mm 完整停入启动区
    case MS_ENTER_START_ZONE:
      if (stepEnterStartZone(nowMs)) {
        motors_->stopAll();
        Serial.println(F("[MISSION] === 全程比赛闭环完成，已自主停稳在启动区！==="));
        abort();
      }
      return;

    default:
      return;
  }
}

#if !CHASSIS_SLIM_ACTIVE
bool MissionController::stepDriveDist(uint32_t nowMs) {
  const bool forward = (driveTargetMm_ > 0);
  const float targetAbs = fabs(static_cast<float>(driveTargetMm_));
  const float traveled = (encoders_ != nullptr) ? (encoders_->avgDistanceMm() - driveStartDistMm_) : 0.0f;
  const float progress = forward ? traveled : -traveled;

  if (progress >= targetAbs) {
    return true;
  }
  if ((nowMs - stateEnterMs_) >= 15000UL) {
    Serial.println(F("[WARN] 定距直行超时停机"));
    return true;
  }

  // 双帧防抖超声防撞保护
  const auto& lead = sensors_->get(forward ? US_FRONT : US_REAR);
  const uint16_t stopMm = forward ? tracker_->params().frontStopMm : tracker_->params().rearStopMm;
  if (lead.lastUpdateMs != lastFrontMs_) {
    lastFrontMs_ = lead.lastUpdateMs;
    if (lead.valid && lead.filteredMm <= stopMm) {
      frontStopStreak_++;
    } else {
      frontStopStreak_ = 0;
    }
  }
  if (frontStopStreak_ >= END_STOP_CONFIRM_COUNT) {
    Serial.println(F("[DRIVE] 触发超声防撞保护提前停机"));
    return true;
  }

  const auto& tp = tracker_->params();
  float rem = targetAbs - progress;
  int16_t spd = tp.basePwm;
  if (rem < 260.0f) {
    int32_t r = max(0L, static_cast<int32_t>(rem));
    spd = static_cast<int16_t>(
        tp.slowPwm + (static_cast<int32_t>(tp.basePwm - tp.slowPwm) * r) / 260L);
  }
  spd = rampSpeed(spd, nowMs);

  int16_t cmdFwd = forward ? spd : -spd;

  int16_t yawTurn = 0;
  if (imu_ != nullptr && imu_->isOnline(nowMs)) {
    float yawErr = ImuSerial::wrapAngleDeg(nominalHeadingDeg_ - imu_->yawDeg());
    yawTurn = -static_cast<int16_t>(tp.kpYawHold * yawErr);
    yawTurn = constrain(yawTurn, -tp.maxSteerPwm, tp.maxSteerPwm);
  }

  motors_->setTank(cmdFwd, yawTurn);
  return false;
}

bool MissionController::stepAlignStart(uint32_t nowMs) {
  if ((nowMs - stateEnterMs_) >= ALIGN_MAX_MS) {
    Serial.println(F("[ALIGN] 达到原地对中限时 -> 转入串级柔和出库"));
    return true;
  }
  if (!sensors_->allSampledOnce()) {
    motors_->stopAll();
    return false;
  }

  const auto& left = sensors_->get(US_LEFT);
  const auto& tp = tracker_->params();
  if (!left.valid || left.filteredMm > tp.sideWallMaxMm) {
    // 左侧无墙（开阔）则直接跳过横移，靠陀螺仪锁直出库
    return true;
  }

  // err > 0 表示车偏右（左距太大）需向左横移(strafe < 0)；err < 0 表示车偏左需向右横移(strafe > 0)
  int16_t err = static_cast<int16_t>(left.filteredMm) - static_cast<int16_t>(params_.exitOuterWallMm);
  if (abs(err) <= ALIGN_TOL_MM) {
    motors_->stopAll();
    if (alignInTolSinceMs_ == 0) {
      alignInTolSinceMs_ = nowMs;
    } else if ((nowMs - alignInTolSinceMs_) >= ALIGN_HOLD_MS) {
      Serial.print(F("[ALIGN] 发车前原地横移对中完成，L="));
      Serial.print(left.filteredMm);
      Serial.println(F(" mm -> 发车！"));
      return true;
    }
    return false;
  }

  alignInTolSinceMs_ = 0;
  int16_t mag = constrain(abs(err) * 3, ALIGN_STRAFE_MIN_PWM, ALIGN_STRAFE_MAX_PWM);
  int16_t strafe = (err > 0) ? -mag : mag;

  int16_t yawTurn = 0;
  if (imu_ != nullptr && imu_->isOnline(nowMs)) {
    float yawErr = ImuSerial::wrapAngleDeg(nominalHeadingDeg_ - imu_->yawDeg());
    yawTurn = constrain(-static_cast<int16_t>(tp.kpYawHold * yawErr), -35, 35);
  }

  motors_->setMecanum(0, strafe, yawTurn);
  return false;
}
#endif

bool MissionController::stepExitToTop(uint32_t nowMs) {
  const auto& front = sensors_->get(US_FRONT);
  const auto& left = sensors_->get(US_LEFT);
  const auto& tp = tracker_->params();

  // 顶围栏双帧防抖确认，避免 4.6m 直冲途中被单帧噪点误停
  if ((nowMs - stateEnterMs_) >= LANE_END_GUARD_MS && front.lastUpdateMs != lastFrontMs_) {
    lastFrontMs_ = front.lastUpdateMs;
    if (front.valid && front.filteredMm <= tp.frontStopMm) {
      frontStopStreak_++;
    } else {
      frontStopStreak_ = 0;
    }
  }
  if (frontStopStreak_ >= END_STOP_CONFIRM_COUNT) {
    Serial.print(F("[EXIT] 到达顶围栏，前超声="));
    Serial.print(front.filteredMm);
    Serial.println(F(" mm"));
    return true;
  }
  if ((nowMs - stateEnterMs_) >= params_.exitMaxMs) {
    Serial.println(F("[WARN] 直冲顶围栏超时 -> 切入下一阶段"));
    return true;
  }

  // 计算左墙横向偏差与平滑微分：err > 0 表示车偏右，需向左切回中线
  bool leftValid = left.valid && (left.filteredMm <= tp.sideWallMaxMm);
  int16_t err = 0;
  if (leftValid) {
    err = static_cast<int16_t>(left.filteredMm) - static_cast<int16_t>(params_.exitOuterWallMm);
    if (abs(err) <= tp.errDeadbandMm) {
      err = 0;
    }
    if (left.lastUpdateMs != wallLastUpdateMs_) {
      if (wallPrevErrValid_ && wallLastUpdateMs_ != 0 && left.lastUpdateMs > wallLastUpdateMs_) {
        float dtSec = static_cast<float>(left.lastUpdateMs - wallLastUpdateMs_) * 0.001f;
        if (dtSec >= 0.02f && dtSec <= 0.50f) {
          float rawD = static_cast<float>(err - wallPrevErrMm_) / dtSec;
          wallFilteredDErr_ = 0.5f * rawD + 0.5f * wallFilteredDErr_;
        }
      } else {
        wallFilteredDErr_ = 0.0f;
      }
      wallPrevErrMm_ = err;
      wallPrevErrValid_ = true;
      wallLastUpdateMs_ = left.lastUpdateMs;
    }
  } else {
    wallPrevErrValid_ = false;
    wallFilteredDErr_ = 0.0f;
  }

  const int16_t exitCruise = max(tp.basePwm, DEFAULT_FAST_L_PWM);
  const uint16_t exitSlowMm = max(tp.frontSlowMm, DEFAULT_FAST_L_SLOW_MM);
  int16_t speed = exitCruise;
  // 出库初段改用连续平滑降速（去掉 abs(err)>=28 的硬切阶跃，彻底消除起步一顿一顿）
  if (encoders_ != nullptr && leftValid) {
    float movedMm = encoders_->avgDistanceMm() - exitStartDistMm_;
    if (movedMm < static_cast<float>(EXIT_CALM_DIST_MM) && abs(err) > 25) {
      int16_t drop = constrain((abs(err) - 25) * 3, 0, max(0, exitCruise - EXIT_CALM_PWM));
      speed = min(speed, static_cast<int16_t>(exitCruise - drop));
    }
  }
  if (front.valid && front.filteredMm < exitSlowMm && exitSlowMm > tp.frontStopMm) {
    int32_t span = static_cast<int32_t>(exitSlowMm - tp.frontStopMm);
    int32_t rem = (front.filteredMm > tp.frontStopMm)
                      ? static_cast<int32_t>(front.filteredMm - tp.frontStopMm)
                      : 0;
    int16_t decelSpd = static_cast<int16_t>(
        tp.slowPwm + (static_cast<int32_t>(exitCruise - tp.slowPwm) * rem) / span);
    speed = min(speed, decelSpd);
  }
  speed = rampSpeed(speed, nowMs);

  // 融合控制：外环超声误差 -> ±5° 串级柔和目标切入角 + 轻度麦轮微横移辅助（杜绝猛打方向撞墙）
  const bool imuOnline = (imu_ != nullptr) && imu_->isOnline(nowMs);
  if (imuOnline) {
    float yawOff = 0.0f;
    int16_t strafe = 0;
    if (leftValid) {
      yawOff = constrain(
          CASCADE_KP_DEG_PER_MM * static_cast<float>(err) + CASCADE_KD_DEG_PER_MMS * wallFilteredDErr_,
          -CASCADE_MAX_YAW_DEG,
          CASCADE_MAX_YAW_DEG);
      strafe = constrain(
          -static_cast<int16_t>(DRIVE_STRAFE_KP * static_cast<float>(err)),
          -DRIVE_STRAFE_MAX_PWM,
          DRIVE_STRAFE_MAX_PWM);
    }
    float desiredYaw = ImuSerial::wrapAngleDeg(nominalHeadingDeg_ + yawOff);
    float yawErr = ImuSerial::wrapAngleDeg(desiredYaw - imu_->yawDeg());
    int16_t turnLim = min(tp.maxSteerPwm, static_cast<int16_t>((speed * 3) / 4));
    int16_t cmdTurn = constrain(
        -static_cast<int16_t>(tp.kpYawHold * yawErr), -turnLim, turnLim);
    motors_->setMecanum(speed, strafe, cmdTurn);
  } else {
    int16_t usTurn = 0;
    if (leftValid) {
      usTurn = -static_cast<int16_t>(tp.kp * static_cast<float>(err) + tp.kd * wallFilteredDErr_);
      usTurn = constrain(usTurn, -tp.maxSteerPwm, tp.maxSteerPwm);
    }
    motors_->setTank(speed, usTurn);
  }
  return false;
}

bool MissionController::stepEnterStartZone(uint32_t nowMs) {
  const auto& front = sensors_->get(US_FRONT);
  const auto& right = sensors_->get(US_RIGHT);
  const auto& tp = tracker_->params();

  if (front.lastUpdateMs != lastFrontMs_) {
    lastFrontMs_ = front.lastUpdateMs;
    if (front.valid && front.filteredMm <= tp.frontStopMm) {
      frontStopStreak_++;
    } else {
      frontStopStreak_ = 0;
    }
  }
  if (frontStopStreak_ >= END_STOP_CONFIRM_COUNT) {
    Serial.println(F("[HOME] 前方遇阻 -> 提前停机"));
    return true;
  }

  // 优先按编码器精确行驶 homeDistMm (650mm)，超时作为安全兜底
  if (encoders_ != nullptr) {
    float movedMm = encoders_->avgDistanceMm() - homeStartDistMm_;
    if (movedMm >= static_cast<float>(params_.homeDistMm)) {
      Serial.print(F("[HOME] 编码器走满入库距离: "));
      Serial.print(movedMm, 1);
      Serial.println(F(" mm"));
      return true;
    }
  }
  if ((nowMs - stateEnterMs_) >= params_.homeDriveMs) {
    Serial.println(F("[HOME] 达到最大入库时长 -> 停机"));
    return true;
  }

  // 面向 -Y 驶出入口时，右侧仍能短暂看到左外围栏 (X=0)，按独立 homeOuterWallMm 做串级柔和贴墙过门
  bool rightValid = right.valid && (right.filteredMm <= tp.sideWallMaxMm);
  int16_t err = 0;
  if (rightValid) {
    err = static_cast<int16_t>(right.filteredMm) - static_cast<int16_t>(params_.homeOuterWallMm);
    if (abs(err) <= tp.errDeadbandMm) {
      err = 0;
    }
    if (right.lastUpdateMs != wallLastUpdateMs_) {
      if (wallPrevErrValid_ && wallLastUpdateMs_ != 0 && right.lastUpdateMs > wallLastUpdateMs_) {
        float dtSec = static_cast<float>(right.lastUpdateMs - wallLastUpdateMs_) * 0.001f;
        if (dtSec >= 0.02f && dtSec <= 0.50f) {
          float rawD = static_cast<float>(err - wallPrevErrMm_) / dtSec;
          wallFilteredDErr_ = 0.5f * rawD + 0.5f * wallFilteredDErr_;
        }
      } else {
        wallFilteredDErr_ = 0.0f;
      }
      wallPrevErrMm_ = err;
      wallPrevErrValid_ = true;
      wallLastUpdateMs_ = right.lastUpdateMs;
    }
  } else {
    wallPrevErrValid_ = false;
    wallFilteredDErr_ = 0.0f;
  }

  // 入库末段 220mm 内线性减速并走平滑斜坡，入库停稳无急刹顿挫
  int16_t homeSpd = params_.crossPwm;
  if (encoders_ != nullptr) {
    float remMm = static_cast<float>(params_.homeDistMm) - (encoders_->avgDistanceMm() - homeStartDistMm_);
    if (remMm < 220.0f) {
      int32_t r = max(0L, static_cast<int32_t>(remMm));
      homeSpd = static_cast<int16_t>(
          tp.slowPwm + (static_cast<int32_t>(max(params_.crossPwm, tp.slowPwm) - tp.slowPwm) * r) / 220L);
    }
  }
  homeSpd = rampSpeed(homeSpd, nowMs);

  if (imu_ != nullptr && imu_->isOnline(nowMs)) {
    float yawOff = 0.0f;
    if (rightValid) {
      // err > 0 表示离右侧围栏太远，需顺时针向右贴回（yaw 减小）
      yawOff = constrain(
          -(CASCADE_KP_DEG_PER_MM * static_cast<float>(err) + CASCADE_KD_DEG_PER_MMS * wallFilteredDErr_),
          -CASCADE_MAX_YAW_DEG,
          CASCADE_MAX_YAW_DEG);
    }
    float desiredYaw = ImuSerial::wrapAngleDeg(nominalHeadingDeg_ + yawOff);
    float yawErr = ImuSerial::wrapAngleDeg(desiredYaw - imu_->yawDeg());
    int16_t cmdTurn = constrain(
        -static_cast<int16_t>(tp.kpYawHold * yawErr), -tp.maxSteerPwm, tp.maxSteerPwm);
    motors_->setTank(homeSpd, cmdTurn);
  } else {
    int16_t usTurn = 0;
    if (rightValid) {
      usTurn = constrain(
          static_cast<int16_t>(tp.kp * static_cast<float>(err) + tp.kd * wallFilteredDErr_),
          -tp.maxSteerPwm,
          tp.maxSteerPwm);
    }
    motors_->setTank(homeSpd, usTurn);
  }
  return false;
}

bool MissionController::stepTurn(uint32_t nowMs) {
  if ((nowMs - stateEnterMs_) >= params_.turnTimeoutMs) {
    Serial.println(F("[WARN] 转向超时 -> 强制结束本步"));
    motors_->stopAll();
    return true;
  }

  // 模式 A：IMU 角度 PD 闭环转向 + 到位主动电磁刹车（防惯性过冲）
  if (turnUseImu_ && imu_ != nullptr && imu_->isOnline(nowMs)) {
    float errDeg = ImuSerial::wrapAngleDeg(turnTargetYawDeg_ - imu_->yawDeg());
    if (fabs(errDeg) <= params_.turnTolDeg) {
      // 到位时使用 L298N 短接制动（brakeAll）立刻刹住旋转惯性，稳停确认后再释放为 stopAll
      motors_->brakeAll();
      if (turnInTolSinceMs_ == 0) {
        turnInTolSinceMs_ = nowMs;
      } else if ((nowMs - turnInTolSinceMs_) >= params_.turnHoldMs) {
        motors_->stopAll();
        return true;
      }
      return false;
    }

    turnInTolSinceMs_ = 0;
    // PD 转向控制：errDeg > 0 需左转(turnPwm < 0)，gyroZ > 0 为正在左转 -> +KD*gyroZ 提供提前阻尼减速
    float rawTurn = -errDeg * params_.turnKp + DEFAULT_TURN_KD * imu_->gyroZDegPerSec();
    int16_t turnPwm = static_cast<int16_t>(rawTurn);

    // 接近目标角最后 12° 内：若仍在快速旋转（|gyroZ| > 22 deg/s）且阻尼已拉低输出，则主动短刹消惯性；
    // 只有当车身基本慢下来（|gyroZ| <= 22 deg/s）仍未进容差时，才给最小起转 PWM 轻推对正，彻底防转过头
    const float gz = imu_->gyroZDegPerSec();
    if (fabs(errDeg) > 12.0f) {
      int16_t mag = constrain(abs(turnPwm), params_.turnMinPwm, params_.turnMaxPwm);
      turnPwm = (errDeg > 0.0f) ? -mag : mag;
    } else {
      bool movingTowardTarget = (errDeg > 0.0f && gz > 22.0f) || (errDeg < 0.0f && gz < -22.0f);
      if (movingTowardTarget && abs(turnPwm) < params_.turnMinPwm) {
        motors_->brakeAll();
        return false;
      }
      if (abs(turnPwm) < params_.turnMinPwm) {
        turnPwm = (errDeg > 0.0f) ? -params_.turnMinPwm : params_.turnMinPwm;
      } else {
        turnPwm = constrain(turnPwm, -params_.turnMaxPwm, params_.turnMaxPwm);
      }
    }

    // 接近目标角最后 12° 内撤销前/后弧线偏置，改为纯原地精准对正
    int16_t arcFwd = 0;
    if (turnArcSign_ != 0 && fabs(errDeg) > 12.0f) {
      arcFwd = static_cast<int16_t>(
          static_cast<float>(turnArcSign_) * params_.turnArcRatio * static_cast<float>(abs(turnPwm)));
    }

    motors_->setTank(arcFwd, turnPwm);
    return false;
  }

  // 模式 B：IMU 离线时的定时回退方案
  if ((nowMs - stateEnterMs_) >= params_.turnFallback90Ms) {
    motors_->stopAll();
    return true;
  }
  int16_t turnPwm = turnLeft_ ? -params_.turnMaxPwm : params_.turnMaxPwm;
  int16_t arcFwd = static_cast<int16_t>(
      static_cast<float>(turnArcSign_) * params_.turnArcRatio * static_cast<float>(params_.turnMaxPwm));
  motors_->setTank(arcFwd, turnPwm);
  return false;
}

bool MissionController::stepP1ShiftRight(uint32_t nowMs) {
  const uint32_t elapsed = nowMs - stateEnterMs_;
  const float shiftedMm =
      (encoders_ != nullptr) ? (encoders_->strafeDistanceMm() - crossTotalStartDistMm_) : 0.0f;
  const auto& left = sensors_->get(US_LEFT);
  const auto& tp = tracker_->params();

  if (left.valid && left.filteredMm >= DEFAULT_P1_SPIN_LEFT_MM && left.filteredMm <= tp.sideWallMaxMm) {
    Serial.print(F("[P1_SHIFT] 左距到位 L="));
    Serial.print(left.filteredMm);
    Serial.print(F("mm (右移 "));
    Serial.print(shiftedMm, 1);
    Serial.println(F("mm) -> 准备右转 90°"));
    return true;
  }
  if (shiftedMm >= static_cast<float>(DEFAULT_P1_SHIFT_MAX_MM)) {
    Serial.print(F("[P1_SHIFT] 达到右移上限 ("));
    Serial.print(shiftedMm, 1);
    Serial.println(F("mm) -> 准备右转 90°"));
    return true;
  }
  if (elapsed >= DEFAULT_P1_SHIFT_MAX_MS) {
    Serial.println(F("[P1_SHIFT] 右移超时 -> 准备右转 90°"));
    return true;
  }

  int16_t cmdTurn = 0;
  if (imu_ != nullptr && imu_->isOnline(nowMs)) {
    float yawErr = ImuSerial::wrapAngleDeg(nominalHeadingDeg_ - imu_->yawDeg());
    cmdTurn = constrain(-static_cast<int16_t>(tp.kpYawHold * yawErr), -35, 35);
  }
  motors_->setMecanum(0, DEFAULT_P1_SHIFT_PWM, cmdTurn);
  return false;
}

bool MissionController::stepCrossStrafe(uint32_t nowMs) {
  const uint32_t elapsed = nowMs - stateEnterMs_;

  // 安全保护 1：向右平移方向（US_RIGHT）接近下外围栏时立刻停住（仅末次 L6->L7 会触发，115mm 适配居中 ~100mm）
  const auto& rightUs = sensors_->get(US_RIGHT);
  if (rightUs.lastUpdateMs != lastFrontMs_) {
    lastFrontMs_ = rightUs.lastUpdateMs;
    if (rightUs.valid && rightUs.filteredMm <= DEFAULT_STRAFE_BOTTOM_STOP_MM) {
      frontStopStreak_++;
    } else {
      frontStopStreak_ = 0;
    }
  }
  if (frontStopStreak_ >= END_STOP_CONFIRM_COUNT) {
    Serial.print(F("[STRAFE_CROSS] 右侧接近下围栏 ("));
    Serial.print(rightUs.filteredMm);
    Serial.println(F(" mm) -> 结束平移跨垄"));
    return true;
  }

  const float totalStrafeMm =
      (encoders_ != nullptr) ? (encoders_->strafeDistanceMm() - crossTotalStartDistMm_) : 0.0f;

  // 毛毯模式判定：仅在未用满 2 块毛毯名额、且处于起步前 220mm 窗口内允许切毛毯档（绝不因后段提前看到“下下垄”毛毯干扰平地垄）
  bool carpetCamOnline = false;
  const bool camSeesCarpet = isRightCarpetDetected(nowMs, &carpetCamOnline);
  const bool canTriggerCarpet = (carpetCrossUsed_ < CARPET_MAX_TRIGGERS);
  if (canTriggerCarpet && !strafeCarpetMode_ && camSeesCarpet &&
      totalStrafeMm <= static_cast<float>(CARPET_DETECT_WINDOW_MM)) {
    strafeCarpetMode_ = true;
    Serial.print(F("[STRAFE_CROSS] 右侧 OpenMV 识别到第 "));
    Serial.print(carpetCrossUsed_ + 1);
    Serial.println(F("/2 块毛毯 -> 切换毛毯档(加力+755mm)"));
  }
  float measStrafeMmS = 999.0f;
  if (encoders_ != nullptr) {
    float rawStrafeMmS =
        (encoders_->speedMmPerSec(WHEEL_FL) - encoders_->speedMmPerSec(WHEEL_RL) -
         encoders_->speedMmPerSec(WHEEL_FR) + encoders_->speedMmPerSec(WHEEL_RR)) *
        0.25f;
    measStrafeMmS = (MECANUM_STRAFE_INVERT ? -rawStrafeMmS : rawStrafeMmS) * MECANUM_STRAFE_SCALE;
    if (canTriggerCarpet && !carpetCamOnline && !strafeCarpetMode_ && elapsed >= 260UL &&
        measStrafeMmS < 160.0f) {
      strafeCarpetMode_ = true;
      Serial.println(F("[STRAFE_CROSS] 右相机离线且检测到掉速卡毯 -> 自动切毛毯档(加力+755mm)"));
    }
  }
  const bool isLastStrafe = (job_ == JOB_FULL_MATCH || job_ == JOB_SNAKE) &&
                            (totalLanes_ > 0) && ((currentLane_ + 1) >= totalLanes_);
  const uint16_t lastExtraMm = isLastStrafe ? DEFAULT_LAST_STRAFE_EXTRA_MM : 0U;
  const uint16_t maxStrafeMm =
      (strafeCarpetMode_ ? DEFAULT_STRAFE_CARPET_MAX_MM : DEFAULT_STRAFE_MAX_MM) + lastExtraMm;

  // 安全保护 2：横向编码器总里程硬兜底（平地 690mm / 毛毯 755mm）
  if (encoders_ != nullptr) {
    if (totalStrafeMm >= static_cast<float>(maxStrafeMm)) {
      Serial.print(F("[STRAFE_CROSS] 达到横向编码器上限 ["));
      Serial.print(strafeCarpetMode_ ? F("毛毯") : F("平地"));
      Serial.print(F("] ("));
      Serial.print(totalStrafeMm, 1);
      Serial.println(F(" mm) -> 进新沟"));
      return true;
    }
  }

  // 安全保护 3：最大超时保护
  if (elapsed >= params_.crossMaxMs) {
    Serial.println(F("[WARN] 平移跨垄超时 -> 结束跨垄"));
    return true;
  }

  // 车身航向恒锁 -90°(朝右外围栏 +X)：
  //   右端头(奇数沟结束, !currentTurnLeft_): outer=US_FRONT(贴右外围栏), inner=US_REAR(扫田垄端面)
  //   左端头(偶数沟结束,  currentTurnLeft_): outer=US_REAR(贴左外围栏),  inner=US_FRONT(扫田垄端面)
  const bool atRightEnd = !currentTurnLeft_;
  const auto& outer = sensors_->get(atRightEnd ? US_FRONT : US_REAR);
  const auto& inner = sensors_->get(atRightEnd ? US_REAR : US_FRONT);
  const auto& tp = tracker_->params();

  // 1. 保持贴近端头外围栏（70mm，外侧保险杠留 ~47mm、内侧离垄尖留 ~63mm）+ 强 PD 航向锁直防歪头内切撞垄
  int16_t cmdFwd = 0;
  if (outer.valid && outer.filteredMm <= tp.sideWallMaxMm) {
    int16_t outErr = static_cast<int16_t>(outer.filteredMm) - static_cast<int16_t>(DEFAULT_STRAFE_WALL_MM);
    if (abs(outErr) > tp.errDeadbandMm) {
      // outErr > 0 表示车向内偏（朝田垄方向漂移），加强拉回外墙力度；outErr < 0 表示靠外墙略近，柔和退让防推向田垄
      int16_t rawFwd = (outErr > 0)
                           ? constrain(static_cast<int16_t>(1.4f * static_cast<float>(outErr)), 0, 55)
                           : constrain(static_cast<int16_t>(0.9f * static_cast<float>(outErr)), -30, 0);
      cmdFwd = atRightEnd ? rawFwd : -rawFwd;
    }
  }
  int16_t cmdTurn = 0;
  if (imu_ != nullptr && imu_->isOnline(nowMs)) {
    float yawErr = ImuSerial::wrapAngleDeg(nominalHeadingDeg_ - imu_->yawDeg());
    float rawTurn = -DEFAULT_STRAFE_YAW_KP * yawErr + DEFAULT_STRAFE_YAW_KD * imu_->gyroZDegPerSec();
    cmdTurn = constrain(static_cast<int16_t>(rawTurn), -65, 65);
  }
  const int16_t cruisePwm =
      strafeCarpetMode_ ? DEFAULT_STRAFE_CARPET_PWM : DEFAULT_STRAFE_CROSS_PWM;
  const int16_t minPwm =
      strafeCarpetMode_ ? DEFAULT_STRAFE_CARPET_MIN_PWM : tp.slowPwm;
  const int32_t decelSpanMm = strafeCarpetMode_ ? 140L : 180L;

  int16_t targetStrafePwm = cruisePwm;
  if (encoders_ != nullptr) {
    float remMm = static_cast<float>(maxStrafeMm) -
                  (encoders_->strafeDistanceMm() - crossTotalStartDistMm_);
    if (remMm < static_cast<float>(decelSpanMm)) {
      int32_t r = max(0L, static_cast<int32_t>(remMm));
      targetStrafePwm = static_cast<int16_t>(
          minPwm + (static_cast<int32_t>(cruisePwm - minPwm) * r) / decelSpanMm);
    }
    // 毛毯档遇阻增扭：起步 260ms 后若实测横向速度掉到 <160 mm/s，自动叠加 +35 PWM 冲过 5.5mm 地毯边
    if (strafeCarpetMode_ && elapsed >= 260UL && measStrafeMmS < 160.0f) {
      targetStrafePwm = static_cast<int16_t>(targetStrafePwm + DEFAULT_STRAFE_STALL_BOOST_PWM);
    }
  }
  int16_t strafeSpd = rampSpeed(targetStrafePwm, nowMs);
  motors_->setMecanum(cmdFwd, strafeSpd, cmdTurn);

  // 2. 内侧超声扫垄边沿状态机：SEEK_RIDGE -> PASS_RIDGE -> CENTER_ADVANCE
  if (crossPhase_ == CROSS_CENTER_ADVANCE) {
    if (encoders_ != nullptr) {
      const uint16_t centerTargetMm =
          (strafeCarpetMode_ ? DEFAULT_STRAFE_CARPET_CENTER_MM : DEFAULT_STRAFE_CENTER_MM) + lastExtraMm;
      float movedMm = encoders_->strafeDistanceMm() - crossCenterStartDistMm_;
      if (movedMm >= static_cast<float>(centerTargetMm)) {
        Serial.print(F("[STRAFE_CROSS] 过垄后横向对中完成 (+"));
        Serial.print(movedMm, 1);
        Serial.println(F(" mm) -> 直接进入下一垄"));
        return true;
      }
    }
    if ((nowMs - crossCenterStartMs_) >= params_.crossCenterMs) {
      Serial.println(F("[STRAFE_CROSS] 横向对中超时 -> 结束跨垄"));
      return true;
    }
    return false;
  }

  if (elapsed < params_.crossMinMs) {
    return false;
  }
  if (inner.lastUpdateMs == crossLastInnerMs_) {
    return false;
  }
  crossLastInnerMs_ = inner.lastUpdateMs;

  const bool seesRidge = inner.valid && (inner.filteredMm <= params_.crossRidgeMaxMm);
  const bool seesOpen = (!inner.valid) || (inner.filteredMm >= params_.crossOpenMinMm);

  if (crossPhase_ == CROSS_SEEK_RIDGE) {
    if (seesRidge) {
      crossEdgeStreak_++;
      if (crossEdgeStreak_ >= params_.crossDebounceCnt) {
        crossPhase_ = CROSS_PASS_RIDGE;
        crossEdgeStreak_ = 0;
        Serial.print(F("[STRAFE_CROSS] 扫到田垄端面 ("));
        Serial.print(inner.filteredMm);
        Serial.println(F(" mm)"));
      }
    } else {
      crossEdgeStreak_ = 0;
    }
  } else if (crossPhase_ == CROSS_PASS_RIDGE) {
    if (seesOpen) {
      crossEdgeStreak_++;
      if (!inner.valid || crossEdgeStreak_ >= params_.crossDebounceCnt) {
        crossPhase_ = CROSS_CENTER_ADVANCE;
        crossCenterStartMs_ = nowMs;
        crossCenterStartDistMm_ = (encoders_ != nullptr) ? encoders_->strafeDistanceMm() : 0.0f;
        Serial.println(F("[STRAFE_CROSS] 离开垄面到达新沟口 -> 启动横向编码器对中"));
      }
    } else {
      crossEdgeStreak_ = 0;
    }
  }
  return false;
}

#if !CHASSIS_SLIM_ACTIVE
bool MissionController::stepCrossRidge(uint32_t nowMs) {
  const uint32_t elapsed = nowMs - stateEnterMs_;

  // 安全保护 1：前方到上下边界围栏立刻双帧确认停住，绝不撞墙
  const auto& front = sensors_->get(US_FRONT);
  if (front.lastUpdateMs != lastFrontMs_) {
    lastFrontMs_ = front.lastUpdateMs;
    if (front.valid && front.filteredMm <= tracker_->params().frontStopMm) {
      frontStopStreak_++;
    } else {
      frontStopStreak_ = 0;
    }
  }
  if (frontStopStreak_ >= END_STOP_CONFIRM_COUNT) {
    Serial.print(F("[CROSS] 前方到边界围栏 ("));
    Serial.print(front.filteredMm);
    Serial.println(F(" mm) -> 结束跨垄"));
    return true;
  }

  // 安全保护 2：编码器跨垄总里程兜底（两沟中心距 700mm，防短垄漏扫冲过头）
  if (encoders_ != nullptr) {
    float totalCrossMm = encoders_->avgDistanceMm() - crossTotalStartDistMm_;
    if (totalCrossMm >= static_cast<float>(params_.crossMaxDistMm)) {
      Serial.print(F("[CROSS] 达到编码器最大跨垄兜底里程 ("));
      Serial.print(totalCrossMm, 1);
      Serial.println(F(" mm) -> 准备转入新沟"));
      return true;
    }
  }

  // 安全保护 3：最大跨垄时间上限
  if (elapsed >= params_.crossMaxMs) {
    Serial.println(F("[WARN] 跨垄超时 -> 结束跨垄"));
    return true;
  }

  // 确定外侧（贴外围栏 85mm）和内侧（扫田垄端面）超声探头
  const UltrasonicId outerId = currentTurnLeft_ ? US_RIGHT : US_LEFT;
  const UltrasonicId innerId = currentTurnLeft_ ? US_LEFT : US_RIGHT;
  const auto& outer = sensors_->get(outerId);
  const auto& inner = sensors_->get(innerId);

  // 1. 保持沿端头通道居中直行：串级 ±5° 外侧贴墙 (76mm) + 轻度麦轮微横移 + IMU 锁直
  const auto& tp = tracker_->params();
  bool outerValid = outer.valid && (outer.filteredMm <= tp.sideWallMaxMm);
  int16_t lateralErr = 0;  // 统一约定：>0 车偏右需向左修正，<0 车偏左需向右修正
  if (outerValid) {
    int16_t outerErr = static_cast<int16_t>(outer.filteredMm) - static_cast<int16_t>(params_.crossOuterWallMm);
    if (abs(outerErr) > tp.errDeadbandMm) {
      lateralErr = currentTurnLeft_ ? -outerErr : outerErr;
    }
  }

  int16_t crossSpd = rampSpeed(params_.crossPwm, nowMs);
  if (imu_ != nullptr && imu_->isOnline(nowMs)) {
    float yawOff = constrain(
        CASCADE_KP_DEG_PER_MM * static_cast<float>(lateralErr),
        -CASCADE_MAX_YAW_DEG,
        CASCADE_MAX_YAW_DEG);
    float desiredYaw = ImuSerial::wrapAngleDeg(nominalHeadingDeg_ + yawOff);
    float yawErr = ImuSerial::wrapAngleDeg(desiredYaw - imu_->yawDeg());
    int16_t cmdTurn = constrain(
        -static_cast<int16_t>(tp.kpYawHold * yawErr), -tp.maxSteerPwm, tp.maxSteerPwm);
    int16_t strafe = constrain(
        -static_cast<int16_t>(DRIVE_STRAFE_KP * static_cast<float>(lateralErr)),
        -DRIVE_STRAFE_MAX_PWM,
        DRIVE_STRAFE_MAX_PWM);
    motors_->setMecanum(crossSpd, strafe, cmdTurn);
  } else {
    int16_t usTurn = constrain(
        -static_cast<int16_t>(tp.kp * static_cast<float>(lateralErr)), -tp.maxSteerPwm, tp.maxSteerPwm);
    motors_->setTank(crossSpd, usTurn);
  }

  // 2. 内侧超声边沿状态机：SEEK_RIDGE(找垄) -> PASS_RIDGE(过垄) -> CENTER_ADVANCE(编码器走140mm对中)
  if (crossPhase_ == CROSS_CENTER_ADVANCE) {
    if (encoders_ != nullptr) {
      float movedMm = encoders_->avgDistanceMm() - crossCenterStartDistMm_;
      if (movedMm >= static_cast<float>(params_.crossCenterMm)) {
        Serial.print(F("[CROSS] 过垄后编码器对中完成 (+"));
        Serial.print(movedMm, 1);
        Serial.println(F(" mm) -> 准备弧线转入新沟"));
        return true;
      }
    }
    if ((nowMs - crossCenterStartMs_) >= params_.crossCenterMs) {
      Serial.println(F("[CROSS] 对中微进超时 -> 结束跨垄"));
      return true;
    }
    return false;
  }

  if (elapsed < params_.crossMinMs) {
    return false;
  }

  if (inner.lastUpdateMs == crossLastInnerMs_) {
    return false;
  }
  crossLastInnerMs_ = inner.lastUpdateMs;

  const bool seesRidge = inner.valid && (inner.filteredMm <= params_.crossRidgeMaxMm);
  const bool seesOpen = (!inner.valid) || (inner.filteredMm >= params_.crossOpenMinMm);

  if (crossPhase_ == CROSS_SEEK_RIDGE) {
    if (seesRidge) {
      crossEdgeStreak_++;
      if (crossEdgeStreak_ >= params_.crossDebounceCnt) {
        crossPhase_ = CROSS_PASS_RIDGE;
        crossEdgeStreak_ = 0;
        Serial.print(F("[CROSS] 扫到垄端面 ("));
        Serial.print(inner.filteredMm);
        Serial.println(F(" mm) -> 进入过垄阶段"));
      }
    } else {
      crossEdgeStreak_ = 0;
    }
  } else if (crossPhase_ == CROSS_PASS_RIDGE) {
    if (seesOpen) {
      // !inner.valid 在底层 UltrasonicArray 已连续 US_STALE_LIMIT(3) 帧确认开阔，不再重复等第 4 帧防抖
      if (!inner.valid) {
        crossEdgeStreak_ = params_.crossDebounceCnt;
      } else {
        crossEdgeStreak_++;
      }
      if (crossEdgeStreak_ >= params_.crossDebounceCnt) {
        crossPhase_ = CROSS_CENTER_ADVANCE;
        crossEdgeStreak_ = 0;
        crossCenterStartMs_ = nowMs;
        crossCenterStartDistMm_ = (encoders_ != nullptr) ? encoders_->avgDistanceMm() : 0.0f;
        Serial.print(F("[CROSS] 离开垄端面进入新沟口 -> 编码器微进 "));
        Serial.print(params_.crossCenterMm);
        Serial.println(F("mm 对中"));
      }
    } else {
      crossEdgeStreak_ = 0;
    }
  }

  return false;
}
#endif

const char* MissionController::stateName(MissionState s) {
  switch (s) {
    case MS_IDLE:                 return "IDLE";
    case MS_DRIVE_DIST:           return "DRIVE";
    case MS_LTEST_LEG1:           return "LT_LEG1";
    case MS_LTEST_PAUSE1:         return "LT_P1";
    case MS_LTEST_TURN:           return "LT_TURN";
    case MS_LTEST_PAUSE2:         return "LT_P2";
    case MS_LTEST_LEG2:           return "LT_LEG2";
    case MS_ALIGN_START:          return "ALIGN";
    case MS_EXIT_TO_TOP:          return "EXIT";
    case MS_SETTLE_BEFORE_ENTER:  return "PRE_EN";
    case MS_P1_SHIFT_RIGHT:       return "P1_SHF";
    case MS_SETTLE_BEFORE_TURN_ENTER: return "PRE_TN";
    case MS_TURN_ENTER_FIRST:     return "TURN_EN";
    case MS_SETTLE_AFTER_ENTER:   return "POST_EN";
    case MS_TRACK_LANE:           return "LANE";
    case MS_SETTLE_BEFORE_TURN1:  return "PRE_T1";
    case MS_TURN_1:               return "TURN1";
    case MS_SETTLE_BEFORE_CROSS:  return "PRE_CR";
    case MS_CROSS_RIDGE:          return "CROSS";
    case MS_SETTLE_BEFORE_TURN2:  return "PRE_T2";
    case MS_TURN_2:               return "TURN2";
    case MS_SETTLE_AFTER_TURN2:   return "POST_T2";
    case MS_SETTLE_BEFORE_REVERSE: return "PRE_REV";
    case MS_RETURN_REVERSE:       return "RET_REV";
    case MS_SETTLE_BEFORE_HOME:   return "PRE_HM";
    case MS_TURN_HOME:            return "TURN_HM";
    case MS_SETTLE_BEFORE_PARK:   return "PRE_PK";
    case MS_ENTER_START_ZONE:     return "PARK";
    default:                      return "?";
  }
}

const char* MissionController::crossPhaseName(CrossPhase p) {
  switch (p) {
    case CROSS_SEEK_RIDGE:     return "SEEK";
    case CROSS_PASS_RIDGE:     return "PASS";
    case CROSS_CENTER_ADVANCE: return "CENT";
    default:                   return "?";
  }
}
