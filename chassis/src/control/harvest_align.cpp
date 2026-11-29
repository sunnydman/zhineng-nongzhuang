// ============================================================================
// 【视觉疏果控制器实现】L2~L7 垄见青果刹停 -> 静止3帧均值 -> 微调对中 -> 击打复核
//   - 与 v1 (18:30 稳定版) 逻辑完全一致，仅拆出为独立模块方便维护。
// ============================================================================
#include "harvest_align.h"

#include <math.h>

static_assert(HARVEST_STRIKE_CYCLE_MS > SERVO_STRIKE_HOLD_MS,
              "Harvest cycle must include a retract interval after the servo timer");
static_assert(HARVEST_WORK_SERVO_CHANNEL < SERVO_COUNT, "Invalid harvest servo channel");

void HarvestAlignController::begin(MotorDriver* motors,
                                   UltrasonicArray* ultrasonics,
                                   EncoderArray* encoders,
                                   ImuSerial* imu,
                                   OpenMvManager* openmv,
                                   CorridorTracker* tracker,
                                   MissionController* mission,
                                   ServoController* servos) {
  motors_ = motors;
  ultrasonics_ = ultrasonics;
  encoders_ = encoders;
  imu_ = imu;
  openmv_ = openmv;
  tracker_ = tracker;
  mission_ = mission;
  servos_ = servos;
  reset();
}

const HarvestFrame& HarvestAlignController::activeFrame(uint32_t nowMs) const {
  const auto& f2 = openmv_->port2().harvest();
  const auto& f3 = openmv_->port3().harvest();
  const bool ok2 = f2.received && f2.stopMode && (nowMs - f2.rxMs <= HARVEST_FRAME_FRESH_MS);
  const bool ok3 = f3.received && f3.stopMode && (nowMs - f3.rxMs <= HARVEST_FRAME_FRESH_MS);
  if (HARVEST_CAMERA_PORT == 3) {
    return (ok3 || !ok2) ? f3 : f2;
  }
  return (ok2 || !ok3) ? f2 : f3;
}

bool HarvestAlignController::isCameraFresh(const HarvestFrame& frame, uint32_t nowMs) {
  return frame.received && frame.stopMode && (nowMs - frame.rxMs <= HARVEST_FRAME_FRESH_MS);
}

void HarvestAlignController::reset() {
  if (strikeChannel_ >= 0 && servos_ != nullptr) {
    servos_->retractAt(static_cast<uint8_t>(strikeChannel_), HARVEST_WORK_HOME_DEG);
    strikeChannel_ = -1;
  }
  state_ = HA_OFF;
  braking_ = false;
  backtracked_ = false;
  strikeCount_ = 0;
  steps_ = 0;
  hasSeq_ = false;
  confirmStreak_ = 0;
  clearStreak_ = 0;
  errSum_ = 0;
  confirmTarget_ = 'N';
  harvestLane_ = 0;
  cooldownActive_ = false;
  if (tracker_ != nullptr) {
    tracker_->setHarvestPause(false);
    tracker_->setHarvestSpeedCap(-1);
  }
}

void HarvestAlignController::enterPeek(uint32_t nowMs, bool brakeNow) {
  if (brakeNow) {
    motors_->brakeAll();
    braking_ = true;
    brakeMs_ = nowMs;
  } else {
    motors_->stopAll();
    braking_ = false;
  }
  state_ = HA_PEEK;
  stateMs_ = nowMs;
  hasSeq_ = false;
  confirmStreak_ = 0;
  clearStreak_ = 0;
  errSum_ = 0;
  confirmTarget_ = 'N';
}

void HarvestAlignController::resumeAfterHarvest(float odomMm, float cooldownMm) {
  if (strikeChannel_ >= 0) {
    strikeChannel_ = -1;
  }
  state_ = HA_OFF;
  braking_ = false;
  backtracked_ = false;
  strikeCount_ = 0;
  steps_ = 0;
  hasSeq_ = false;
  confirmStreak_ = 0;
  clearStreak_ = 0;
  errSum_ = 0;
  confirmTarget_ = 'N';
  cooldownActive_ = true;
  cooldownStartMm_ = odomMm;
  cooldownDistMm_ = cooldownMm;
  tracker_->setHarvestPause(false);
}

void HarvestAlignController::update(uint32_t nowMs) {
  if (!HARVEST_FULL_MATCH_ENABLED || !HARVEST_WORK_READY) {
    return;
  }
  if (motors_ == nullptr || ultrasonics_ == nullptr || encoders_ == nullptr ||
      imu_ == nullptr || openmv_ == nullptr || tracker_ == nullptr ||
      mission_ == nullptr || servos_ == nullptr) {
    return;
  }

  const bool inHarvestLane = (mission_->state() == MS_TRACK_LANE) &&
                             (mission_->currentLane() >= HARVEST_MATCH_FIRST_LANE);
  if (!inHarvestLane) {
    if (state_ != HA_OFF || harvestLane_ != 0) {
      reset();
    }
    return;
  }

  const float odom = encoders_->avgDistanceMm();
  const uint8_t lane = mission_->currentLane();
  if (lane != harvestLane_) {
    harvestLane_ = lane;
    laneStartMm_ = odom;
    cooldownActive_ = false;
    state_ = HA_OFF;
    braking_ = false;
    tracker_->setHarvestPause(false);
  }

  const auto& frame = activeFrame(nowMs);
  const bool camFresh = isCameraFresh(frame, nowMs);

  if (braking_ && (nowMs - brakeMs_) >= HARVEST_END_BRAKE_MS) {
    motors_->stopAll();
    braking_ = false;
  }

  if (state_ == HA_OFF) {
    if (!camFresh) {
      tracker_->setHarvestSpeedCap(-1);
      return;
    }
    if (cooldownActive_ && fabs(odom - cooldownStartMm_) >= cooldownDistMm_) {
      cooldownActive_ = false;
    }
    tracker_->setHarvestSpeedCap(
        (!cooldownActive_ && frame.nearFruit) ? HARVEST_MATCH_NEAR_PWM : HARVEST_MATCH_CRUISE_PWM);

    if (cooldownActive_) {
      return;
    }
    if (fabs(odom - laneStartMm_) < HARVEST_LANE_ENTRY_GUARD_MM) {
      return;
    }

    // 接近端头停机区时不再触发击打，防止停车微调撞端墙
    const bool isFwd = (tracker_->status().mode == MODE_TRACK_FWD);
    const auto& leadUs = ultrasonics_->get(isFwd ? US_FRONT : US_REAR);
    const uint16_t endGuardMm =
        (lane < mission_->totalLanes()
             ? DEFAULT_STRAFE_END_STOP_MM
             : (isFwd ? tracker_->params().frontStopMm : tracker_->params().rearStopMm)) +
        25U;
    if (leadUs.valid && leadUs.filteredMm <= endGuardMm) {
      return;
    }

    if (frame.hasErr) {
      yawDeg_ = imu_->isOnline(nowMs) ? imu_->yawDeg() : mission_->nominalHeadingDeg();
      useImu_ = imu_->isOnline(nowMs);
      laneForward_ = isFwd;
      backtracked_ = false;
      strikeCount_ = 0;
      originMm_ = odom;
      steps_ = 0;
      tracker_->setHarvestPause(true);
      Serial.print(F("[HV] L"));
      Serial.print(lane);
      Serial.print(F(" GREEN->STOP errPx="));
      Serial.println(frame.errPx);
      enterPeek(nowMs, true);
    }
    return;
  }

  if (state_ == HA_PEEK) {
    if (!camFresh || (nowMs - stateMs_) >= 2600UL) {
      Serial.println(F("[HV] PEEK skip -> resume"));
      resumeAfterHarvest(odom, HARVEST_FAIL_COOLDOWN_MM);
      return;
    }
    float maxSpd = 0.0f;
    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
      maxSpd = max(maxSpd, fabs(encoders_->speedMmPerSec(static_cast<WheelId>(i))));
    }
    if ((nowMs - stateMs_) < 280UL || maxSpd > HARVEST_STOPPED_WHEEL_MMS) {
      return;
    }

    // 若首停刹停略冲过视野边缘导致静止 750ms 仍未看到果，自动逆行进方向回拉 45mm 找回
    if (steps_ == 0 && !backtracked_ && confirmStreak_ == 0 &&
        (nowMs - stateMs_) >= 750UL) {
      const float backMm = laneForward_ ? -HARVEST_LOST_BACKTRACK_MM : HARVEST_LOST_BACKTRACK_MM;
      const auto& fUs = ultrasonics_->get(US_FRONT);
      const auto& bUs = ultrasonics_->get(US_REAR);
      const bool blocked =
          (backMm > 0.0f && fUs.valid && fUs.filteredMm <= tracker_->params().frontStopMm + 20U) ||
          (backMm < 0.0f && bUs.valid && bUs.filteredMm <= tracker_->params().rearStopMm + 20U);
      backtracked_ = true;
      if (!blocked) {
        Serial.print(F("[HV] Backtrack "));
        Serial.print(backMm, 0);
        Serial.println(F("mm"));
        nudgeStartMm_ = odom;
        nudgeTargetMm_ = backMm;
        state_ = HA_NUDGE;
        stateMs_ = nowMs;
        braking_ = false;
        return;
      }
    }

    if (hasSeq_ && frame.seq == lastSeq_) {
      return;
    }
    hasSeq_ = true;
    lastSeq_ = frame.seq;

    const bool confirmed = frame.nearFruit && frame.hasErr && (frame.target == 'H' || frame.target == 'L');
    if (!confirmed) {
      confirmStreak_ = 0;
      errSum_ = 0;
      confirmTarget_ = 'N';
      return;
    }
    if (confirmStreak_ == 0 || frame.target == confirmTarget_) {
      confirmTarget_ = frame.target;
      errSum_ += frame.errPx;
      ++confirmStreak_;
    } else {
      confirmTarget_ = frame.target;
      errSum_ = frame.errPx;
      confirmStreak_ = 1;
    }
    if (confirmStreak_ < HARVEST_ALIGN_CONFIRM_FRAMES) {
      return;
    }

    const int16_t avgErrPx = static_cast<int16_t>(errSum_ / HARVEST_ALIGN_CONFIRM_FRAMES);
    const bool centered = frame.aligned && (abs(avgErrPx) <= HARVEST_ALIGN_TOL_PX);
    if (centered) {
      const uint8_t strikeDeg =
          (confirmTarget_ == 'H') ? HARVEST_WORK_HIGH_DEG : HARVEST_WORK_LOW_DEG;
      ++strikeCount_;
      Serial.print(F("[HV] STRIKE #"));
      Serial.print(strikeCount_);
      Serial.print(' ');
      Serial.print(confirmTarget_);
      Serial.print(F(" avgErr="));
      Serial.print(avgErrPx);
      Serial.print(F(" deg="));
      Serial.println(strikeDeg);
      strikeChannel_ = HARVEST_WORK_SERVO_CHANNEL;
      servos_->triggerStrikeAt(HARVEST_WORK_SERVO_CHANNEL, strikeDeg, HARVEST_WORK_HOME_DEG, nowMs);
      state_ = HA_STRIKE;
      stateMs_ = nowMs;
      return;
    }

    if (steps_ >= HARVEST_ALIGN_MAX_STEPS ||
        fabs(odom - originMm_) >= HARVEST_ALIGN_MAX_RANGE_MM) {
      Serial.println(F("[HV] Max nudge -> resume"));
      resumeAfterHarvest(odom, HARVEST_FAIL_COOLDOWN_MM);
      return;
    }

    // 车身始终锁 -90°（左侧朝 +Y），正/倒车沟内 avgErrPx > 0 均对应前移 (+X)、< 0 对应后移 (-X)
    float stepMm = (static_cast<float>(avgErrPx) / 1.4f) * 0.70f;
    if (fabs(stepMm) < 6.0f) {
      stepMm = (avgErrPx > 0) ? 6.0f : -6.0f;
    }
    stepMm = constrain(stepMm, -75.0f, 75.0f);

    const auto& fUs = ultrasonics_->get(US_FRONT);
    const auto& bUs = ultrasonics_->get(US_REAR);
    if (stepMm > 0.0f && fUs.valid && fUs.filteredMm <= tracker_->params().frontStopMm + 20U) {
      resumeAfterHarvest(odom, HARVEST_FAIL_COOLDOWN_MM);
      return;
    }
    if (stepMm < 0.0f && bUs.valid && bUs.filteredMm <= tracker_->params().rearStopMm + 20U) {
      resumeAfterHarvest(odom, HARVEST_FAIL_COOLDOWN_MM);
      return;
    }

    ++steps_;
    Serial.print(F("[HV] NUDGE #"));
    Serial.print(steps_);
    Serial.print(F(" err="));
    Serial.print(avgErrPx);
    Serial.print(F(" -> "));
    Serial.print(stepMm, 1);
    Serial.println(F("mm"));
    nudgeStartMm_ = odom;
    nudgeTargetMm_ = stepMm;
    state_ = HA_NUDGE;
    stateMs_ = nowMs;
    braking_ = false;
    return;
  }

  if (state_ == HA_NUDGE) {
    const float moved = fabs(odom - nudgeStartMm_);
    const float stopAt = max(3.0f, fabs(nudgeTargetMm_) - 2.0f);
    if (moved >= stopAt || (nowMs - stateMs_) >= 1600UL) {
      enterPeek(nowMs, true);
      return;
    }
    const int16_t cmdFwd = (nudgeTargetMm_ >= 0.0f) ? HARVEST_NUDGE_PWM : -HARVEST_NUDGE_PWM;
    int16_t cmdTurn = 0;
    if (useImu_ && imu_->isOnline(nowMs)) {
      const float yawErr = ImuSerial::wrapAngleDeg(yawDeg_ - imu_->yawDeg());
      cmdTurn = constrain(-static_cast<int16_t>(tracker_->params().kpYawHold * yawErr), -20, 20);
    }
    motors_->setTank(cmdFwd, cmdTurn);
    return;
  }

  if (state_ == HA_STRIKE) {
    if ((nowMs - stateMs_) >= HARVEST_STRIKE_CYCLE_MS) {
      strikeChannel_ = -1;
      if (strikeCount_ < HARVEST_MAX_STRIKES_PER_TREE) {
        state_ = HA_VERIFY;
        stateMs_ = nowMs;
        hasSeq_ = false;
        clearStreak_ = 0;
        confirmStreak_ = 0;
        errSum_ = 0;
      } else {
        Serial.println(F("[HV] DONE(2) -> resume"));
        resumeAfterHarvest(odom, HARVEST_TREE_COOLDOWN_MM);
      }
    }
    return;
  }

  if (state_ == HA_VERIFY) {
    if (!camFresh || (nowMs - stateMs_) >= HARVEST_VERIFY_TIMEOUT_MS) {
      Serial.println(F("[HV] VERIFY ok -> resume"));
      resumeAfterHarvest(odom, HARVEST_TREE_COOLDOWN_MM);
      return;
    }
    if ((nowMs - stateMs_) < 250UL) {
      return;
    }
    if (hasSeq_ && frame.seq == lastSeq_) {
      return;
    }
    hasSeq_ = true;
    lastSeq_ = frame.seq;

    if (!frame.hasErr) {
      confirmStreak_ = 0;
      if (++clearStreak_ >= HARVEST_VERIFY_CLEAR_FRAMES) {
        Serial.println(F("[HV] CLEARED -> resume"));
        resumeAfterHarvest(odom, HARVEST_TREE_COOLDOWN_MM);
      }
    } else if (frame.target == 'H' || frame.target == 'L') {
      clearStreak_ = 0;
      if (++confirmStreak_ >= 2) {
        Serial.println(F("[HV] STILL GREEN -> re-align & strike #2"));
        originMm_ = odom;
        steps_ = 0;
        backtracked_ = true;
        enterPeek(nowMs, false);
      }
    }
  }
}
