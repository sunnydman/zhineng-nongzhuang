// ============================================================================
// 【文件作用】主程序入口（setup 初始化 + loop 总调度 + 串口调试命令行）
//   - 平时调参不用改这里，直接改 include/config.h；
//   - 负责上电倒计时自启、D2 实体急停/启动键、三路串口调度及电脑调试命令处理。
// ============================================================================
// 主程序入口（Arduino Mega 2560 + Pro Max V3.3 扩展板）
// 职责：
//   1. 按固定优先级调度各子系统：串口急停/指令 -> 按键检测 -> IMU解析 -> 超声轮询
//      -> 编码器测速 -> 垄沟循迹 -> 全程状态机 -> 四轮速度闭环 PID -> 状态灯/遥测
//   2. 提供完整的串口在线调试命令（单轮测试、定距直行、90度转弯、单次U弯、全程跑图、
//      在线调参 SET、掉电保存 SAVE）
// ============================================================================
#include <Arduino.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "encoder_array.h"
#include "harvest_config.h"
#include "imu_serial.h"
#include "mission.h"
#include "motor_driver.h"
#include "openmv_serial.h"
#include "servo_controller.h"
#include "tracker.h"
#include "ultrasonic_array.h"

#if CHASSIS_SLIM_ACTIVE
// ============================================================================
// 【精简比赛模式】只保留：最终 7 垄巡线（双超声居中 + 平地/毛毯平移）+ L2~L7 视觉击打
//   - 剔除所有台架测试/旧双边状态机/大段帮助与 EEPROM 调试指令，大幅缩减 Flash、烧录提速近一倍；
//   - 完整调试代码仍在下方 #else 分支，随时把 config.h 的 MATCH_SLIM_BUILD 改 0 即可切回。
// ============================================================================
static_assert(HARVEST_STRIKE_CYCLE_MS > SERVO_STRIKE_HOLD_MS,
              "Harvest cycle must include a retract interval after the servo timer");
static_assert(HARVEST_WORK_SERVO_CHANNEL < SERVO_COUNT, "Invalid harvest servo channel");

namespace {

MotorDriver gMotors;
UltrasonicArray gUltrasonics;
EncoderArray gEncoders;
ImuSerial gImu;
OpenMvManager gOpenMv;
CorridorTracker gTracker;
MissionController gMission;
ServoController gServos;

// 每棵树先停在果树中间静止观察(必要时前后±55mm扫看) -> 3帧均值确认 -> 编码器精微调到视觉中心(±12px) -> D35击打 -> 静止复核确认打落(未落自动补打1次)
enum HarvestAlignState : uint8_t { HA_OFF, HA_APPROACH, HA_PEEK, HA_NUDGE, HA_STRIKE, HA_VERIFY };
HarvestAlignState gAlignState = HA_OFF;
uint32_t gAlignStateMs = 0;
uint32_t gAlignBrakeMs = 0;
bool gAlignBraking = false;
bool gAlignLaneForward = true;
bool gAlignBacktracked = false;
bool gAlignSawGreen = false;
uint8_t gAlignScanStage = 0;  // 0=果树正中首看, 1=顺行+55mm扫看, 2=逆行-55mm扫看
uint8_t gAlignStrikeCount = 0;
float gAlignOriginMm = 0.0f;
float gApproachStartMm = 0.0f;
float gApproachTargetMm = 0.0f;
uint8_t gApproachNoNearStreak = 0;
float gAlignNudgeStartMm = 0.0f;
float gAlignNudgeTargetMm = 0.0f;
float gAlignYawDeg = 0.0f;
bool gAlignUseImu = false;
uint8_t gAlignSteps = 0;
uint16_t gAlignLastSeq = 0;
bool gAlignHasSeq = false;
uint8_t gAlignConfirmStreak = 0;
uint8_t gAlignClearStreak = 0;
int32_t gAlignErrSum = 0;
char gAlignConfirmTarget = 'N';
int8_t gHarvestStrikeChannel = -1;

uint8_t gMatchHarvestLane = 0;
uint8_t gLaneTreeStops = 0;
float gMatchLaneStartMm = 0.0f;
bool gCooldownActive = false;
float gCooldownStartMm = 0.0f;
float gCooldownDistMm = HARVEST_TREE_COOLDOWN_MM;
uint16_t gOffLastSeq = 0;
bool gOffHasSeq = false;
uint8_t gNearTreeStreak = 0;
uint8_t gClearTreeStreak = 0;

bool gStreamTelemetry = false;
uint32_t gLastTelemetryMs = 0;

bool gArmedCountdown = false;
uint32_t gLaunchAtMs = 0;
uint8_t gLaunchMode = AUTO_START_MODE;
uint8_t gLaunchLanes = AUTO_START_LANES;

bool gBtnLastRaw = HIGH;
bool gBtnStable = HIGH;
uint32_t gBtnLastChangeMs = 0;

constexpr size_t kCmdBufSize = 32;
char gCmdBuf[kCmdBufSize];
size_t gCmdLen = 0;

const HarvestFrame& harvestFrame(uint32_t nowMs) {
  const auto& f2 = gOpenMv.port2().harvest();
  const auto& f3 = gOpenMv.port3().harvest();
  const bool ok2 = f2.received && f2.stopMode && (nowMs - f2.rxMs <= HARVEST_FRAME_FRESH_MS);
  const bool ok3 = f3.received && f3.stopMode && (nowMs - f3.rxMs <= HARVEST_FRAME_FRESH_MS);
  if (HARVEST_CAMERA_PORT == 3) {
    return (ok3 || !ok2) ? f3 : f2;
  }
  return (ok2 || !ok3) ? f2 : f3;
}

bool stopCameraFresh(const HarvestFrame& frame, uint32_t nowMs) {
  return frame.received && frame.stopMode && (nowMs - frame.rxMs <= HARVEST_FRAME_FRESH_MS);
}

void resetHarvestState() {
  if (gHarvestStrikeChannel >= 0) {
    gServos.retractAt(static_cast<uint8_t>(gHarvestStrikeChannel), HARVEST_WORK_HOME_DEG);
    gHarvestStrikeChannel = -1;
  }
  gAlignState = HA_OFF;
  gAlignBraking = false;
  gAlignBacktracked = false;
  gAlignSawGreen = false;
  gAlignScanStage = 0;
  gAlignStrikeCount = 0;
  gAlignSteps = 0;
  gAlignHasSeq = false;
  gAlignConfirmStreak = 0;
  gAlignClearStreak = 0;
  gAlignErrSum = 0;
  gAlignConfirmTarget = 'N';
  gApproachNoNearStreak = 0;
  gMatchHarvestLane = 0;
  gLaneTreeStops = 0;
  gCooldownActive = false;
  gOffHasSeq = false;
  gNearTreeStreak = 0;
  gClearTreeStreak = 0;
  gTracker.setHarvestPause(false);
  gTracker.setHarvestSpeedCap(-1);
}

void cancelAll() {
  gArmedCountdown = false;
  gMission.abort();
  gServos.stopTest();
  resetHarvestState();
}

void armFullMatch(uint8_t lanes, uint16_t delayMs, uint32_t nowMs) {
  cancelAll();
  gLaunchMode = 2;
  gLaunchLanes = lanes;
  if (delayMs == 0) {
    gMission.startFullMatch(gLaunchLanes, nowMs);
  } else {
    gArmedCountdown = true;
    gLaunchAtMs = nowMs + delayMs;
    Serial.print(F("[ARM] 7-lane match in "));
    Serial.print(delayMs);
    Serial.println(F("ms"));
  }
}

void enterAlignPeek(uint32_t nowMs, bool brakeNow) {
  if (brakeNow) {
    gMotors.brakeAll();
    gAlignBraking = true;
    gAlignBrakeMs = nowMs;
  } else {
    gMotors.stopAll();
    gAlignBraking = false;
  }
  gAlignState = HA_PEEK;
  gAlignStateMs = nowMs;
  gAlignHasSeq = false;
  gAlignConfirmStreak = 0;
  gAlignClearStreak = 0;
  gAlignErrSum = 0;
  gAlignConfirmTarget = 'N';
}

void resumeAfterHarvest(float odomMm, float cooldownMm) {
  if (gHarvestStrikeChannel >= 0) {
    gHarvestStrikeChannel = -1;
  }
  gAlignState = HA_OFF;
  gAlignBraking = false;
  gAlignBacktracked = false;
  gAlignSawGreen = false;
  gAlignScanStage = 0;
  gAlignStrikeCount = 0;
  gAlignSteps = 0;
  gAlignHasSeq = false;
  gAlignConfirmStreak = 0;
  gAlignClearStreak = 0;
  gAlignErrSum = 0;
  gAlignConfirmTarget = 'N';
  gApproachNoNearStreak = 0;
  gCooldownActive = true;
  gCooldownStartMm = odomMm;
  gCooldownDistMm = cooldownMm;
  gOffHasSeq = false;
  gNearTreeStreak = 0;
  gClearTreeStreak = 0;
  gTracker.setHarvestPause(false);
}

void startTreeStopAtCurrentPos(uint8_t lane, bool isFwd, float odom, uint32_t nowMs, const __FlashStringHelper* reason) {
  gAlignYawDeg = gImu.isOnline(nowMs) ? gImu.yawDeg() : gMission.nominalHeadingDeg();
  gAlignUseImu = gImu.isOnline(nowMs);
  gAlignLaneForward = isFwd;
  gAlignBacktracked = false;
  gAlignSawGreen = false;
  gAlignScanStage = 0;
  gAlignStrikeCount = 0;
  gAlignOriginMm = odom;
  gAlignSteps = 0;
  ++gLaneTreeStops;
  gTracker.setHarvestPause(true);
  Serial.print(F("[HV] L"));
  Serial.print(lane);
  Serial.print(F(" Tree#"));
  Serial.print(gLaneTreeStops);
  Serial.print(' ');
  Serial.println(reason);
  enterAlignPeek(nowMs, true);
}

void updateMatchHarvest(uint32_t nowMs) {
  if (!HARVEST_FULL_MATCH_ENABLED || !HARVEST_WORK_READY) {
    return;
  }

  const bool inHarvestLane = (gMission.state() == MS_TRACK_LANE) &&
                             (gMission.currentLane() >= HARVEST_MATCH_FIRST_LANE);
  if (!inHarvestLane) {
    if (gAlignState != HA_OFF || gMatchHarvestLane != 0) {
      resetHarvestState();
    }
    return;
  }

  const float odom = gEncoders.avgDistanceMm();
  const uint8_t lane = gMission.currentLane();
  if (lane != gMatchHarvestLane) {
    gMatchHarvestLane = lane;
    gLaneTreeStops = 0;
    gMatchLaneStartMm = odom;
    gCooldownActive = false;
    gOffHasSeq = false;
    gNearTreeStreak = 0;
    gClearTreeStreak = 0;
    gAlignState = HA_OFF;
    gAlignBraking = false;
    gTracker.setHarvestPause(false);
  }

  const auto& frame = harvestFrame(nowMs);
  const bool camFresh = stopCameraFresh(frame, nowMs);
  const bool isFwd = (gTracker.status().mode == MODE_TRACK_FWD);
  const auto& leadUs = gUltrasonics.get(isFwd ? US_FRONT : US_REAR);
  const uint16_t endStopMm =
      (lane < gMission.totalLanes())
          ? DEFAULT_STRAFE_END_STOP_MM
          : (isFwd ? gTracker.params().frontStopMm : gTracker.params().rearStopMm);
  const uint16_t endGuardMm = endStopMm + 25U;

  if (gAlignBraking && (nowMs - gAlignBrakeMs) >= HARVEST_END_BRAKE_MS) {
    gMotors.stopAll();
    gAlignBraking = false;
  }

  if (gAlignState == HA_OFF) {
    if (!camFresh) {
      gTracker.setHarvestSpeedCap(-1);
      return;
    }

    const bool newFrame = !gOffHasSeq || (frame.seq != gOffLastSeq);
    if (newFrame) {
      gOffHasSeq = true;
      gOffLastSeq = frame.seq;
      if (frame.nearFruit) {
        if (gNearTreeStreak < 255) ++gNearTreeStreak;
        gClearTreeStreak = 0;
      } else {
        gNearTreeStreak = 0;
        if (gClearTreeStreak < 255) ++gClearTreeStreak;
      }
    }

    if (gCooldownActive) {
      const float cdMoved = fabs(odom - gCooldownStartMm);
      const bool clearedTree = (cdMoved >= gCooldownDistMm) &&
                               (gClearTreeStreak >= HARVEST_COOLDOWN_CLEAR_FRAMES);
      if (clearedTree || cdMoved >= HARVEST_COOLDOWN_FORCE_CLEAR_MM) {
        gCooldownActive = false;
        gNearTreeStreak = frame.nearFruit ? 1 : 0;
      }
    }

    gTracker.setHarvestSpeedCap(
        (!gCooldownActive && frame.nearFruit) ? HARVEST_MATCH_NEAR_PWM : HARVEST_MATCH_CRUISE_PWM);

    if (gCooldownActive) {
      return;
    }
    if (fabs(odom - gMatchLaneStartMm) < HARVEST_LANE_ENTRY_GUARD_MM) {
      return;
    }
    if (leadUs.valid && leadUs.filteredMm <= endGuardMm) {
      return;
    }

    // 情况 1：青果已逼近画面中线，直接电磁刹停进入静止观察+微调
    if (frame.hasErr && abs(frame.errPx) <= 40) {
      startTreeStopAtCurrentPos(lane, isFwd, odom, nowMs, F("GREEN_CENTER->STOP"));
      return;
    }

    // 情况 2：连续 2 帧新包看到果树或果实(nearFruit=1)，先慢速滑入果树正中停稳再看，绝不漏树
    if (gNearTreeStreak >= HARVEST_TREE_TRIGGER_FRAMES) {
      gApproachStartMm = odom;
      gApproachTargetMm = isFwd ? HARVEST_TREE_ADVANCE_FWD_MM : HARVEST_TREE_ADVANCE_REV_MM;
      gApproachNoNearStreak = 0;
      gAlignHasSeq = true;
      gAlignLastSeq = frame.seq;
      gAlignState = HA_APPROACH;
      gAlignStateMs = nowMs;
      gTracker.setHarvestSpeedCap(HARVEST_MATCH_NEAR_PWM);
      Serial.print(F("[HV] L"));
      Serial.print(lane);
      Serial.print(F(" TREE->APPROACH "));
      Serial.print(gApproachTargetMm, 0);
      Serial.println(F("mm"));
    }
    return;
  }

  if (gAlignState == HA_APPROACH) {
    if (!camFresh || (nowMs - gAlignStateMs) >= 2500UL) {
      gAlignState = HA_OFF;
      gNearTreeStreak = 0;
      return;
    }
    gTracker.setHarvestSpeedCap(HARVEST_MATCH_NEAR_PWM);

    const float moved = fabs(odom - gApproachStartMm);
    const bool newFrame = !gAlignHasSeq || (frame.seq != gAlignLastSeq);
    if (newFrame) {
      gAlignHasSeq = true;
      gAlignLastSeq = frame.seq;
      if (frame.nearFruit) {
        gApproachNoNearStreak = 0;
      } else if (gApproachNoNearStreak < 255) {
        ++gApproachNoNearStreak;
      }
    }

    // 若快撞端墙，直接退回让巡线正常端头停机
    if (leadUs.valid && leadUs.filteredMm <= endStopMm + 12U) {
      gAlignState = HA_OFF;
      gNearTreeStreak = 0;
      return;
    }

    // 刚滑行不到 45mm 就连续 3 帧丢失树影且无青果 -> 判定偶发杂波，不停车继续巡航
    if (moved < 45.0f && !frame.hasErr && gApproachNoNearStreak >= 3) {
      gAlignState = HA_OFF;
      gNearTreeStreak = 0;
      return;
    }

    // 滑行中青果已到中线附近 -> 提前刹停，绝不冲过头
    const bool greenReachedCenter =
        frame.hasErr && ((isFwd && frame.errPx <= 20) || (!isFwd && frame.errPx >= -20));
    if (greenReachedCenter) {
      startTreeStopAtCurrentPos(lane, isFwd, odom, nowMs, F("APPROACH->GREEN_STOP"));
      return;
    }

    // 到达果树中间（或靠近端头保护线 / 窄树已过半）-> 电磁刹停静止看树
    if (moved >= gApproachTargetMm ||
        (leadUs.valid && leadUs.filteredMm <= endGuardMm) ||
        (moved >= 45.0f && gApproachNoNearStreak >= 3)) {
      startTreeStopAtCurrentPos(lane, isFwd, odom, nowMs, F("MID_TREE->STOP"));
      return;
    }
    return;
  }

  if (gAlignState == HA_PEEK) {
    if (!camFresh || (nowMs - gAlignStateMs) >= 2600UL) {
      Serial.println(F("[HV] PEEK skip -> resume"));
      resumeAfterHarvest(odom, HARVEST_FAIL_COOLDOWN_MM);
      return;
    }
    float maxSpd = 0.0f;
    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
      maxSpd = max(maxSpd, fabs(gEncoders.speedMmPerSec(static_cast<WheelId>(i))));
    }
    if ((nowMs - gAlignStateMs) < 280UL || maxSpd > HARVEST_STOPPED_WHEEL_MMS) {
      return;
    }

    // 静止扫看策略：
    //   A) 尚未见过青果：正中看 650ms -> 无果则顺行进微移 +55mm 看 550ms -> 仍无则逆回 -110mm(正中后 55mm) 看 550ms -> 仍无即确认全黄/空树放行
    //   B) 之前已见过青果但微调后丢失：回拉 45mm 找回
    const uint32_t waitMs = nowMs - gAlignStateMs;
    if (gAlignConfirmStreak == 0) {
      const float travelSign = gAlignLaneForward ? 1.0f : -1.0f;
      const auto& fUs = gUltrasonics.get(US_FRONT);
      const auto& bUs = gUltrasonics.get(US_REAR);
      auto canMoveMm = [&](float deltaMm) -> bool {
        if (deltaMm > 0.0f && fUs.valid && fUs.filteredMm <= gTracker.params().frontStopMm + 20U) {
          return false;
        }
        if (deltaMm < 0.0f && bUs.valid && bUs.filteredMm <= gTracker.params().rearStopMm + 20U) {
          return false;
        }
        return fabs((odom + deltaMm) - gAlignOriginMm) <= HARVEST_ALIGN_MAX_RANGE_MM;
      };

      if (!gAlignSawGreen && gAlignSteps == 0) {
        const uint32_t stageWait =
            (gAlignScanStage == 0) ? HARVEST_PEEK_CENTER_WAIT_MS : HARVEST_PEEK_SIDE_WAIT_MS;
        if (waitMs >= stageWait) {
          if (gAlignScanStage == 0) {
            const float stepFwd = HARVEST_PEEK_SCAN_STEP_MM * travelSign;
            const float stepBack = -HARVEST_PEEK_SCAN_STEP_MM * travelSign;
            if (canMoveMm(stepFwd)) {
              gAlignScanStage = 1;
              Serial.print(F("[HV] Scan +"));
              Serial.print(HARVEST_PEEK_SCAN_STEP_MM, 0);
              Serial.println(F("mm"));
              gAlignNudgeStartMm = odom;
              gAlignNudgeTargetMm = stepFwd;
              gAlignState = HA_NUDGE;
              gAlignStateMs = nowMs;
              gAlignBraking = false;
              return;
            } else if (canMoveMm(stepBack)) {
              gAlignScanStage = 2;
              Serial.print(F("[HV] Scan -"));
              Serial.print(HARVEST_PEEK_SCAN_STEP_MM, 0);
              Serial.println(F("mm"));
              gAlignNudgeStartMm = odom;
              gAlignNudgeTargetMm = stepBack;
              gAlignState = HA_NUDGE;
              gAlignStateMs = nowMs;
              gAlignBraking = false;
              return;
            } else {
              Serial.println(F("[HV] No green (wall) -> resume"));
              resumeAfterHarvest(odom, HARVEST_FAIL_COOLDOWN_MM);
              return;
            }
          } else if (gAlignScanStage == 1) {
            const float stepBack2 = -2.0f * HARVEST_PEEK_SCAN_STEP_MM * travelSign;
            if (canMoveMm(stepBack2)) {
              gAlignScanStage = 2;
              Serial.print(F("[HV] Scan -"));
              Serial.print(2.0f * HARVEST_PEEK_SCAN_STEP_MM, 0);
              Serial.println(F("mm"));
              gAlignNudgeStartMm = odom;
              gAlignNudgeTargetMm = stepBack2;
              gAlignState = HA_NUDGE;
              gAlignStateMs = nowMs;
              gAlignBraking = false;
              return;
            }
            Serial.println(F("[HV] No green on tree -> resume"));
            resumeAfterHarvest(odom, HARVEST_FAIL_COOLDOWN_MM);
            return;
          } else {
            Serial.println(F("[HV] No green on tree -> resume"));
            resumeAfterHarvest(odom, HARVEST_FAIL_COOLDOWN_MM);
            return;
          }
        }
      } else if (!gAlignBacktracked && waitMs >= 750UL) {
        const float backMm = -HARVEST_LOST_BACKTRACK_MM * travelSign;
        gAlignBacktracked = true;
        if (canMoveMm(backMm)) {
          Serial.print(F("[HV] Backtrack "));
          Serial.print(backMm, 0);
          Serial.println(F("mm"));
          gAlignNudgeStartMm = odom;
          gAlignNudgeTargetMm = backMm;
          gAlignState = HA_NUDGE;
          gAlignStateMs = nowMs;
          gAlignBraking = false;
          return;
        }
      }
    }

    if (gAlignHasSeq && frame.seq == gAlignLastSeq) {
      return;
    }
    gAlignHasSeq = true;
    gAlignLastSeq = frame.seq;

    const bool confirmed = frame.nearFruit && frame.hasErr && (frame.target == 'H' || frame.target == 'L');
    if (!confirmed) {
      gAlignConfirmStreak = 0;
      gAlignErrSum = 0;
      gAlignConfirmTarget = 'N';
      return;
    }
    gAlignSawGreen = true;
    if (gAlignConfirmStreak == 0 || frame.target == gAlignConfirmTarget) {
      gAlignConfirmTarget = frame.target;
      gAlignErrSum += frame.errPx;
      ++gAlignConfirmStreak;
    } else {
      gAlignConfirmTarget = frame.target;
      gAlignErrSum = frame.errPx;
      gAlignConfirmStreak = 1;
    }
    if (gAlignConfirmStreak < HARVEST_ALIGN_CONFIRM_FRAMES) {
      return;
    }

    const int16_t avgErrPx = static_cast<int16_t>(gAlignErrSum / HARVEST_ALIGN_CONFIRM_FRAMES);
    const bool centered = frame.aligned && (abs(avgErrPx) <= HARVEST_ALIGN_TOL_PX);
    if (centered) {
      const uint8_t strikeDeg =
          (gAlignConfirmTarget == 'H') ? HARVEST_WORK_HIGH_DEG : HARVEST_WORK_LOW_DEG;
      ++gAlignStrikeCount;
      Serial.print(F("[HV] STRIKE #"));
      Serial.print(gAlignStrikeCount);
      Serial.print(' ');
      Serial.print(gAlignConfirmTarget);
      Serial.print(F(" avgErr="));
      Serial.print(avgErrPx);
      Serial.print(F(" deg="));
      Serial.println(strikeDeg);
      gHarvestStrikeChannel = HARVEST_WORK_SERVO_CHANNEL;
      gServos.triggerStrikeAt(HARVEST_WORK_SERVO_CHANNEL, strikeDeg, HARVEST_WORK_HOME_DEG, nowMs);
      gAlignState = HA_STRIKE;
      gAlignStateMs = nowMs;
      return;
    }

    if (gAlignSteps >= HARVEST_ALIGN_MAX_STEPS ||
        fabs(odom - gAlignOriginMm) >= HARVEST_ALIGN_MAX_RANGE_MM) {
      Serial.println(F("[HV] Max nudge -> resume"));
      resumeAfterHarvest(odom, HARVEST_FAIL_COOLDOWN_MM);
      return;
    }

    // 车身始终锁 -90°（左侧朝 +Y），正/倒车沟内 avgErrPx > 0 均对应前移 (+X)、< 0 对应后移 (-X)
    // 取 0.70 阻尼系数避免来回过冲，精步收敛到 ±12px 视觉中心
    float stepMm = (static_cast<float>(avgErrPx) / 1.4f) * 0.70f;
    if (fabs(stepMm) < 6.0f) {
      stepMm = (avgErrPx > 0) ? 6.0f : -6.0f;
    }
    stepMm = constrain(stepMm, -75.0f, 75.0f);

    const auto& fUs = gUltrasonics.get(US_FRONT);
    const auto& bUs = gUltrasonics.get(US_REAR);
    if (stepMm > 0.0f && fUs.valid && fUs.filteredMm <= gTracker.params().frontStopMm + 20U) {
      resumeAfterHarvest(odom, HARVEST_FAIL_COOLDOWN_MM);
      return;
    }
    if (stepMm < 0.0f && bUs.valid && bUs.filteredMm <= gTracker.params().rearStopMm + 20U) {
      resumeAfterHarvest(odom, HARVEST_FAIL_COOLDOWN_MM);
      return;
    }

    ++gAlignSteps;
    Serial.print(F("[HV] NUDGE #"));
    Serial.print(gAlignSteps);
    Serial.print(F(" err="));
    Serial.print(avgErrPx);
    Serial.print(F(" -> "));
    Serial.print(stepMm, 1);
    Serial.println(F("mm"));
    gAlignNudgeStartMm = odom;
    gAlignNudgeTargetMm = stepMm;
    gAlignState = HA_NUDGE;
    gAlignStateMs = nowMs;
    gAlignBraking = false;
    return;
  }

  if (gAlignState == HA_NUDGE) {
    const float moved = fabs(odom - gAlignNudgeStartMm);
    const float stopAt = max(3.0f, fabs(gAlignNudgeTargetMm) - 2.0f);
    if (moved >= stopAt || (nowMs - gAlignStateMs) >= 1600UL) {
      enterAlignPeek(nowMs, true);
      return;
    }
    const int16_t cmdFwd = (gAlignNudgeTargetMm >= 0.0f) ? HARVEST_NUDGE_PWM : -HARVEST_NUDGE_PWM;
    int16_t cmdTurn = 0;
    if (gAlignUseImu && gImu.isOnline(nowMs)) {
      const float yawErr = ImuSerial::wrapAngleDeg(gAlignYawDeg - gImu.yawDeg());
      cmdTurn = constrain(-static_cast<int16_t>(gTracker.params().kpYawHold * yawErr), -20, 20);
    }
    gMotors.setTank(cmdFwd, cmdTurn);
    return;
  }

  if (gAlignState == HA_STRIKE) {
    if ((nowMs - gAlignStateMs) >= HARVEST_STRIKE_CYCLE_MS) {
      gHarvestStrikeChannel = -1;
      if (gAlignStrikeCount < HARVEST_MAX_STRIKES_PER_TREE) {
        gAlignState = HA_VERIFY;
        gAlignStateMs = nowMs;
        gAlignHasSeq = false;
        gAlignClearStreak = 0;
        gAlignConfirmStreak = 0;
        gAlignErrSum = 0;
      } else {
        Serial.println(F("[HV] DONE(2) -> resume"));
        resumeAfterHarvest(odom, HARVEST_TREE_COOLDOWN_MM);
      }
    }
    return;
  }

  if (gAlignState == HA_VERIFY) {
    if (!camFresh || (nowMs - gAlignStateMs) >= HARVEST_VERIFY_TIMEOUT_MS) {
      Serial.println(F("[HV] VERIFY ok -> resume"));
      resumeAfterHarvest(odom, HARVEST_TREE_COOLDOWN_MM);
      return;
    }
    if ((nowMs - gAlignStateMs) < 250UL) {
      return;
    }
    if (gAlignHasSeq && frame.seq == gAlignLastSeq) {
      return;
    }
    gAlignHasSeq = true;
    gAlignLastSeq = frame.seq;

    if (!frame.hasErr) {
      gAlignConfirmStreak = 0;
      if (++gAlignClearStreak >= HARVEST_VERIFY_CLEAR_FRAMES) {
        Serial.println(F("[HV] CLEARED -> resume"));
        resumeAfterHarvest(odom, HARVEST_TREE_COOLDOWN_MM);
      }
    } else if (frame.target == 'H' || frame.target == 'L') {
      gAlignClearStreak = 0;
      if (++gAlignConfirmStreak >= 2) {
        Serial.println(F("[HV] STILL GREEN -> re-align & strike #2"));
        gAlignOriginMm = odom;
        gAlignSteps = 0;
        gAlignSawGreen = true;
        gAlignBacktracked = true;
        enterAlignPeek(nowMs, false);
      }
    }
  }
}

void printDistanceField(UltrasonicId id) {
  const auto& r = gUltrasonics.get(id);
  Serial.print(UltrasonicArray::sensorName(id));
  Serial.print('=');
  if (r.valid) {
    Serial.print(r.filteredMm);
  } else {
    Serial.print(F("---"));
  }
}

void printTelemetry(uint32_t nowMs) {
  const auto& st = gTracker.status();
  Serial.print('[');
  if (gMission.isActive()) {
    Serial.print(F("M:"));
    Serial.print(MissionController::stateName(gMission.state()));
    if (gMission.state() == MS_CROSS_RIDGE) {
      Serial.print(':');
      Serial.print(MissionController::crossPhaseName(gMission.crossPhase()));
    } else if (gMission.totalLanes() > 0) {
      Serial.print(' ');
      Serial.print(gMission.currentLane());
      Serial.print('/');
      Serial.print(gMission.totalLanes());
    }
  } else {
    Serial.print(CorridorTracker::modeName(st.mode));
  }
  Serial.print('|');
  Serial.print(CorridorTracker::wallModeName(st.wallMode));
  Serial.print(F("] "));

  printDistanceField(US_FRONT); Serial.print(' ');
  printDistanceField(US_REAR);  Serial.print(' ');
  printDistanceField(US_LEFT);  Serial.print(' ');
  printDistanceField(US_RIGHT);

  Serial.print(F(" | Y="));
  if (gImu.isOnline(nowMs)) Serial.print(gImu.yawDeg(), 1);
  else Serial.print(F("OFF"));
  Serial.print(F(" err=")); Serial.print(st.errMm);
  Serial.print(F(" | HV=")); Serial.print(static_cast<uint8_t>(gAlignState));
  const auto& obs = harvestFrame(nowMs);
  if (obs.received) {
    Serial.print(F(" n=")); Serial.print(obs.nearFruit);
    Serial.print(F(" t=")); Serial.print(obs.target);
    Serial.print(F(" a=")); Serial.print(obs.aligned);
    if (obs.hasErr) {
      Serial.print(F(" e=")); Serial.print(obs.errPx);
    }
  }
  Serial.println();
}

void printSlimStatus(uint32_t nowMs) {
  Serial.print(F("[SLIM] mode=")); Serial.print(AUTO_START_MODE);
  Serial.print(F(" hv=")); Serial.print(HARVEST_FULL_MATCH_ENABLED ? 1 : 0);
  Serial.print(F(" wall=")); Serial.print(DEFAULT_STRAFE_WALL_MM);
  Serial.print(F(" flat=")); Serial.print(DEFAULT_STRAFE_MAX_MM);
  Serial.print(F(" carpet=")); Serial.print(DEFAULT_STRAFE_CARPET_MAX_MM);
  Serial.print(F(" IMU=")); Serial.println(gImu.isOnline(nowMs) ? F("ON") : F("OFF"));
  gOpenMv.printSummary(nowMs);
}

void toLowerStr(char* s) {
  while (*s != '\0') {
    *s = static_cast<char>(tolower(static_cast<unsigned char>(*s)));
    s++;
  }
}

void processCommandLine(char* line) {
  char* tok0 = strtok(line, " \t\r\n");
  if (tok0 == nullptr) return;
  toLowerStr(tok0);
  const uint32_t nowMs = millis();

  if (strcmp(tok0, "x") == 0 || strcmp(tok0, "stop") == 0) {
    cancelAll();
    Serial.println(F("[CMD] STOP"));
  } else if (strcmp(tok0, "u") == 0) {
    gStreamTelemetry = !gStreamTelemetry;
    Serial.println(gStreamTelemetry ? F("[CMD] Telemetry ON") : F("[CMD] Telemetry OFF"));
  } else if (strcmp(tok0, "p") == 0) {
    printSlimStatus(nowMs);
  } else if (strcmp(tok0, "mv") == 0) {
    gOpenMv.printSummary(nowMs);
  } else if (strcmp(tok0, "f") == 0) {
    char* t1 = strtok(nullptr, " \t");
    uint8_t lanes = (t1 != nullptr) ? static_cast<uint8_t>(constrain(atoi(t1), 1, 14)) : AUTO_START_LANES;
    armFullMatch(lanes, 0, nowMs);
  } else if (strcmp(tok0, "sc") == 0) {
    cancelAll();
    gMission.startStrafeCrossTest(nowMs);
  } else if (strcmp(tok0, "sv") == 0) {
    char* t1 = strtok(nullptr, " \t");
    if (t1 == nullptr) {
      gServos.retractAll(150);
      return;
    }
    toLowerStr(t1);
    if (strcmp(t1, "home") == 0) {
      gServos.retractAt(HARVEST_WORK_SERVO_CHANNEL, HARVEST_WORK_HOME_DEG);
    } else if (strcmp(t1, "hith") == 0) {
      gServos.triggerStrikeAt(HARVEST_WORK_SERVO_CHANNEL, HARVEST_WORK_HIGH_DEG, HARVEST_WORK_HOME_DEG, nowMs);
    } else if (strcmp(t1, "hitl") == 0) {
      gServos.triggerStrikeAt(HARVEST_WORK_SERVO_CHANNEL, HARVEST_WORK_LOW_DEG, HARVEST_WORK_HOME_DEG, nowMs);
    } else if (strcmp(t1, "off") == 0) {
      gServos.detachAll();
    }
  }
}

void pollSerial() {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == ' ' && gCmdLen == 0) {
      cancelAll();
      Serial.println(F("[E-STOP]"));
      continue;
    }
    if (c == '\r' || c == '\n') {
      if (gCmdLen > 0) {
        gCmdBuf[gCmdLen] = '\0';
        processCommandLine(gCmdBuf);
        gCmdLen = 0;
      }
      continue;
    }
    if (gCmdLen < (kCmdBufSize - 1)) gCmdBuf[gCmdLen++] = c;
    else gCmdLen = 0;
  }
}

void pollStartButton(uint32_t nowMs) {
  if (!ENABLE_START_BUTTON) return;
  bool raw = digitalRead(PIN_START_BTN);
  if (raw != gBtnLastRaw) {
    gBtnLastRaw = raw;
    gBtnLastChangeMs = nowMs;
  }
  if ((nowMs - gBtnLastChangeMs) >= BTN_DEBOUNCE_MS && raw != gBtnStable) {
    gBtnStable = raw;
    if (gBtnStable == LOW) {
      if (gArmedCountdown || gMission.isActive() || gTracker.status().mode != MODE_IDLE) {
        cancelAll();
        Serial.println(F("[BTN] STOP"));
      } else {
        armFullMatch(AUTO_START_LANES, BTN_START_DELAY_MS, nowMs);
      }
    }
  }
}

void updateStatusLed(uint32_t nowMs) {
  bool ledOn = false;
  if (gArmedCountdown) ledOn = ((nowMs / 80UL) % 2UL) == 0;
  else if (gMission.isActive() || gTracker.status().mode != MODE_IDLE) ledOn = true;
  else if (gImu.isOnline(nowMs)) ledOn = ((nowMs / 500UL) % 2UL) == 0;
  else ledOn = ((nowMs / 150UL) % 2UL) == 0;
  digitalWrite(LED_BUILTIN, ledOn ? HIGH : LOW);
}

}  // namespace

void setup() {
  gMotors.begin();
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  if (ENABLE_START_BUTTON) {
    pinMode(PIN_START_BTN, INPUT_PULLUP);
  }

  gUltrasonics.begin();
  gEncoders.begin();
  gImu.begin(IMU_BAUD_RATE);
  gOpenMv.begin(OPENMV_BAUD_RATE);
  gServos.begin();
  gTracker.begin(&gMotors, &gUltrasonics, &gImu);
  gMission.begin(&gMotors, &gUltrasonics, &gEncoders, &gImu, &gTracker, &gOpenMv);

  Serial.begin(SERIAL_BAUD_RATE);
  delay(200);
  printSlimStatus(millis());

  if (AUTO_START_MODE == 2) {
    gServos.retractAll(150);
    armFullMatch(AUTO_START_LANES, AUTO_START_DELAY_MS, millis());
  } else if (AUTO_START_MODE == 7) {
    gServos.retractAll(150);
    gArmedCountdown = true;
    gLaunchMode = 7;
    gLaunchAtMs = millis() + AUTO_START_DELAY_MS;
    Serial.println(F("[ARM] Single strafe test in 3000ms"));
  } else {
    Serial.println(F("[BOOT] IDLE (cmd: F / SC / U / P / SV / X)"));
  }
}

void loop() {
  pollSerial();
  uint32_t nowMs = millis();
  pollStartButton(nowMs);

  if (gArmedCountdown && static_cast<int32_t>(nowMs - gLaunchAtMs) >= 0) {
    gArmedCountdown = false;
    if (gLaunchMode == 7) {
      gMission.startStrafeCrossTest(nowMs);
    } else {
      gMission.startFullMatch(gLaunchLanes, nowMs);
    }
  }

  gImu.update(nowMs);
  gOpenMv.update(nowMs);
  bool sampled = gUltrasonics.update(nowMs);

  nowMs = millis();
  gImu.update(nowMs);
  gOpenMv.update(nowMs);
  gEncoders.update(nowMs);

  updateMatchHarvest(nowMs);
  if (sampled) {
    gTracker.update(nowMs);
  }
  gMission.update(nowMs);
  gServos.update(nowMs);
  gMotors.updateVelocityLoop(gEncoders, nowMs);
  updateStatusLed(nowMs);

  if (gStreamTelemetry && (nowMs - gLastTelemetryMs) >= TELEMETRY_INTERVAL_MS) {
    gLastTelemetryMs = nowMs;
    printTelemetry(nowMs);
  }
}

#else  // !CHASSIS_SLIM_ACTIVE (完整调试固件)
#include "harvest_dual.h"
#include "storage.h"

static_assert(HARVEST_STRIKE_CYCLE_MS > SERVO_STRIKE_HOLD_MS,
              "Harvest cycle must include a retract interval after the servo timer");
static_assert(HARVEST_WORK_SERVO_CHANNEL < SERVO_COUNT, "Invalid harvest servo channel");

namespace {

// ---------------------- 全局核心子系统实例 ----------------------
MotorDriver gMotors;         // 四路直流电机驱动 + 四轮独立速度 PI 闭环
UltrasonicArray gUltrasonics;// 四路 HC-SR04 超声波轮询 + 3 点中值滤波
EncoderArray gEncoders;      // 四路霍尔正交编码器（PCINT2 4 倍频）
ImuSerial gImu;              // Serial1 串口陀螺仪（维特 HWT101CT-TTL / 备用雅博）
OpenMvManager gOpenMv;       // Serial2 + Serial3 双路 OpenMV 接收器（MV1 协议 115200）
CorridorTracker gTracker;    // 垄沟居中循迹 + IMU 锁直 + 端头防撞控制器
MissionController gMission;  // 全程闭环与单步测试任务状态机
ServoController gServos;     // 三路舵机控制器（D32 / D33 / D34，占用 Timer5）
HarvestRun gHarvest;
bool gHarvestTrial = false;
int8_t gHarvestStrikeChannel = -1;
uint8_t gHarvestWheelActivity = 0;
int16_t gHarvestTrialPwm = 0;
HarvestStation gHarvestTrialStation{0, 0, 0};
HarvestDual gDualHarvest;
bool gDualLane = false;
bool gStopLane = false;
size_t gStopStation = 0;
uint32_t gLastTreeMs = 0;
uint32_t gDualStartMs = 0;
float gDualStartMm = 0;
int8_t gDualChannels[2] = {-1, -1};
uint32_t gDualStrikeMs[2] = {};
bool gLaneBraking = false;
uint32_t gLaneBrakeMs = 0;
bool gHarvestWatch = false;
uint16_t gHarvestWatchLastSeq = 0;
bool gHarvestWatchHasSeq = false;
uint8_t gHarvestWatchStreak = 0;
char gHarvestWatchTarget = 'N';
uint32_t gHarvestWatchStartMs = 0;

// 见果即停 -> 编码器闭环小范围微调对中 -> 稳停击打状态机 (HV ALIGN)
enum HarvestAlignState : uint8_t { HA_OFF, HA_SCAN, HA_PEEK, HA_NUDGE, HA_STRIKE };
HarvestAlignState gAlignState = HA_OFF;
uint32_t gAlignStateMs = 0;
uint32_t gAlignBrakeMs = 0;
bool gAlignBraking = false;
int16_t gAlignScanPwm = 30;
float gAlignStartMm = 0.0f;
float gAlignMaxMm = 1200.0f;
float gAlignOriginMm = 0.0f;
float gAlignNudgeStartMm = 0.0f;
float gAlignNudgeTargetMm = 0.0f;
float gAlignYawDeg = 0.0f;
bool gAlignUseImu = false;
uint8_t gAlignSteps = 0;
uint16_t gAlignLastSeq = 0;
bool gAlignHasSeq = false;
uint8_t gAlignConfirmStreak = 0;
char gAlignConfirmTarget = 'N';

// 串口实时遥测开关与节拍
bool gStreamTelemetry = false;
uint32_t gLastTelemetryMs = 0;

// 发车倒计时状态（用于实体按键或上电自动发车，期间可随时急停取消）
bool gArmedCountdown = false;
uint32_t gLaunchAtMs = 0;
uint8_t gLaunchMode = 2;  // 1=L 形，2=全程，5=旧双边单沟，6=单边停车
uint8_t gLaunchLanes = AUTO_START_LANES;

// 实体启动/急停按键消抖状态
bool gBtnLastRaw = HIGH;
bool gBtnStable = HIGH;
uint32_t gBtnLastChangeMs = 0;

// 串口命令行缓冲
constexpr size_t kCmdBufSize = 64;
char gCmdBuf[kCmdBufSize];
size_t gCmdLen = 0;

// 立即取消一切倒计时、任务、循迹与舵机测试，并停机
void cancelHarvest() {
  if (gHarvestStrikeChannel >= 0) {
    gServos.retractAt(static_cast<uint8_t>(gHarvestStrikeChannel), HARVEST_WORK_HOME_DEG);
    gHarvestStrikeChannel = -1;
  }
  for (auto& channel : gDualChannels) {
    if (channel >= 0) {
      gServos.retract(static_cast<uint8_t>(channel));
      channel = -1;
    }
  }
  gDualLane = false;
  gStopLane = false;
  gLaneBraking = false;
  gDualHarvest = HarvestDual{};
  gHarvestTrial = false;
  gHarvestWatch = false;
  gHarvestWatchHasSeq = false;
  gHarvestWatchStreak = 0;
  gHarvestWatchTarget = 'N';
  gAlignState = HA_OFF;
  gAlignBraking = false;
  gAlignSteps = 0;
  gAlignHasSeq = false;
  gAlignConfirmStreak = 0;
  gAlignConfirmTarget = 'N';
  gHarvestWheelActivity = 0;
  gHarvest = HarvestRun{};
  gTracker.setHarvestSpeedCap(-1);
  gTracker.setHarvestHold(false, 0);
  gTracker.setSingleLaneRawEnd(false);
}

void cancelAll() {
  gArmedCountdown = false;
  gMission.abort();
  gServos.stopTest();
  cancelHarvest();
}

const HarvestFrame& harvestFrame(uint32_t nowMs) {
  const auto& f2 = gOpenMv.port2().harvest();
  const auto& f3 = gOpenMv.port3().harvest();
  const bool ok2 = f2.received && f2.stopMode && (nowMs - f2.rxMs <= HARVEST_FRAME_FRESH_MS);
  const bool ok3 = f3.received && f3.stopMode && (nowMs - f3.rxMs <= HARVEST_FRAME_FRESH_MS);
  if (HARVEST_CAMERA_PORT == 3) {
    if (ok3 || !ok2) return f3;
    return f2;
  }
  if (ok2 || !ok3) return f2;
  return f3;
}

const HarvestFrame& sideFrame(uint8_t side) {
  const bool port2 = (side == 0) == HARVEST_LEFT_IS_PORT2;
  return (port2 ? gOpenMv.port2() : gOpenMv.port3()).harvest();
}

void armDualLane(uint32_t nowMs) {
  cancelAll();
  gLaunchMode = 5;
  gLaunchAtMs = nowMs + AUTO_START_DELAY_MS;
  // 倒计时内归位，舵机错峰动作，车轮保持停机。
  gServos.retractAll(150);
  gArmedCountdown = true;
  Serial.println(F("[ARM] Dual-side single-lane test, 3 s from arming. X/Space cancels."));
}

bool stopCameraFresh(const HarvestFrame& frame, uint32_t nowMs) {
  return frame.received && frame.stopMode && nowMs - frame.rxMs <= HARVEST_FRAME_FRESH_MS;
}

void armStopLane(uint32_t nowMs) {
  cancelAll();
  gLaunchMode = 6;
  gLaunchAtMs = nowMs + AUTO_START_DELAY_MS;
  if (HARVEST_WORK_READY) {
    gServos.retractAt(HARVEST_WORK_SERVO_CHANNEL, HARVEST_WORK_HOME_DEG);
  }
  gArmedCountdown = true;
  Serial.println(F("[ARM] Single-side stop-and-strike lane, 3 s. X cancels."));
}

void startStopLane(uint32_t nowMs) {
  if (!stopCameraFresh(harvestFrame(nowMs), nowMs) || !gUltrasonics.allSampledOnce()) {
    Serial.println(F("[LANE_TEST] HV2 camera/ultrasonic not ready. Stays idle. Retry with HV LANE."));
    return;
  }
  gDualStartMs = nowMs;
  gDualStartMm = gEncoders.avgDistanceMm();
  gLastTreeMs = nowMs;
  gStopStation = 0;
  gStopLane = true;
  gTracker.setSingleLaneRawEnd(true);
  gTracker.setHarvestSpeedCap(HARVEST_SCAN_PWM);
  gTracker.startForward(nowMs);
  Serial.println(HARVEST_WORK_READY ? F("[LANE_TEST] Single-side start")
                                   : F("[LANE_TEST] Single-side start, servo angles unset"));
}

void startDualLane(uint32_t nowMs) {
  cancelAll();
  const auto& left = sideFrame(0);
  const auto& right = sideFrame(1);
  if (!left.received || !right.received || left.stopMode || right.stopMode ||
      nowMs - left.rxMs > HARVEST_FRAME_FRESH_MS ||
      nowMs - right.rxMs > HARVEST_FRAME_FRESH_MS || !gUltrasonics.allSampledOnce()) {
    Serial.println(F("[LANE_TEST] HV1 cameras/ultrasonic not ready. Retry with HV DUAL."));
    return;
  }
  gDualStartMs = nowMs;
  gDualStartMm = gEncoders.avgDistanceMm();
  gDualLane = true;
  gTracker.setHarvestSpeedCap(HARVEST_SCAN_PWM);
  gTracker.setSingleLaneRawEnd(true);
  gTracker.startForward(nowMs);
  Serial.print(F("[LANE_TEST] Start, front slow/stop mm="));
  Serial.print(gTracker.params().frontSlowMm);
  Serial.print('/');
  Serial.println(gTracker.params().frontStopMm);
}

void finishHarvestLane(uint32_t nowMs, bool atEnd, bool cameraLost = false) {
  if (!atEnd) {
    gTracker.stop();
  }
  cancelHarvest();
  gMotors.brakeAll();
  gLaneBraking = true;
  gLaneBrakeMs = nowMs;
  if (cameraLost) {
    Serial.println(F("[LANE_TEST] HV2 signal expired -> stop"));
  } else {
    Serial.println(atEnd ? F("[LANE_TEST] End wall -> stop, no turn")
                         : F("[LANE_TEST] Distance/time limit -> stop"));
  }
}

void updateDualLane(uint32_t nowMs) {
  if (gTracker.status().mode != MODE_TRACK_FWD) {
    finishHarvestLane(nowMs, gTracker.hasReachedEnd());
    return;
  }
  const float odom = gEncoders.avgDistanceMm();
  if (odom - gDualStartMm >= HARVEST_TEST_MAX_MM || nowMs - gDualStartMs >= HARVEST_TEST_MAX_MS) {
    finishHarvestLane(nowMs, false);
    return;
  }
  const auto& front = gUltrasonics.get(US_FRONT);
  const bool rawValid = front.rawMm >= US_MIN_VALID_MM && front.rawMm <= US_MAX_VALID_MM;
  const uint16_t frontMm = rawValid && front.valid ? min(front.rawMm, front.filteredMm)
      : (rawValid ? front.rawMm : (front.valid ? front.filteredMm : US_MAX_VALID_MM));
  const bool nearEnd = frontMm <= gTracker.params().frontSlowMm;
  float maxWheelSpeed = 0;
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    const float speed = fabs(gEncoders.speedMmPerSec(static_cast<WheelId>(i)));
    maxWheelSpeed = max(maxWheelSpeed, speed);
  }
  const float reserveMm = HARVEST_MAX_STRIKE_MMS * HARVEST_STRIKE_CYCLE_MS / 1000.0f +
                          HARVEST_END_RESERVE_MM;
  const bool mayStrike = frontMm > gTracker.params().frontStopMm + reserveMm &&
                         gEncoders.avgSpeedMmPerSec() >= HARVEST_MIN_MOVING_MMS &&
                         maxWheelSpeed <= HARVEST_MAX_STRIKE_MMS;
  const bool wasSlow = gDualHarvest.slow();
  gDualHarvest.update(sideFrame(0), sideFrame(1), odom, mayStrike, nowMs);
  gTracker.setHarvestSpeedCap(gDualHarvest.slow() || nearEnd ? HARVEST_SCAN_PWM : HARVEST_TEST_CRUISE_PWM);
  if (wasSlow != gDualHarvest.slow()) {
    Serial.println(gDualHarvest.slow() ? F("[LANE_TEST] Slow: tree or camera unresolved")
                                     : F("[LANE_TEST] Both sides cleared"));
  }
  for (uint8_t side = 0; side < 2; ++side) {
    if (gDualChannels[side] >= 0 && nowMs - gDualStrikeMs[side] >= HARVEST_STRIKE_CYCLE_MS) {
      gDualChannels[side] = -1;
    }
    const char target = gDualHarvest.takeStrike(side);
    if (target == 'H' || target == 'L') {
      const uint8_t channel = side == 0 ? (target == 'H' ? SERVO_LU : SERVO_LD)
                                       : (target == 'H' ? SERVO_RU : SERVO_RD);
      gDualChannels[side] = channel;
      gDualStrikeMs[side] = nowMs;
      gServos.triggerStrike(channel, nowMs);
    }
  }
}

void enterAlignPeek(uint32_t nowMs, bool brakeNow) {
  gTracker.stop();
  if (brakeNow) {
    gMotors.brakeAll();
    gAlignBraking = true;
    gAlignBrakeMs = nowMs;
  } else {
    gMotors.stopAll();
    gAlignBraking = false;
  }
  gAlignState = HA_PEEK;
  gAlignStateMs = nowMs;
  gAlignHasSeq = false;
  gAlignConfirmStreak = 0;
  gAlignConfirmTarget = 'N';
}

void updateHarvestAlign(uint32_t nowMs) {
  const auto& frame = harvestFrame(nowMs);
  const float odom = gEncoders.avgDistanceMm();
  if (gAlignBraking && nowMs - gAlignBrakeMs >= HARVEST_END_BRAKE_MS) {
    gMotors.stopAll();
    gAlignBraking = false;
  }
  if (!stopCameraFresh(frame, nowMs) && gAlignState != HA_STRIKE) {
    Serial.println(F("[HV_ALIGN] Camera signal lost -> stop"));
    cancelHarvest();
    gTracker.stop();
    return;
  }
  if (gAlignState == HA_SCAN) {
    if (gTracker.status().mode != MODE_TRACK_FWD) {
      Serial.println(F("[HV_ALIGN] Reached end wall -> stop"));
      cancelHarvest();
      return;
    }
    if (odom - gAlignStartMm >= gAlignMaxMm) {
      Serial.println(F("[HV_ALIGN] Max distance reached without green fruit -> stop"));
      cancelHarvest();
      gTracker.stop();
      return;
    }
    // 一旦视野里出现有效绿果（任意位置 hasErr=true），立刻电磁刹停并转入静止微调！
    if (frame.hasErr) {
      gAlignYawDeg = gImu.isOnline(nowMs) ? gImu.yawDeg() : 0.0f;
      gAlignUseImu = gImu.isOnline(nowMs);
      gAlignOriginMm = odom;
      gAlignSteps = 0;
      Serial.print(F("[HV_ALIGN] GREEN_SEEN -> BRAKE mm="));
      Serial.print(odom - gAlignStartMm, 0);
      Serial.print(F(" errPx="));
      Serial.print(frame.errPx);
      Serial.print(F(" tgt="));
      Serial.println(frame.target);
      enterAlignPeek(nowMs, true);
    }
    return;
  }
  if (gAlignState == HA_PEEK) {
    if (nowMs - gAlignStateMs >= 1800UL) {
      Serial.print(F("[HV_ALIGN] PEEK_TIMEOUT steps="));
      Serial.print(gAlignSteps);
      Serial.print(F(" near=")); Serial.print(frame.nearFruit);
      Serial.print(F(" tgt=")); Serial.print(frame.target);
      Serial.print(F(" hasErr=")); Serial.print(frame.hasErr);
      Serial.print(F(" errPx=")); Serial.println(frame.errPx);
      cancelHarvest();
      gTracker.stop();
      return;
    }
    float maxSpd = 0.0f;
    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
      maxSpd = max(maxSpd, fabs(gEncoders.speedMmPerSec(static_cast<WheelId>(i))));
    }
    if (nowMs - gAlignStateMs < 260UL || maxSpd > HARVEST_STOPPED_WHEEL_MMS) {
      return;
    }
    const bool newFrame = !gAlignHasSeq || frame.seq != gAlignLastSeq;
    if (!newFrame) {
      return;
    }
    gAlignHasSeq = true;
    gAlignLastSeq = frame.seq;
    const bool confirmed = frame.nearFruit && frame.hasErr && (frame.target == 'H' || frame.target == 'L');
    if (!confirmed) {
      gAlignConfirmStreak = 0;
      gAlignConfirmTarget = 'N';
      return;
    }
    if (gAlignConfirmStreak == 0 || frame.target == gAlignConfirmTarget) {
      gAlignConfirmTarget = frame.target;
      ++gAlignConfirmStreak;
    } else {
      gAlignConfirmTarget = frame.target;
      gAlignConfirmStreak = 1;
    }
    if (gAlignConfirmStreak < HARVEST_STOPPED_ALIGNED_FRAMES) {
      return;
    }
    if (frame.aligned) {
      const uint8_t strikeDeg = (gAlignConfirmTarget == 'H') ? HARVEST_WORK_HIGH_DEG : HARVEST_WORK_LOW_DEG;
      Serial.print(F("[HV_ALIGN] CENTERED! fruit="));
      Serial.print(gAlignConfirmTarget);
      Serial.print(F(" errPx="));
      Serial.print(frame.errPx);
      Serial.print(F(" steps="));
      Serial.print(gAlignSteps);
      Serial.print(F(" -> STRIKE D35="));
      Serial.print(strikeDeg);
      Serial.println(F(" deg"));
      gHarvestStrikeChannel = HARVEST_WORK_SERVO_CHANNEL;
      gServos.triggerStrikeAt(HARVEST_WORK_SERVO_CHANNEL, strikeDeg, HARVEST_WORK_HOME_DEG, nowMs);
      gAlignState = HA_STRIKE;
      gAlignStateMs = nowMs;
      return;
    }
    if (gAlignSteps >= 5 || fabs(odom - gAlignOriginMm) >= 200.0f) {
      Serial.print(F("[HV_ALIGN] Max align steps/range reached (errPx="));
      Serial.print(frame.errPx);
      Serial.println(F(") -> stop"));
      cancelHarvest();
      gTracker.stop();
      return;
    }
    // 像素偏差换算编码器毫米步长（实测 1.4 px/mm，取 0.80 阻尼防过冲，>0 前进，<0 后退）
    float stepMm = (static_cast<float>(frame.errPx) / 1.4f) * 0.80f;
    if (fabs(stepMm) < 8.0f) {
      stepMm = (frame.errPx > 0) ? 8.0f : -8.0f;
    }
    stepMm = constrain(stepMm, -90.0f, 90.0f);
    const auto& fUs = gUltrasonics.get(US_FRONT);
    const auto& bUs = gUltrasonics.get(US_REAR);
    if (stepMm > 0.0f && fUs.valid && fUs.filteredMm <= gTracker.params().frontStopMm + 20U) {
      Serial.println(F("[HV_ALIGN] Front wall guard blocked forward nudge -> stop"));
      cancelHarvest();
      gTracker.stop();
      return;
    }
    if (stepMm < 0.0f && bUs.valid && bUs.filteredMm <= gTracker.params().rearStopMm + 20U) {
      Serial.println(F("[HV_ALIGN] Rear wall guard blocked reverse nudge -> stop"));
      cancelHarvest();
      gTracker.stop();
      return;
    }
    ++gAlignSteps;
    gAlignNudgeStartMm = odom;
    gAlignNudgeTargetMm = stepMm;
    gAlignState = HA_NUDGE;
    gAlignStateMs = nowMs;
    gAlignBraking = false;
    Serial.print(F("[HV_ALIGN] NUDGE #"));
    Serial.print(gAlignSteps);
    Serial.print(F(" errPx="));
    Serial.print(frame.errPx);
    Serial.print(F(" -> stepMm="));
    Serial.println(stepMm, 1);
    return;
  }
  if (gAlignState == HA_NUDGE) {
    const float moved = fabs(odom - gAlignNudgeStartMm);
    const float stopAt = max(4.0f, fabs(gAlignNudgeTargetMm) - 3.0f);
    if (moved >= stopAt || nowMs - gAlignStateMs >= 1600UL) {
      Serial.print(F("[HV_ALIGN] NUDGE_END moved="));
      Serial.print(odom - gAlignNudgeStartMm, 1);
      Serial.println(F(" mm -> brake & peek"));
      enterAlignPeek(nowMs, true);
      return;
    }
    const int16_t cmdFwd = (gAlignNudgeTargetMm >= 0.0f) ? 36 : -36;
    int16_t cmdTurn = 0;
    if (gAlignUseImu && gImu.isOnline(nowMs)) {
      const float yawErr = ImuSerial::wrapAngleDeg(gAlignYawDeg - gImu.yawDeg());
      cmdTurn = constrain(-static_cast<int16_t>(gTracker.params().kpYawHold * yawErr), -20, 20);
    }
    gMotors.setTank(cmdFwd, cmdTurn);
    return;
  }
  if (gAlignState == HA_STRIKE) {
    if (nowMs - gAlignStateMs >= HARVEST_STRIKE_CYCLE_MS) {
      gHarvestStrikeChannel = -1;
      Serial.println(F("[HV_ALIGN] DONE! Strike & retract complete."));
      cancelHarvest();
      gTracker.stop();
    }
  }
}

void updateHarvest(uint32_t nowMs) {
  if (gAlignState != HA_OFF) {
    updateHarvestAlign(nowMs);
    return;
  }
  if (gHarvestWatch) {
    const auto& frame = harvestFrame(nowMs);
    if (nowMs - gHarvestWatchStartMs >= 15000UL) {
      Serial.println(F("[HV_HIT] Timeout (15s) without aligned target -> disarmed"));
      gHarvestWatch = false;
      return;
    }
    if (stopCameraFresh(frame, nowMs)) {
      const bool newFrame = !gHarvestWatchHasSeq || frame.seq != gHarvestWatchLastSeq;
      if (newFrame) {
        gHarvestWatchHasSeq = true;
        gHarvestWatchLastSeq = frame.seq;
        const bool ok = frame.nearFruit && frame.aligned && (frame.target == 'H' || frame.target == 'L');
        if (ok && (gHarvestWatchStreak == 0 || frame.target == gHarvestWatchTarget)) {
          gHarvestWatchTarget = frame.target;
          if (++gHarvestWatchStreak >= HARVEST_STOPPED_ALIGNED_FRAMES) {
            const uint8_t strikeDeg = (gHarvestWatchTarget == 'H') ? HARVEST_WORK_HIGH_DEG : HARVEST_WORK_LOW_DEG;
            Serial.print(F("[HV_HIT] LOCKED fruit="));
            Serial.print(gHarvestWatchTarget);
            Serial.print(F(" seq="));
            Serial.print(frame.seq);
            Serial.print(F(" -> STRIKE D35="));
            Serial.print(strikeDeg);
            Serial.println(F(" deg (auto-retract 150)"));
            gServos.triggerStrikeAt(HARVEST_WORK_SERVO_CHANNEL, strikeDeg, HARVEST_WORK_HOME_DEG, nowMs);
            gHarvestWatch = false;
          }
        } else {
          gHarvestWatchStreak = 0;
          gHarvestWatchTarget = 'N';
        }
      }
    }
    return;
  }
  if (gDualLane) {
    updateDualLane(nowMs);
    return;
  }
  const auto& frame = harvestFrame(nowMs);
  const float odom = gEncoders.avgDistanceMm();
  if (gStopLane) {
    if (gTracker.status().mode != MODE_TRACK_FWD) {
      finishHarvestLane(nowMs, gTracker.hasReachedEnd());
      return;
    }
    if (!stopCameraFresh(frame, nowMs)) {
      finishHarvestLane(nowMs, false, true);
      return;
    }
    if (odom - gDualStartMm >= HARVEST_TEST_MAX_MM || nowMs - gDualStartMs >= HARVEST_TEST_MAX_MS) {
      finishHarvestLane(nowMs, false);
      return;
    }
  }
  const uint8_t lane = gHarvestTrial || gStopLane ? 1 : gMission.currentLane();
  const bool selected = gHarvestTrial || gStopLane || (HARVEST_MISSION_LANE != 0 &&
      gMission.state() == MS_TRACK_LANE && lane == HARVEST_MISSION_LANE);
  const bool inLane = selected && gTracker.status().mode == MODE_TRACK_FWD;
  float maxSpeed = 0;
  if (inLane) {
    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
      const float speed = fabs(gEncoders.speedMmPerSec(static_cast<WheelId>(i)));
      maxSpeed = max(maxSpeed, speed);
      if (speed > HARVEST_STOPPED_WHEEL_MMS) {
        gHarvestWheelActivity |= 1U << i;
      }
    }
  } else {
    gHarvestWheelActivity = 0;
  }
  const auto before = gHarvest.state();
  const HarvestStation* station = gHarvestTrial ? &gHarvestTrialStation : &HARVEST_STATION;
  if (gStopLane) {
    if (gStopStation < HARVEST_LANE_STATION_COUNT) {
      station = &HARVEST_LANE_STATIONS[gStopStation];
    } else {
      station = nullptr;
    }
    if (frame.nearFruit) {
      gLastTreeMs = frame.rxMs;
    }
  }
  const auto& front = gUltrasonics.get(US_FRONT);
  const uint32_t minimumFrontMm = static_cast<uint32_t>(gTracker.params().frontStopMm) + HARVEST_END_RESERVE_MM;
  // 前方开阔超量程 (rawMm==0 / !valid) 也属于安全无障，仅在距端头 <= minimumFrontMm 时禁止出杆
  const bool frontClear = front.lastUpdateMs != 0 && nowMs - front.lastUpdateMs <= HARVEST_FRAME_FRESH_MS &&
      (front.rawMm == 0 || front.rawMm > minimumFrontMm) &&
      (!front.valid || front.filteredMm > minimumFrontMm);
  const bool encoderFresh = gEncoders.lastSampleMs() != 0 &&
      nowMs - gEncoders.lastSampleMs() <= 150;
  const bool wheelsObserved = gHarvestWheelActivity == (1U << WHEEL_COUNT) - 1;
  const bool mayStrike = HARVEST_WORK_READY && frontClear && encoderFresh && wheelsObserved;
  if (station != nullptr) {
    gHarvest.update(*station, inLane, lane, odom, maxSpeed, mayStrike, frame, nowMs);
  }
  const auto after = gHarvest.state();
  const bool trialCameraLost = gHarvestTrial && !stopCameraFresh(frame, nowMs);
  if (gHarvestTrial && (!inLane || gHarvest.laneDistanceMm() >= station->endMm || trialCameraLost)) {
    finishHarvestLane(nowMs, gTracker.hasReachedEnd(), trialCameraLost);
    return;
  }
  if (!inLane && gHarvestStrikeChannel >= 0) {
    cancelHarvest();
    return;
  }
  const int16_t cap = gHarvestTrial ? gHarvestTrialPwm : HARVEST_SCAN_PWM;
  const int16_t stationCap = gHarvest.speedCap(cap);
  gTracker.setHarvestHold(inLane && gHarvest.holding(), nowMs);
  if (gStopLane) {
    const bool slowing = nowMs - gLastTreeMs < HARVEST_TREE_HOLD_MS ||
                        (front.valid && front.filteredMm <= gTracker.params().frontSlowMm);
    gTracker.setHarvestSpeedCap(slowing || stationCap >= 0 ? cap : HARVEST_TEST_CRUISE_PWM);
  } else {
    gTracker.setHarvestSpeedCap(gHarvestTrial ? cap : stationCap);
  }
  if (before != after && after != HarvestRun::OUTSIDE) {
    Serial.print(F("[HV] "));
    Serial.print(HarvestRun::stateName(after));
    Serial.print(' ');
    Serial.print(gHarvest.event());
    Serial.print(F(" mm="));
    Serial.print(gHarvest.laneDistanceMm(), 0);
    Serial.print(F(" fruit="));
    Serial.print(gHarvest.target());
    Serial.print(F(" ok="));
    Serial.print(frontClear ? 'F' : '-');
    Serial.print(encoderFresh ? 'E' : '-');
    Serial.println(wheelsObserved ? 'W' : '-');
    if (after == HarvestRun::STRIKE) {
      gHarvestStrikeChannel = HARVEST_WORK_SERVO_CHANNEL;
      gServos.triggerStrikeAt(HARVEST_WORK_SERVO_CHANNEL,
                              gHarvest.target() == 'H' ? HARVEST_WORK_HIGH_DEG : HARVEST_WORK_LOW_DEG,
                              HARVEST_WORK_HOME_DEG, nowMs);
    }
  }
  if (after == HarvestRun::DONE) {
    gHarvestStrikeChannel = -1;  // 已过保守回收等待，舵机位置仍需通过实测确认。
    if (gHarvestTrial) {
      cancelHarvest();
      gTracker.stop();
    } else if (gStopLane && station != nullptr) {
      ++gStopStation;
      gHarvest.advanceStation();
    }
  }
}

// 预约或立即启动全程比赛任务（delayMs=0 表示立即发车）
void armFullMatch(uint8_t lanes, uint16_t delayMs, uint32_t nowMs) {
  cancelAll();
  gLaunchMode = 2;
  gLaunchLanes = lanes;
  if (delayMs == 0) {
    gMission.startFullMatch(gLaunchLanes, nowMs);
  } else {
    gArmedCountdown = true;
    gLaunchAtMs = nowMs + delayMs;
    Serial.print(F("[ARM] Full match ("));
    Serial.print(gLaunchLanes);
    Serial.print(F(" lanes) starting in "));
    Serial.print(delayMs);
    Serial.println(F(" ms... (press button or send X/Space to cancel)"));
  }
}

// 预约启动上电自动 L 形测试（直行 -> 90°转弯 -> 直行）
void armAutoLTest(uint16_t delayMs, uint32_t nowMs) {
  cancelAll();
  gLaunchMode = 1;
  if (delayMs == 0) {
    gMission.startLTest(
        AUTO_LTEST_LEG1_MM, AUTO_LTEST_TURN_LEFT, AUTO_LTEST_LEG2_MM, AUTO_LTEST_ARC_SIGN, nowMs);
  } else {
    gArmedCountdown = true;
    gLaunchAtMs = nowMs + delayMs;
    Serial.print(F("[ARM] Auto L-Test ("));
    Serial.print(AUTO_LTEST_LEG1_MM);
    Serial.print(AUTO_LTEST_TURN_LEFT ? F("mm -> L90 -> ") : F("mm -> R90 -> "));
    Serial.print(AUTO_LTEST_LEG2_MM);
    Serial.print(F("mm) starting in "));
    Serial.print(delayMs);
    Serial.println(F(" ms... (press button or send X/Space to cancel)"));
  }
}

void printPinLabel(uint8_t pin) {
  if (pin >= A0 && pin <= A15) {
    Serial.print('A');
    Serial.print(pin - A0);
  } else {
    Serial.print('D');
    Serial.print(pin);
  }
}

void printHelp() {
  Serial.println(F("\n=== 4WD + 4-Ultrasonic + 6-Axis IMU Controller (Mega 2560 Pro Max V3.3) ==="));
  Serial.println(F("  X / Space            : Emergency STOP (abort mission & stop all motors)"));
  Serial.println(F("  G / B                : Start FORWARD / REVERSE single-lane tracking"));
  Serial.println(F("  D <mm>               : Drive straight exact encoder distance (e.g. D 500 or D -300)"));
  Serial.println(F("  LT [d1] [L|R] [d2] [A]: L-shape test: Straight -> Turn 90 -> Straight (default: 800 R 800)"));
  Serial.println(F("  TL / TR              : Test in-place 90 deg LEFT / RIGHT spin"));
  Serial.println(F("  AL / AR              : Test forward-biased ARC 90 deg LEFT / RIGHT corner turn"));
  Serial.println(F("  UL / UR              : Test full U-turn lane change (LEFT / RIGHT)"));
  Serial.println(F("  M [lanes] [L|R]      : Start snake mission (default: M 7 L)"));
  Serial.println(F("  F [lanes]            : Start FULL MATCH (Exit -> Ch7..Ch1 -> Reverse -> Park Home)"));
  Serial.println(F("  U                    : Toggle live telemetry (US + IMU + State)"));
  Serial.println(F("  Z                    : Zero IMU yaw reference (set current heading = 0 deg)"));
  Serial.println(F("  I                    : Sniff raw Serial1 HEX bytes for 1 s (verify IMU protocol)"));
  Serial.println(F("  CAL / VER            : Send IMU gyro calibrate (0x70) / version query (0x80)"));
  Serial.println(F("  RATE <10..100>       : Set IMU output frequency Hz (0x60)"));
  Serial.println(F("  BAUD <rate>          : Switch Serial1 baud rate online (e.g. 115200 or 9600)"));
  Serial.println(F("  W <target> <pwm> [ms]: Bench test motor (target: fl|rl|fr|rr|l|r|all)"));
  Serial.println(F("  ST <pwm> [ms]        : Test mecanum strafe (+pwm=RIGHT, -pwm=LEFT, default 600ms)"));
  Serial.println(F("  SV [home|hitl|hith|off|35 <deg>]: Servo retract/strike/control (D35=work servo)"));
  Serial.println(F("  HV [ALIGN [pwm] [mm]|HIT|RUN|LANE]: See-stop-align-strike / stationary / 1-tree / lane"));
  Serial.println(F("  MV / MVRAW / MVLOG   : Check OpenMV (Serial2/3) status / sniff raw bytes / toggle live log"));
  Serial.println(F("  SCALE <wheel> <val>  : Trim single wheel PWM scale (fl|rl|fr|rr, 0.50..1.30)"));
  Serial.println(F("  E / EC               : Print 4-wheel encoder counts/speed / Clear encoder counts"));
  Serial.println(F("  P                    : Print pinout, IMU status & parameters"));
  Serial.println(F("  SET <key> <val>      : Tune params online:"));
  Serial.println(F("                         kp kd ykp spd slow stop rstop wall side steer"));
  Serial.println(F("                         tpwm tmin tkp arc tms cpwm eout cout hout cridge copen cmm cmax hdist"));
  Serial.println(F("                         vpid(0|1) vkp vki vmax"));
  Serial.println(F("  SAVE / LOAD / RESETCFG: Save/reload/reset tuned params in EEPROM"));
  Serial.println(F("  H / ?                : Show this help\n"));
}

void printConfigSummary() {
  const auto& mp0 = gMotors.params();
  const auto& p = gTracker.params();
  const auto& mp = gMission.params();
  uint32_t nowMs = millis();

  Serial.println(F("\n--- Pinout (PCB 25.11.19 - V3.3) ---"));
  Serial.print(F("  FL: EN=D")); Serial.print(PIN_MOTOR_FL_EN);
  Serial.print(F(" IN1=D")); Serial.print(PIN_MOTOR_FL_IN1);
  Serial.print(F(" IN2=D")); Serial.print(PIN_MOTOR_FL_IN2);
  Serial.print(F(" rev=")); Serial.print(MOTOR_FL_REVERSED ? F("Y") : F("N"));
  Serial.print(F(" scale=")); Serial.println(mp0.scale[WHEEL_FL], 2);

  Serial.print(F("  RL: EN=D")); Serial.print(PIN_MOTOR_RL_EN);
  Serial.print(F(" IN1=D")); Serial.print(PIN_MOTOR_RL_IN1);
  Serial.print(F(" IN2=D")); Serial.print(PIN_MOTOR_RL_IN2);
  Serial.print(F(" rev=")); Serial.print(MOTOR_RL_REVERSED ? F("Y") : F("N"));
  Serial.print(F(" scale=")); Serial.println(mp0.scale[WHEEL_RL], 2);

  Serial.print(F("  FR: EN=D")); Serial.print(PIN_MOTOR_FR_EN);
  Serial.print(F(" IN1=D")); Serial.print(PIN_MOTOR_FR_IN1);
  Serial.print(F(" IN2=D")); Serial.print(PIN_MOTOR_FR_IN2);
  Serial.print(F(" rev=")); Serial.print(MOTOR_FR_REVERSED ? F("Y") : F("N"));
  Serial.print(F(" scale=")); Serial.println(mp0.scale[WHEEL_FR], 2);

  Serial.print(F("  RR: EN=D")); Serial.print(PIN_MOTOR_RR_EN);
  Serial.print(F(" IN1=D")); Serial.print(PIN_MOTOR_RR_IN1);
  Serial.print(F(" IN2=D")); Serial.print(PIN_MOTOR_RR_IN2);
  Serial.print(F(" rev=")); Serial.print(MOTOR_RR_REVERSED ? F("Y") : F("N"));
  Serial.print(F(" scale=")); Serial.println(mp0.scale[WHEEL_RR], 2);

  Serial.print(F("  VelPID: ")); Serial.print(mp0.velPidEnabled ? F("ON") : F("OFF"));
  Serial.print(F(" vkp=")); Serial.print(mp0.velKp, 2);
  Serial.print(F(" vki=")); Serial.print(mp0.velKi, 2);
  Serial.print(F(" vmax=")); Serial.print(mp0.maxSpeedMmS, 0);
  Serial.println(F(" mm/s"));

  Serial.print(F("  Ultrasonic (Trig/Echo): F="));
  printPinLabel(PIN_US_FRONT_TRIG); Serial.print('/'); printPinLabel(PIN_US_FRONT_ECHO);
  Serial.print(F(" B="));
  printPinLabel(PIN_US_REAR_TRIG); Serial.print('/'); printPinLabel(PIN_US_REAR_ECHO);
  Serial.print(F(" L="));
  printPinLabel(PIN_US_LEFT_TRIG); Serial.print('/'); printPinLabel(PIN_US_LEFT_ECHO);
  Serial.print(F(" R="));
  printPinLabel(PIN_US_RIGHT_TRIG); Serial.print('/'); printPinLabel(PIN_US_RIGHT_ECHO);
  Serial.println();

  Serial.print(F("  IMU (Serial1 R19/T18, ")); Serial.print(ImuSerial::protocolName());
  Serial.print(F("): baud=")); Serial.print(gImu.baud());
  Serial.print(F(" online=")); Serial.print(gImu.isOnline(nowMs) ? F("YES") : F("NO"));
  Serial.print(F(" pkts=")); Serial.print(gImu.eulerPacketCount());
  Serial.print(F(" yaw=")); Serial.print(gImu.yawDeg(), 1);
  Serial.print(F(" deg gz=")); Serial.print(gImu.gyroZDegPerSec(), 1);
  Serial.println(F(" deg/s"));

  Serial.println(F("  Encoders (PCINT2 A8-A15): FL=A12/A13, RL=A8/A9, FR=A14/A15, RR=A10/A11"));
  gServos.printStatus();
  gOpenMv.printSummary(nowMs);

  Serial.println(F("--- Tracker Params ---"));
  Serial.print(F("  kp=")); Serial.print(p.kp, 3);
  Serial.print(F(" kd=")); Serial.print(p.kd, 3);
  Serial.print(F(" ykp=")); Serial.print(p.kpYawHold, 2);
  Serial.print(F(" spd=")); Serial.print(p.basePwm);
  Serial.print(F(" slow=")); Serial.print(p.slowPwm);
  Serial.print(F(" steer=")); Serial.println(p.maxSteerPwm);

  Serial.print(F("  stop=")); Serial.print(p.frontStopMm);
  Serial.print(F("mm rstop=")); Serial.print(p.rearStopMm);
  Serial.print(F("mm wall=")); Serial.print(p.sideWallMaxMm);
  Serial.print(F("mm side=")); Serial.print(p.singleWallMm);
  Serial.println(F("mm"));

  Serial.println(F("--- Turn & Lane-Change Params (L=290 W=290 recess=20mm) ---"));
  Serial.print(F("  tpwm=")); Serial.print(mp.turnMaxPwm);
  Serial.print(F(" tmin=")); Serial.print(mp.turnMinPwm);
  Serial.print(F(" tkp=")); Serial.print(mp.turnKp, 2);
  Serial.print(F(" arc=")); Serial.print(mp.turnArcRatio, 2);
  Serial.print(F(" tms=")); Serial.println(mp.turnFallback90Ms);

  Serial.print(F("  cpwm=")); Serial.print(mp.crossPwm);
  Serial.print(F(" eout=")); Serial.print(mp.exitOuterWallMm);
  Serial.print(F("mm cout=")); Serial.print(mp.crossOuterWallMm);
  Serial.print(F("mm hout=")); Serial.print(mp.homeOuterWallMm);
  Serial.print(F("mm cridge=")); Serial.print(mp.crossRidgeMaxMm);
  Serial.print(F("mm copen=")); Serial.print(mp.crossOpenMinMm);
  Serial.print(F("mm cmm=")); Serial.print(mp.crossCenterMm);
  Serial.print(F("mm cmax=")); Serial.print(mp.crossMaxDistMm);
  Serial.print(F("mm hdist=")); Serial.print(mp.homeDistMm);
  Serial.println(F("mm\n"));
}

void printDistanceField(UltrasonicId id) {
  const auto& r = gUltrasonics.get(id);
  Serial.print(UltrasonicArray::sensorName(id));
  Serial.print('=');
  if (r.valid) {
    Serial.print(r.filteredMm);
  } else {
    Serial.print(F("---"));
  }
}

void printTelemetry(uint32_t nowMs) {
  const auto& st = gTracker.status();
  Serial.print('[');
  if (gMission.isActive()) {
    Serial.print(F("M:"));
    Serial.print(MissionController::stateName(gMission.state()));
    if (gMission.state() == MS_CROSS_RIDGE) {
      Serial.print(':');
      Serial.print(MissionController::crossPhaseName(gMission.crossPhase()));
    } else if (gMission.totalLanes() > 0) {
      Serial.print(' ');
      Serial.print(gMission.currentLane());
      Serial.print('/');
      Serial.print(gMission.totalLanes());
    }
  } else {
    Serial.print(CorridorTracker::modeName(st.mode));
    Serial.print('|');
    Serial.print(CorridorTracker::wallModeName(st.wallMode));
  }
  Serial.print(F("] "));

  printDistanceField(US_FRONT); Serial.print(' ');
  printDistanceField(US_REAR);  Serial.print(' ');
  printDistanceField(US_LEFT);  Serial.print(' ');
  printDistanceField(US_RIGHT);

  Serial.print(F(" | Y="));
  if (gImu.isOnline(nowMs)) {
    Serial.print(gImu.yawDeg(), 1);
  } else {
    Serial.print(F("OFF"));
  }

  Serial.print(F(" | err=")); Serial.print(st.errMm);
  Serial.print(F(" | L=")); Serial.print(gMotors.getCommandPwm(WHEEL_FL));
  Serial.print(F(" R=")); Serial.print(gMotors.getCommandPwm(WHEEL_FR));
  if (gEncoders.anyActivity()) {
    Serial.print(F(" | V=")); Serial.print(gEncoders.avgSpeedMmPerSec(), 0);
    Serial.print(F("mm/s D=")); Serial.print(gEncoders.avgDistanceMm(), 0);
    Serial.print(F("mm"));
  }
  const auto& obs = harvestFrame(nowMs);
  Serial.print(F(" | HV mm=")); Serial.print(gHarvest.laneDistanceMm(), 0);
  Serial.print(' '); Serial.print(HarvestRun::stateName(gHarvest.state()));
  Serial.print(F(" seq="));
  if (obs.received) {
    Serial.print(obs.seq);
    Serial.print(obs.stopMode ? F(" HV2") : F(" HV1"));
    Serial.print(F(" near=")); Serial.print(obs.nearFruit);
    Serial.print(F(" target=")); Serial.print(obs.target);
    Serial.print(F(" align=")); Serial.print(obs.aligned);
    if (obs.hasErr) {
      Serial.print(F(" errPx=")); Serial.print(obs.errPx);
    }
    Serial.print(F(" age=")); Serial.print(nowMs - obs.rxMs);
  } else {
    Serial.print(F("---"));
  }
  if (gDualLane) {
    Serial.print(F(" | lane="));
    Serial.print(gEncoders.avgDistanceMm() - gDualStartMm, 0);
    Serial.print(gDualHarvest.slow() ? F(" slow") : F(" clear"));
    for (uint8_t side = 0; side < 2; ++side) {
      const auto& camera = sideFrame(side);
      Serial.print(side == 0 ? F(" L:") : F(" R:"));
      Serial.print(gDualHarvest.occupied(side));
      Serial.print('/');
      Serial.print(camera.target);
      Serial.print('/');
      Serial.print(camera.aligned);
      Serial.print('/');
      Serial.print(nowMs - camera.rxMs);
    }
  }
  Serial.println();
}

void printEncoderSummary() {
  Serial.println(F("\n--- 4-Wheel Encoders (AB x4, PCINT2 A8-A15) ---"));
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    WheelId w = static_cast<WheelId>(i);
    Serial.print(F("  "));
    Serial.print(MotorDriver::wheelName(w));
    Serial.print(F(": cnt=")); Serial.print(gEncoders.counts(w));
    Serial.print(F("  dist=")); Serial.print(gEncoders.distanceMm(w), 1);
    Serial.print(F(" mm  spd=")); Serial.print(gEncoders.speedMmPerSec(w), 1);
    Serial.println(F(" mm/s"));
  }
  Serial.print(F("  AVG: dist=")); Serial.print(gEncoders.avgDistanceMm(), 1);
  Serial.print(F(" mm  spd=")); Serial.print(gEncoders.avgSpeedMmPerSec(), 1);
  Serial.println(F(" mm/s"));
  Serial.print(F("  RAW PINK=0x")); Serial.print(gEncoders.rawPink(), HEX);
  Serial.print(F(" edges[A8..A15]="));
  for (uint8_t b = 0; b < 8; ++b) {
    Serial.print(gEncoders.rawPinEdges(b));
    if (b < 7) Serial.print(',');
  }
  Serial.println(F("\n"));
}

void toLowerStr(char* s) {
  for (; *s != '\0'; ++s) {
    *s = static_cast<char>(tolower(static_cast<unsigned char>(*s)));
  }
}

void handleWheelTest(char* argTarget, char* argPwm, char* argDur) {
  if (argTarget == nullptr || argPwm == nullptr) {
    Serial.println(F("[ERR] Usage: W <fl|rl|fr|rr|l|r|all> <pwm> [ms]"));
    return;
  }

  gMission.abort();
  toLowerStr(argTarget);
  int16_t pwm = static_cast<int16_t>(atoi(argPwm));
  uint32_t durMs = (argDur != nullptr) ? static_cast<uint32_t>(atol(argDur)) : TEST_DEFAULT_DUR_MS;
  if (durMs == 0 || durMs > 10000UL) {
    durMs = TEST_DEFAULT_DUR_MS;
  }

  gMotors.stopAll();
  bool matched = true;
  if (strcmp(argTarget, "fl") == 0) {
    gMotors.setWheel(WHEEL_FL, pwm);
  } else if (strcmp(argTarget, "rl") == 0) {
    gMotors.setWheel(WHEEL_RL, pwm);
  } else if (strcmp(argTarget, "fr") == 0) {
    gMotors.setWheel(WHEEL_FR, pwm);
  } else if (strcmp(argTarget, "rr") == 0) {
    gMotors.setWheel(WHEEL_RR, pwm);
  } else if (strcmp(argTarget, "l") == 0) {
    gMotors.setLeftRight(pwm, 0);
  } else if (strcmp(argTarget, "r") == 0) {
    gMotors.setLeftRight(0, pwm);
  } else if (strcmp(argTarget, "all") == 0) {
    gMotors.setLeftRight(pwm, pwm);
  } else {
    matched = false;
  }

  if (!matched) {
    Serial.println(F("[ERR] Unknown wheel target. Use: fl rl fr rr l r all"));
    return;
  }

  gTracker.startManualTest(millis(), durMs);
  Serial.print(F("[TEST] target=")); Serial.print(argTarget);
  Serial.print(F(" pwm=")); Serial.print(pwm);
  Serial.print(F(" dur=")); Serial.print(durMs);
  Serial.println(F(" ms (send X or Space to stop early)"));
}

void handleScaleWheel(char* argWheel, char* argVal) {
  if (argWheel == nullptr || argVal == nullptr) {
    Serial.println(F("[ERR] Usage: SCALE <fl|rl|fr|rr> <0.50..1.30>"));
    return;
  }
  toLowerStr(argWheel);
  float val = constrain(static_cast<float>(atof(argVal)), 0.50f, 1.30f);
  WheelId w = WHEEL_COUNT;
  if (strcmp(argWheel, "fl") == 0) w = WHEEL_FL;
  else if (strcmp(argWheel, "rl") == 0) w = WHEEL_RL;
  else if (strcmp(argWheel, "fr") == 0) w = WHEEL_FR;
  else if (strcmp(argWheel, "rr") == 0) w = WHEEL_RR;

  if (w == WHEEL_COUNT) {
    Serial.println(F("[ERR] Unknown wheel. Use: fl rl fr rr"));
    return;
  }
  gMotors.params().scale[w] = val;
  Serial.print(F("[SCALE] ")); Serial.print(MotorDriver::wheelName(w));
  Serial.print(F(" = ")); Serial.println(val, 2);
}

void handleSetParam(char* key, char* valStr) {
  if (key == nullptr || valStr == nullptr) {
    Serial.println(F("[ERR] Usage: SET <key> <val> (send H to list keys)"));
    return;
  }

  toLowerStr(key);
  auto& mp0 = gMotors.params();
  auto& p = gTracker.params();
  auto& mp = gMission.params();

  if (strcmp(key, "kp") == 0) {
    p.kp = static_cast<float>(atof(valStr));
  } else if (strcmp(key, "kd") == 0) {
    p.kd = static_cast<float>(atof(valStr));
  } else if (strcmp(key, "ykp") == 0) {
    p.kpYawHold = static_cast<float>(atof(valStr));
  } else if (strcmp(key, "spd") == 0) {
    p.basePwm = constrain(atoi(valStr), 0, MOTOR_PWM_MAX);
  } else if (strcmp(key, "slow") == 0) {
    p.slowPwm = constrain(atoi(valStr), 0, MOTOR_PWM_MAX);
  } else if (strcmp(key, "stop") == 0) {
    p.frontStopMm = static_cast<uint16_t>(max(30, atoi(valStr)));
  } else if (strcmp(key, "rstop") == 0) {
    p.rearStopMm = static_cast<uint16_t>(max(30, atoi(valStr)));
  } else if (strcmp(key, "wall") == 0) {
    p.sideWallMaxMm = static_cast<uint16_t>(max(80, atoi(valStr)));
  } else if (strcmp(key, "side") == 0) {
    p.singleWallMm = static_cast<uint16_t>(max(30, atoi(valStr)));
  } else if (strcmp(key, "steer") == 0) {
    p.maxSteerPwm = constrain(atoi(valStr), 0, MOTOR_PWM_MAX);
  } else if (strcmp(key, "tpwm") == 0) {
    mp.turnMaxPwm = constrain(atoi(valStr), 0, MOTOR_PWM_MAX);
  } else if (strcmp(key, "tmin") == 0) {
    mp.turnMinPwm = constrain(atoi(valStr), 0, MOTOR_PWM_MAX);
  } else if (strcmp(key, "tkp") == 0) {
    mp.turnKp = static_cast<float>(atof(valStr));
  } else if (strcmp(key, "arc") == 0) {
    mp.turnArcRatio = constrain(static_cast<float>(atof(valStr)), 0.0f, 0.70f);
  } else if (strcmp(key, "tms") == 0) {
    mp.turnFallback90Ms = static_cast<uint16_t>(constrain(atoi(valStr), 100, 3000));
  } else if (strcmp(key, "cpwm") == 0) {
    mp.crossPwm = constrain(atoi(valStr), 0, MOTOR_PWM_MAX);
  } else if (strcmp(key, "eout") == 0) {
    mp.exitOuterWallMm = static_cast<uint16_t>(max(40, atoi(valStr)));
  } else if (strcmp(key, "cout") == 0) {
    mp.crossOuterWallMm = static_cast<uint16_t>(max(40, atoi(valStr)));
  } else if (strcmp(key, "hout") == 0) {
    mp.homeOuterWallMm = static_cast<uint16_t>(max(40, atoi(valStr)));
  } else if (strcmp(key, "cridge") == 0) {
    mp.crossRidgeMaxMm = static_cast<uint16_t>(max(100, atoi(valStr)));
  } else if (strcmp(key, "copen") == 0) {
    mp.crossOpenMinMm = static_cast<uint16_t>(max(150, atoi(valStr)));
  } else if (strcmp(key, "cmm") == 0) {
    mp.crossCenterMm = static_cast<uint16_t>(constrain(atoi(valStr), 20, 400));
  } else if (strcmp(key, "cmax") == 0) {
    mp.crossMaxDistMm = static_cast<uint16_t>(constrain(atoi(valStr), 300, 1200));
  } else if (strcmp(key, "ccent") == 0) {
    mp.crossCenterMs = static_cast<uint16_t>(constrain(atoi(valStr), 100, 4000));
  } else if (strcmp(key, "hdist") == 0) {
    mp.homeDistMm = static_cast<uint16_t>(constrain(atoi(valStr), 100, 2000));
  } else if (strcmp(key, "home") == 0) {
    mp.homeDriveMs = static_cast<uint16_t>(constrain(atoi(valStr), 300, 10000));
  } else if (strcmp(key, "vpid") == 0) {
    mp0.velPidEnabled = (atoi(valStr) != 0);
    gMotors.resetVelocityPid();
  } else if (strcmp(key, "vkp") == 0) {
    mp0.velKp = static_cast<float>(atof(valStr));
  } else if (strcmp(key, "vki") == 0) {
    mp0.velKi = static_cast<float>(atof(valStr));
  } else if (strcmp(key, "vmax") == 0) {
    mp0.maxSpeedMmS = constrain(static_cast<float>(atof(valStr)), 100.0f, 1000.0f);
  } else {
    Serial.println(F("[ERR] Unknown param key."));
    return;
  }

  Serial.print(F("[SET] ")); Serial.print(key);
  Serial.print(F(" = ")); Serial.println(valStr);
}

void runPinVoltageDiag() {
  cancelAll();
  PCICR &= ~(1 << PCIE2);
  for (uint8_t p = A8; p <= A15; ++p) {
    pinMode(p, INPUT);  // 关闭内部上拉，测真实引脚电平
  }

  uint16_t minVal[8];
  uint16_t maxVal[8];
  for (uint8_t i = 0; i < 8; ++i) {
    minVal[i] = 1023;
    maxVal[i] = 0;
  }

  Serial.println(F("[DIAG] Spinning all wheels at PWM=150 for 1000 ms, sampling A8..A15 voltage (no pullup)..."));
  gMotors.setLeftRight(150, 150);
  uint32_t startMs = millis();
  while ((millis() - startMs) < 1000UL) {
    for (uint8_t i = 0; i < 8; ++i) {
      uint16_t v = static_cast<uint16_t>(analogRead(A8 + i));
      if (v < minVal[i]) minVal[i] = v;
      if (v > maxVal[i]) maxVal[i] = v;
    }
  }
  gMotors.stopAll();

  Serial.println(F("--- A8..A15 Voltage Range (mV, no pullup) ---"));
  for (uint8_t i = 0; i < 8; ++i) {
    uint16_t minMv = static_cast<uint16_t>((static_cast<uint32_t>(minVal[i]) * 5000UL) / 1023UL);
    uint16_t maxMv = static_cast<uint16_t>((static_cast<uint32_t>(maxVal[i]) * 5000UL) / 1023UL);
    Serial.print(F("  A")); Serial.print(8 + i);
    Serial.print(F(": min=")); Serial.print(minMv);
    Serial.print(F(" mV  max=")); Serial.print(maxMv);
    Serial.println(F(" mV"));
  }
  gEncoders.begin();
}

void processCommandLine(char* line) {
  char* tok0 = strtok(line, " \t");
  if (tok0 == nullptr) {
    return;
  }
  toLowerStr(tok0);
  uint32_t nowMs = millis();

  if (strcmp(tok0, "x") == 0 || strcmp(tok0, "stop") == 0) {
    cancelAll();
    Serial.println(F("[CMD] STOP"));
  } else if (strcmp(tok0, "hv") == 0) {
    char* action = strtok(nullptr, " \t");
    if (action != nullptr) {
      toLowerStr(action);
      if (strcmp(action, "lane") == 0) {
        armStopLane(nowMs);
        return;
      }
      if (strcmp(action, "dual") == 0) {
        armDualLane(nowMs);
        return;
      }
      if (strcmp(action, "align") == 0) {
        char* pwmStr = strtok(nullptr, " 	");
        char* distStr = strtok(nullptr, " 	");
        const long pwm = pwmStr ? atol(pwmStr) : 30L;
        const long dist = distStr ? atol(distStr) : 1200L;
        if (pwm < 15 || pwm > 80 || dist < 100 || dist > 2500) {
          Serial.println(F("Usage: HV ALIGN [pwm 15..80, def 30] [max mm 100..2500, def 1200]"));
          return;
        }
        if (!HARVEST_WORK_READY) {
          Serial.println(F("[HV_ALIGN] Servo angles unset"));
          return;
        }
        const auto& frame = harvestFrame(nowMs);
        if (!stopCameraFresh(frame, nowMs)) {
          Serial.println(F("[HV_ALIGN] No fresh HV2/HV3 frames on camera"));
          return;
        }
        cancelAll();
        gServos.retractAt(HARVEST_WORK_SERVO_CHANNEL, HARVEST_WORK_HOME_DEG);
        gAlignScanPwm = static_cast<int16_t>(pwm);
        gAlignStartMm = gEncoders.avgDistanceMm();
        gAlignMaxMm = static_cast<float>(dist);
        gAlignState = HA_SCAN;
        gAlignStateMs = nowMs;
        gTracker.setHarvestSpeedCap(gAlignScanPwm);
        gTracker.setSingleLaneRawEnd(true);
        gTracker.startForward(nowMs);
        Serial.print(F("[HV_ALIGN] Start see-stop-align-strike (pwm="));
        Serial.print(gAlignScanPwm);
        Serial.print(F(", maxMm="));
        Serial.print(dist);
        Serial.println(')');
        return;
      }
      if (strcmp(action, "hit") == 0) {
        if (!HARVEST_WORK_READY) {
          Serial.println(F("[HV_HIT] Servo angles unset"));
          return;
        }
        cancelAll();
        gTracker.stop();
        gServos.retractAt(HARVEST_WORK_SERVO_CHANNEL, HARVEST_WORK_HOME_DEG);
        gHarvestWatch = true;
        gHarvestWatchHasSeq = false;
        gHarvestWatchStreak = 0;
        gHarvestWatchTarget = 'N';
        gHarvestWatchStartMs = nowMs;
        Serial.println(F("[HV_HIT] Stationary see-and-strike armed (wheels IDLE). Waiting for HV2 aligned..."));
        return;
      }
    }
    char* pwmStr = strtok(nullptr, " \t");
    char* distStr = strtok(nullptr, " \t");
    if (action != nullptr) toLowerStr(action);
    const long pwm = pwmStr ? atol(pwmStr) : HARVEST_SCAN_PWM;
    const long dist = distStr ? atol(distStr) : 1200L;
    if (action == nullptr || strcmp(action, "run") != 0 ||
        pwm < 1 || pwm > 80 || dist < 50 || dist > 2500) {
      Serial.println(F("Usage: HV HIT | HV LANE | HV DUAL | HV RUN [pwm 1..80, def 32] [max mm 50..2500, def 1200]"));
      return;
    }
    const auto& frame = harvestFrame(nowMs);
    if (!stopCameraFresh(frame, nowMs)) {
      Serial.println(F("[HV] No fresh HV2 frames on the configured camera"));
      return;
    }
    cancelAll();
    gHarvestTrialStation = {0, 0, static_cast<float>(dist)};
    gHarvestTrialPwm = static_cast<int16_t>(pwm);
    gHarvestTrial = true;
    if (HARVEST_WORK_READY) {
      gServos.retractAt(HARVEST_WORK_SERVO_CHANNEL, HARVEST_WORK_HOME_DEG);
    }
    gTracker.setHarvestSpeedCap(gHarvestTrialPwm);
    gTracker.setSingleLaneRawEnd(true);
    gTracker.startForward(nowMs);
    Serial.print(F("[HV] Stop-and-strike trial for one tree (pwm="));
    Serial.print(gHarvestTrialPwm);
    Serial.print(F(", maxMm="));
    Serial.print(dist);
    Serial.println(')');
  } else if (strcmp(tok0, "g") == 0) {
    cancelAll();
    gTracker.startForward(nowMs);
    Serial.println(F("[CMD] START FORWARD TRACKING"));
  } else if (strcmp(tok0, "b") == 0) {
    cancelAll();
    gTracker.startReverse(nowMs);
    Serial.println(F("[CMD] START REVERSE TRACKING"));
  } else if (strcmp(tok0, "d") == 0) {
    char* t1 = strtok(nullptr, " \t");
    if (t1 == nullptr) {
      Serial.println(F("[ERR] Usage: D <mm> (e.g. D 500 or D -300)"));
      return;
    }
    int16_t mm = static_cast<int16_t>(constrain(atoi(t1), -3000, 3000));
    cancelAll();
    gMission.startDriveDistanceMm(mm, nowMs);
  } else if (strcmp(tok0, "lt") == 0) {
    // 地面直线+转弯+直线综合测试：LT [第1段mm] [L|R] [第2段mm] [A]
    // 默认无参数：直行 800mm -> 原地右转 90° -> 直行 800mm（末尾加 A 则改为弧线 90° 转）
    char* t1 = strtok(nullptr, " \t");
    char* t2 = strtok(nullptr, " \t");
    char* t3 = strtok(nullptr, " \t");
    char* t4 = strtok(nullptr, " \t");
    int16_t d1 = (t1 != nullptr) ? static_cast<int16_t>(constrain(atoi(t1), 100, 3000)) : 800;
    bool turnLeft = false;
    if (t2 != nullptr) {
      toLowerStr(t2);
      turnLeft = (t2[0] == 'l');
    }
    int16_t d2 = (t3 != nullptr) ? static_cast<int16_t>(constrain(atoi(t3), 100, 3000)) : d1;
    int8_t arcSign = 0;
    if (t4 != nullptr) {
      toLowerStr(t4);
      if (t4[0] == 'a' || t4[0] == '1') {
        arcSign = +1;
      }
    }
    cancelAll();
    gMission.startLTest(d1, turnLeft, d2, arcSign, nowMs);
  } else if (strcmp(tok0, "tl") == 0) {
    cancelAll();
    gMission.startTurn90(true, 0, nowMs);
  } else if (strcmp(tok0, "tr") == 0) {
    cancelAll();
    gMission.startTurn90(false, 0, nowMs);
  } else if (strcmp(tok0, "al") == 0) {
    cancelAll();
    gMission.startTurn90(true, +1, nowMs);
  } else if (strcmp(tok0, "ar") == 0) {
    cancelAll();
    gMission.startTurn90(false, +1, nowMs);
  } else if (strcmp(tok0, "ul") == 0) {
    cancelAll();
    gMission.startLaneChange(true, nowMs);
  } else if (strcmp(tok0, "ur") == 0) {
    cancelAll();
    gMission.startLaneChange(false, nowMs);
  } else if (strcmp(tok0, "sc") == 0) {
    cancelAll();
    gMission.startStrafeCrossTest(nowMs);
  } else if (strcmp(tok0, "m") == 0) {
    cancelAll();
    char* t1 = strtok(nullptr, " \t");
    char* t2 = strtok(nullptr, " \t");
    uint8_t lanes = (t1 != nullptr) ? static_cast<uint8_t>(constrain(atoi(t1), 1, 14)) : 7;
    bool firstLeft = true;
    if (t2 != nullptr) {
      toLowerStr(t2);
      firstLeft = (t2[0] != 'r');
    }
    gMission.startSnakeMission(lanes, firstLeft, nowMs);
  } else if (strcmp(tok0, "f") == 0) {
    char* t1 = strtok(nullptr, " \t");
    uint8_t lanes = (t1 != nullptr) ? static_cast<uint8_t>(constrain(atoi(t1), 1, 14)) : AUTO_START_LANES;
    armFullMatch(lanes, 0, nowMs);
  } else if (strcmp(tok0, "save") == 0) {
    Storage::saveParams(gMotors.params(), gTracker.params(), gMission.params());
    Serial.println(F("[CFG] Saved motor, tracker & mission params to EEPROM."));
  } else if (strcmp(tok0, "load") == 0) {
    if (Storage::loadParams(gMotors.params(), gTracker.params(), gMission.params())) {
      gMotors.resetVelocityPid();
      Serial.println(F("[CFG] Reloaded params from EEPROM."));
    } else {
      Serial.println(F("[CFG] No valid saved params in EEPROM."));
    }
  } else if (strcmp(tok0, "resetcfg") == 0) {
    Storage::clearSavedParams();
    gMotors.params() = MotorParams{};
    gMotors.resetVelocityPid();
    gTracker.params() = TrackerParams{};
    gMission.params() = MissionParams{};
    Serial.println(F("[CFG] Cleared EEPROM and restored compiled defaults."));
  } else if (strcmp(tok0, "u") == 0) {
    gStreamTelemetry = !gStreamTelemetry;
    Serial.print(F("[CMD] Telemetry "));
    Serial.println(gStreamTelemetry ? F("ON") : F("OFF"));
  } else if (strcmp(tok0, "z") == 0) {
    gImu.zeroYaw();
    Serial.println(F("[IMU] Yaw zeroed -> 0.0 deg"));
  } else if (strcmp(tok0, "i") == 0) {
    gMission.abort();
    gImu.dumpRawHex(1000);
  } else if (strcmp(tok0, "cal") == 0) {
    gMission.abort();
    gImu.sendCalibrateImu(true);
    Serial.println(F("[IMU] Sent calibrate command (keep robot flat & still)."));
  } else if (strcmp(tok0, "ver") == 0) {
    gImu.sendRequestVersion();
    Serial.println(F("[IMU] Requested firmware version."));
  } else if (strcmp(tok0, "rate") == 0) {
    char* t1 = strtok(nullptr, " \t");
    if (t1 == nullptr) {
      Serial.println(F("[ERR] Usage: RATE <10..100>"));
      return;
    }
    uint8_t hz = static_cast<uint8_t>(constrain(atoi(t1), 10, 100));
    gImu.sendSetRateHz(hz);
    Serial.print(F("[IMU] Set output rate -> "));
    Serial.print(hz);
    Serial.println(F(" Hz"));
  } else if (strcmp(tok0, "baud") == 0) {
    char* t1 = strtok(nullptr, " \t");
    if (t1 == nullptr) {
      Serial.println(F("[ERR] Usage: BAUD <9600|115200>"));
      return;
    }
    uint32_t b = static_cast<uint32_t>(atol(t1));
    if (b < 1200UL || b > 921600UL) {
      Serial.println(F("[ERR] Invalid baud rate."));
      return;
    }
    gImu.setBaud(b);
    Serial.print(F("[IMU] Serial1 baud -> "));
    Serial.println(b);
  } else if (strcmp(tok0, "e") == 0) {
    printEncoderSummary();
  } else if (strcmp(tok0, "diag") == 0) {
    runPinVoltageDiag();
  } else if (strcmp(tok0, "ec") == 0) {
    gEncoders.reset();
    Serial.println(F("[ENC] Cleared all 4 wheel encoder counts to 0."));
  } else if (strcmp(tok0, "p") == 0) {
    printConfigSummary();
  } else if (strcmp(tok0, "h") == 0 || strcmp(tok0, "?") == 0) {
    printHelp();
  } else if (strcmp(tok0, "w") == 0) {
    char* t1 = strtok(nullptr, " \t");
    char* t2 = strtok(nullptr, " \t");
    char* t3 = strtok(nullptr, " \t");
    handleWheelTest(t1, t2, t3);
  } else if (strcmp(tok0, "st") == 0) {
    char* t1 = strtok(nullptr, " \t");
    char* t2 = strtok(nullptr, " \t");
    if (t1 == nullptr) {
      Serial.println(F("[ERR] Usage: ST <pwm> [ms] (+pwm=RIGHT, -pwm=LEFT, e.g. ST 85 600)"));
      return;
    }
    int16_t pwm = static_cast<int16_t>(constrain(atoi(t1), -MOTOR_PWM_MAX, MOTOR_PWM_MAX));
    uint32_t durMs = (t2 != nullptr) ? static_cast<uint32_t>(constrain(atol(t2), 100, 4000)) : 600UL;
    cancelAll();
    gMotors.setMecanum(0, pwm, 0);
    gTracker.startManualTest(nowMs, durMs);
    Serial.print(F("[STRAFE] pwm=")); Serial.print(pwm);
    Serial.print(F(" (")); Serial.print((pwm >= 0) ? F("RIGHT") : F("LEFT"));
    Serial.print(F(") dur=")); Serial.print(durMs); Serial.println(F(" ms"));
  } else if (strcmp(tok0, "sv") == 0) {
    if (gDualLane || gStopLane || gHarvestTrial || gHarvestStrikeChannel >= 0) {
      Serial.println(F("[HV] Stop the harvest run before using SV manual commands"));
      return;
    }
    // 四路击打舵机控制（LD=32左低, RD=33右低, LU=34左高, RU=35右高）：
    //   SV HOME / SV IN           -> 四路错峰全部贴身收回 (LD=30, RD=150, LU=150, RU=30)
    //   SV OUT <ld|rd|lu|ru|all>  -> 按标定方向外扩 120° 至击打位
    //   SV HIT <ld|rd|lu|ru>      -> 单路快速外扩 120° 击打并自动收回
    //   SV ZERO                   -> 四路错峰全归 90° 中位
    //   SV OFF                    -> 断力释放全部 4 路 PWM
    //   SV <ld|rd|lu|ru|32..35> <0..180> -> 转到指定角度
    char* t1 = strtok(nullptr, " \t");
    char* t2 = strtok(nullptr, " \t");
    if (t1 == nullptr) {
      gServos.startTestSweep(-1, nowMs);
      return;
    }
    toLowerStr(t1);
    if (strcmp(t1, "test") == 0) {
      gServos.startTestSweep(-1, nowMs);
      return;
    }
    if (strcmp(t1, "home") == 0 || strcmp(t1, "in") == 0) {
      if (t2 != nullptr) {
        toLowerStr(t2);
        int8_t idx = ServoController::resolveName(t2);
        if (idx >= 0) {
          gServos.retract(static_cast<uint8_t>(idx));
          return;
        }
      }
      gServos.retractAll(200);
      Serial.println(F("[SERVO] 全部 4 路已贴身收回"));
      return;
    }
    if (strcmp(t1, "out") == 0) {
      if (t2 == nullptr) {
        Serial.println(F("[ERR] Usage: SV OUT <ld|rd|lu|ru|all>"));
        return;
      }
      toLowerStr(t2);
      if (strcmp(t2, "all") == 0) {
        for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
          gServos.extend(i);
          if ((i + 1) < SERVO_COUNT) delay(200);
        }
        return;
      }
      int8_t idx = ServoController::resolveName(t2);
      if (idx >= 0) {
        gServos.extend(static_cast<uint8_t>(idx));
      } else {
        Serial.println(F("[ERR] Unknown servo. Use ld|rd|lu|ru|32..35|all"));
      }
      return;
    }
    if (strcmp(t1, "hitl") == 0) {
      gServos.triggerStrikeAt(
          HARVEST_WORK_SERVO_CHANNEL, HARVEST_WORK_LOW_DEG, HARVEST_WORK_HOME_DEG, nowMs);
      return;
    }
    if (strcmp(t1, "hith") == 0) {
      gServos.triggerStrikeAt(
          HARVEST_WORK_SERVO_CHANNEL, HARVEST_WORK_HIGH_DEG, HARVEST_WORK_HOME_DEG, nowMs);
      return;
    }
    if (strcmp(t1, "hit") == 0) {
      if (t2 == nullptr) {
        Serial.println(F("[ERR] Usage: SV HIT <ld|rd|lu|ru|32..35>"));
        return;
      }
      toLowerStr(t2);
      int8_t idx = ServoController::resolveName(t2);
      if (idx >= 0) {
        gServos.triggerStrike(static_cast<uint8_t>(idx), nowMs);
      } else {
        Serial.println(F("[ERR] Unknown servo. Use ld|rd|lu|ru|32..35"));
      }
      return;
    }
    if (strcmp(t1, "zero") == 0 || strcmp(t1, "center") == 0) {
      gServos.setAllStaggered(SERVO_CENTER_DEG, 250);
      Serial.println(F("[SERVO] 全部 4 路已错峰归中位 90°"));
      return;
    }
    if (strcmp(t1, "off") == 0 || strcmp(t1, "detach") == 0) {
      gServos.detachAll();
      Serial.println(F("[SERVO] 已断开 LD(32)/RD(33)/LU(34)/RU(35) 全部 PWM 信号（断力释放）"));
      return;
    }
    if (strcmp(t1, "all") == 0) {
      if (t2 == nullptr) {
        gServos.startTestSweep(-1, nowMs);
      } else {
        uint8_t deg = static_cast<uint8_t>(constrain(atoi(t2), 0, 180));
        gServos.setAllStaggered(deg, 250);
      }
      return;
    }
    int8_t idx = ServoController::resolveName(t1);
    if (idx < 0) {
      Serial.println(F("[ERR] Usage: SV HOME | SV OUT <ch> | SV HIT <ch> | SV OFF | SV <ch> <deg>"));
      return;
    }
    if (t2 == nullptr) {
      gServos.startTestSweep(idx, nowMs);
      return;
    }
    toLowerStr(t2);
    if (strcmp(t2, "test") == 0) {
      gServos.startTestSweep(idx, nowMs);
    } else {
      uint8_t deg = static_cast<uint8_t>(constrain(atoi(t2), 0, 180));
      gServos.stopTest();
      gServos.setAngle(static_cast<uint8_t>(idx), deg);
      Serial.print(F("[SERVO] "));
      Serial.print(ServoController::nameOf(static_cast<uint8_t>(idx)));
      Serial.print(F(" -> "));
      Serial.print(deg);
      Serial.println(F(" deg"));
    }
  } else if (strcmp(tok0, "mv") == 0) {
    gOpenMv.printSummary(nowMs);
  } else if (strcmp(tok0, "mv1") == 0) {
    gMission.abort();
    gOpenMv.testOnSerial1(2000, gImu.baud());
  } else if (strcmp(tok0, "mvraw") == 0) {
    gMission.abort();
    gOpenMv.dumpRawBoth(1500);
  } else if (strcmp(tok0, "mvlog") == 0) {
    gOpenMv.setStreamLog(!gOpenMv.streamLog());
    Serial.print(F("[MV] 实时帧打印 "));
    Serial.println(gOpenMv.streamLog() ? F("ON") : F("OFF"));
  } else if (strcmp(tok0, "scale") == 0) {
    char* t1 = strtok(nullptr, " \t");
    char* t2 = strtok(nullptr, " \t");
    handleScaleWheel(t1, t2);
  } else if (strcmp(tok0, "set") == 0) {
    char* t1 = strtok(nullptr, " \t");
    char* t2 = strtok(nullptr, " \t");
    handleSetParam(t1, t2);
  } else {
    Serial.print(F("[ERR] Unknown command: "));
    Serial.println(tok0);
  }
}

void pollSerial() {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());

    // 空格无需回车直接急停
    if (c == ' ' && gCmdLen == 0) {
      cancelAll();
      Serial.println(F("[E-STOP] Space received -> motors stopped."));
      continue;
    }

    if (c == '\r' || c == '\n') {
      if (gCmdLen > 0) {
        gCmdBuf[gCmdLen] = '\0';
        processCommandLine(gCmdBuf);
        gCmdLen = 0;
      }
      continue;
    }

    if (gCmdLen < (kCmdBufSize - 1)) {
      gCmdBuf[gCmdLen++] = c;
    } else {
      gCmdLen = 0;
    }
  }
}

void pollStartButton(uint32_t nowMs) {
  if (!ENABLE_START_BUTTON) {
    return;
  }

  bool raw = digitalRead(PIN_START_BTN);
  if (raw != gBtnLastRaw) {
    gBtnLastRaw = raw;
    gBtnLastChangeMs = nowMs;
  }

  if ((nowMs - gBtnLastChangeMs) >= BTN_DEBOUNCE_MS && raw != gBtnStable) {
    gBtnStable = raw;
    if (gBtnStable == LOW) {
      // 按下触发：运行/倒计时中则急停，空闲则倒计时发车
      if (gArmedCountdown || gMission.isActive() || gTracker.status().mode != MODE_IDLE) {
        cancelAll();
        Serial.println(F("[BTN] Pressed while active -> EMERGENCY STOP."));
      } else if (gLaunchMode == 6) {
        armStopLane(nowMs);
      } else if (gLaunchMode == 5) {
        armDualLane(nowMs);
      } else {
        armFullMatch(AUTO_START_LANES, BTN_START_DELAY_MS, nowMs);
      }
    }
  }
}

void updateStatusLed(uint32_t nowMs) {
  bool ledOn = false;
  if (gArmedCountdown) {
    ledOn = ((nowMs / 80UL) % 2UL) == 0;  // 倒计时急闪
  } else if (gMission.isActive() || gTracker.status().mode != MODE_IDLE) {
    ledOn = true;  // 运行中常亮
  } else if (gImu.isOnline(nowMs)) {
    ledOn = ((nowMs / 500UL) % 2UL) == 0;  // 待机且 IMU 就绪：慢闪
  } else {
    ledOn = ((nowMs / 150UL) % 2UL) == 0;  // 待机但 IMU 未在线：较快闪提醒
  }
  digitalWrite(LED_BUILTIN, ledOn ? HIGH : LOW);
}

}  // namespace

// ============================================================================
// 上电初始化：先确保四路电机停机，再初始化传感器、加载 EEPROM 参数并打印配置
// ============================================================================
void setup() {
  gMotors.begin();  // 第一时间确保四路电机停机，防止上电乱动
  const uint32_t bootMs = millis();
#if defined(HARVEST_STOP_LANE_AUTOSTART)
  constexpr uint8_t autoStartMode = 6;
#elif defined(HARVEST_SINGLE_LANE_AUTOSTART)
  constexpr uint8_t autoStartMode = 5;
#else
  constexpr uint8_t autoStartMode = AUTO_START_MODE;
#endif
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  if (ENABLE_START_BUTTON) {
    pinMode(PIN_START_BTN, INPUT_PULLUP);
  }

  gUltrasonics.begin();
  gEncoders.begin();
  gImu.begin(IMU_BAUD_RATE);
  gOpenMv.begin(OPENMV_BAUD_RATE);
  gServos.begin();
  gTracker.begin(&gMotors, &gUltrasonics, &gImu);
  gMission.begin(&gMotors, &gUltrasonics, &gEncoders, &gImu, &gTracker, &gOpenMv);

  Serial.begin(SERIAL_BAUD_RATE);
  delay(200);

  // 若 EEPROM 中存有上次调试保存的有效参数（魔数+版本号+校验和匹配），则自动覆盖默认值
  if (Storage::loadParams(gMotors.params(), gTracker.params(), gMission.params())) {
    Serial.println(F("[CFG] Loaded saved params from EEPROM."));
  } else {
    Serial.println(F("[CFG] Using compiled default params (send SAVE after tuning)."));
  }

  printHelp();
  printConfigSummary();

  if (autoStartMode == 6) {
    armStopLane(bootMs);
  } else if (autoStartMode == 5) {
    armDualLane(bootMs);
  } else if (autoStartMode == 1) {
    armAutoLTest(AUTO_START_DELAY_MS, millis());
  } else if (autoStartMode == 2) {
    gServos.retractAll(150);  // 发车前先将 4 根击打杆锁死在竖直贴身位，防碰田垄/树枝
    armFullMatch(AUTO_START_LANES, AUTO_START_DELAY_MS, millis());
  } else if (autoStartMode == 3) {
    gArmedCountdown = true;
    gLaunchMode = 3;
    gLaunchAtMs = millis() + AUTO_START_DELAY_MS;
    Serial.print(F("[ARM] Standalone Servo Loop Test on D"));
    Serial.print(AUTO_SERVO_TEST_PIN);
    Serial.println(F(" starting in 1.5s... (motors stay IDLE)"));
  } else if (autoStartMode == 4) {
    gServos.retractAll(150);  // 发车前先收拢 4 根击打杆至竖直贴身位
    gArmedCountdown = true;
    gLaunchMode = 4;
    gLaunchAtMs = millis() + AUTO_START_DELAY_MS;
    Serial.print(F("[ARM] Single-lane corridor tracking starting in "));
    Serial.print(AUTO_START_DELAY_MS);
    Serial.println(F(" ms... (send X/Space to cancel)"));
  } else if (autoStartMode == 7) {
    gServos.retractAll(150);  // 发车前先收回 D35(150°)
    gArmedCountdown = true;
    gLaunchMode = 7;
    gLaunchAtMs = millis() + AUTO_START_DELAY_MS;
    Serial.print(F("[ARM] Single cross-ridge STRAFE test starting in "));
    Serial.print(AUTO_START_DELAY_MS);
    Serial.println(F(" ms... (send X/Space to cancel)"));
  } else {
    Serial.println(F("[BOOT] Motors IDLE. Send 'U' monitor, 'W' test wheels, 'LT' L-test, 'F' full match."));
  }
}

// ============================================================================
// 主循环：所有控制均为非阻塞状态机推进，保持高响应急停与稳定的传感器节拍
// ============================================================================
void loop() {
  // 1. 最高优先级：处理串口命令与空格急停
  pollSerial();

  uint32_t nowMs = millis();
  // 2. 实体启动/急停按键检测
  pollStartButton(nowMs);

  // 3. 倒计时到点后自动切入预约任务（1=L形测试，2=全程比赛，3=舵机循环，4=单垄居中循迹）
  if (gArmedCountdown && static_cast<int32_t>(nowMs - gLaunchAtMs) >= 0) {
    gArmedCountdown = false;
    if (gLaunchMode == 6) {
      startStopLane(nowMs);
    } else if (gLaunchMode == 5) {
      startDualLane(nowMs);
    } else if (gLaunchMode == 1) {
      gMission.startLTest(
          AUTO_LTEST_LEG1_MM, AUTO_LTEST_TURN_LEFT, AUTO_LTEST_LEG2_MM, AUTO_LTEST_ARC_SIGN, nowMs);
    } else if (gLaunchMode == 3) {
      int8_t idx = ServoController::resolveIndex(AUTO_SERVO_TEST_PIN);
      if (idx >= 0) {
        gServos.startLoopTest(static_cast<uint8_t>(idx), nowMs);
      }
    } else if (gLaunchMode == 4) {
      if (gImu.isOnline(nowMs)) {
        gImu.zeroYaw();
      }
      gTracker.startForward(nowMs);
      Serial.println(F("[TRACK] 启动脱机单垄居中循迹（双超声居中 + HWT101CT 锁直，到端头停稳）"));
    } else if (gLaunchMode == 7) {
      gMission.startStrafeCrossTest(nowMs);
    } else {
      gMission.startFullMatch(gLaunchLanes, nowMs);
    }
  }

  // 4. 超声测距前先排空 Serial1(陀螺仪) 与 Serial2/3(双 OpenMV)，防 64B 硬件接收缓冲溢出
  gImu.update(nowMs);
  gOpenMv.update(nowMs);

  // 5. 轮询 1 路超声波（每 28 ms 测 1 路，112 ms 完成 F->R->B->L 一轮）
  bool sampled = gUltrasonics.update(nowMs);

  nowMs = millis();
  // 6. 超声测距后立刻再排空一次全部硬件串口，并按 50 ms 节拍更新编码器速度/里程
  gImu.update(nowMs);
  gOpenMv.update(nowMs);
  gEncoders.update(nowMs);
  updateHarvest(nowMs);

  // 7. 若有新的超声采样（或处于手动限时测试），推进底盘循迹控制器
  if (sampled || gTracker.status().mode == MODE_MANUAL_TEST) {
    gTracker.update(nowMs);
  }
  if ((gDualLane || gStopLane) && gTracker.hasReachedEnd()) {
    finishHarvestLane(nowMs, true);
  }
  if (gLaneBraking && nowMs - gLaneBrakeMs >= HARVEST_END_BRAKE_MS) {
    gMotors.stopAll();
    gLaneBraking = false;
    const auto& front = gUltrasonics.get(US_FRONT);
    Serial.print(F("[LANE_TEST] After brake, front raw/filtered mm="));
    Serial.print(front.rawMm);
    Serial.print('/');
    Serial.println(front.filteredMm);
  }

  // 8. 推进全程任务状态机与三路舵机非阻塞测试状态机
  gMission.update(nowMs);
  gServos.update(nowMs);

  // 9. 按 50 ms 节拍运行四轮独立速度 PI 闭环，拉齐四轮转速与抗毛毯阻力
  gMotors.updateVelocityLoop(gEncoders, nowMs);

  // 10. 更新板载 LED 运行指示灯（待机慢闪 / IMU离线快闪 / 倒计时急闪 / 运行常亮）
  updateStatusLed(nowMs);

  // 11. 可选：按 150 ms 周期打印实时遥测（串口发送 U 开关）
  if (gStreamTelemetry && (nowMs - gLastTelemetryMs) >= TELEMETRY_INTERVAL_MS) {
    gLastTelemetryMs = nowMs;
    printTelemetry(nowMs);
  }
}
#endif  // CHASSIS_SLIM_ACTIVE
