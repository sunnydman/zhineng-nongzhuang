// ============================================================================
// 【正式比赛固件入口 (env:match)】精简快烧、零测试代码污染
//   - 调参只需改 include/tune_params.h；
//   - 硬件体检/测电机/测编码器请直接切换到 PlatformIO 的 [env:diag] 烧录！
//   - 串口精简指令：X/空格(急停) | F [垄数] | SC(单次平移) | U(遥测) | P/MV | SV home/hith/hitl/off
// ============================================================================
#include <Arduino.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "encoder_array.h"
#include "harvest_align.h"
#include "imu_serial.h"
#include "mission.h"
#include "motor_driver.h"
#include "openmv_serial.h"
#include "servo_controller.h"
#include "tracker.h"
#include "ultrasonic_array.h"

namespace {

MotorDriver gMotors;
UltrasonicArray gUltrasonics;
EncoderArray gEncoders;
ImuSerial gImu;
OpenMvManager gOpenMv;
CorridorTracker gTracker;
MissionController gMission;
ServoController gServos;
HarvestAlignController gHarvest;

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

void cancelAll() {
  gArmedCountdown = false;
  gMission.abort();
  gServos.stopTest();
  gHarvest.reset();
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
  Serial.print(F(" | HV=")); Serial.print(static_cast<uint8_t>(gHarvest.state()));
  const auto& obs = gHarvest.activeFrame(nowMs);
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

void printMatchStatus(uint32_t nowMs) {
  Serial.print(F("[BOOT] FW=")); Serial.print(F(FW_GIT_REV));
  Serial.print(F(" env=")); Serial.print(F(FW_ENV_NAME));
  Serial.print(F(" built=")); Serial.println(F(FW_BUILD_TIME));

  Serial.print(F("[MATCH] mode=")); Serial.print(AUTO_START_MODE);
  Serial.print(F(" hv=")); Serial.print(HARVEST_FULL_MATCH_ENABLED ? 1 : 0);
  Serial.print(F(" wall=")); Serial.print(DEFAULT_STRAFE_WALL_MM);
  Serial.print(F(" flat=")); Serial.print(DEFAULT_STRAFE_MAX_MM);
  Serial.print(F(" carpet=")); Serial.print(DEFAULT_STRAFE_CARPET_MAX_MM);
  Serial.print(F(" rstop=")); Serial.print(DEFAULT_REAR_STOP_MM);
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
    printMatchStatus(nowMs);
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
  gHarvest.begin(&gMotors, &gUltrasonics, &gEncoders, &gImu, &gOpenMv, &gTracker, &gMission, &gServos);

  Serial.begin(SERIAL_BAUD_RATE);
  delay(200);
  printMatchStatus(millis());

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
    Serial.println(F("[MATCH] IDLE (cmd: F / SC / U / P / MV / SV / X)"));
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

  gHarvest.update(nowMs);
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
