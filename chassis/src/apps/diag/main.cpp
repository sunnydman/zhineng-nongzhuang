// ============================================================================
// 【硬件体检与单步调试固件入口 (env:diag)】永远上电安全待机、绝不自启！
//   - 与比赛版 (env:match) 彻底隔离编译，完全共用同一套驱动和 tune_params.h；
//   - 用途：架空测电机/编码器、核对 4 路超声/陀螺仪/双 OpenMV、标定舵机和单步动作。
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

constexpr size_t kCmdBufSize = 48;
char gCmdBuf[kCmdBufSize];
size_t gCmdLen = 0;

void cancelAll() {
  gMission.abort();
  gServos.stopTest();
  gHarvest.reset();
}

void toLowerStr(char* s) {
  while (*s != '\0') {
    *s = static_cast<char>(tolower(static_cast<unsigned char>(*s)));
    s++;
  }
}

void printHelp() {
  Serial.println(F("\n=== [DIAG] 安全待机体检命令行 (115200) ==="));
  Serial.println(F("  X / 空格           : 立即急停"));
  Serial.println(F("  P / U              : 打印版本与传感器状态 / 开关实时遥测"));
  Serial.println(F("  E / EC / DIAG      : 查4路编码器 / 清零 / 测A8~A15电平"));
  Serial.println(F("  W <fl|rl|fr|rr|l|r|all> <pwm> [ms] : 单轮或整车架空测电机"));
  Serial.println(F("  ST <pwm> [ms]      : 麦轮横移测试 (+右/-左)"));
  Serial.println(F("  D <mm> | G | B     : 定距直行 / 单垄前进 / 单垄倒车"));
  Serial.println(F("  TL | TR | SC | F   : 左转90 / 右转90 / 单次平移跨垄 / 手动跑全程"));
  Serial.println(F("  MV | MVRAW | MVLOG : 查双OpenMV / 原始抓包 / 开关日志"));
  Serial.println(F("  Z | I | CAL | RATE <hz> : 陀螺仪归零 / 原始HEX / 校准 / 改频率"));
  Serial.println(F("  SV home|hith|hitl|zero|off|<deg> : D35 舵机测试与角度标定\n"));
}

void printDiagStatus(uint32_t nowMs) {
  Serial.print(F("[BOOT] FW=")); Serial.print(F(FW_GIT_REV));
  Serial.print(F(" env=")); Serial.print(F(FW_ENV_NAME));
  Serial.print(F(" built=")); Serial.println(F(FW_BUILD_TIME));

  Serial.print(F("[DIAG] SAFE STANDBY | wall=")); Serial.print(DEFAULT_STRAFE_WALL_MM);
  Serial.print(F(" flat=")); Serial.print(DEFAULT_STRAFE_MAX_MM);
  Serial.print(F(" carpet=")); Serial.print(DEFAULT_STRAFE_CARPET_MAX_MM);
  Serial.print(F(" fstop=")); Serial.print(DEFAULT_FRONT_STOP_MM);
  Serial.print(F(" rstop=")); Serial.print(DEFAULT_REAR_STOP_MM);
  Serial.print(F(" IMU=")); Serial.println(gImu.isOnline(nowMs) ? F("ON") : F("OFF"));
  gOpenMv.printSummary(nowMs);
}

void printDistanceField(UltrasonicId id) {
  const auto& r = gUltrasonics.get(id);
  Serial.print(UltrasonicArray::sensorName(id));
  Serial.print('=');
  if (r.valid) Serial.print(r.filteredMm);
  else Serial.print(F("---"));
}

void printTelemetry(uint32_t nowMs) {
  const auto& st = gTracker.status();
  Serial.print('[');
  if (gMission.isActive()) {
    Serial.print(F("M:"));
    Serial.print(MissionController::stateName(gMission.state()));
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

  Serial.print(F(" dist=")); Serial.print(gEncoders.avgDistanceMm(), 0);
  Serial.print(F(" str=")); Serial.print(gEncoders.strafeDistanceMm(), 0);

  const auto& hv = gHarvest.activeFrame(nowMs);
  if (hv.received) {
    Serial.print(F(" | HV n=")); Serial.print(hv.nearFruit);
    Serial.print(F(" t=")); Serial.print(hv.target);
    Serial.print(F(" a=")); Serial.print(hv.aligned);
    if (hv.hasErr) {
      Serial.print(F(" e=")); Serial.print(hv.errPx);
    }
  }
  const auto& cp = gOpenMv.port3().carpet();
  if (cp.received) {
    Serial.print(F(" | CP=")); Serial.print(cp.carpet ? 1 : 0);
    Serial.print('('); Serial.print(cp.ratioPct); Serial.print(F("%)"));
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
  Serial.print(F(" mm  strafe=")); Serial.print(gEncoders.strafeDistanceMm(), 1);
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

void runPinVoltageDiag() {
  cancelAll();
  PCICR &= ~(1 << PCIE2);
  for (uint8_t p = A8; p <= A15; ++p) {
    pinMode(p, INPUT);
  }
  uint16_t minVal[8];
  uint16_t maxVal[8];
  for (uint8_t i = 0; i < 8; ++i) {
    minVal[i] = 1023;
    maxVal[i] = 0;
  }
  Serial.println(F("[DIAG] Spinning all wheels at PWM=150 for 1000 ms, sampling A8..A15..."));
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

void handleWheelTest(char* argTarget, char* argPwm, char* argDur) {
  if (argTarget == nullptr || argPwm == nullptr) {
    Serial.println(F("[ERR] Usage: W <fl|rl|fr|rr|l|r|all> <pwm> [ms]"));
    return;
  }
  cancelAll();
  toLowerStr(argTarget);
  int16_t pwm = static_cast<int16_t>(atoi(argPwm));
  uint32_t durMs = (argDur != nullptr) ? static_cast<uint32_t>(atol(argDur)) : TEST_DEFAULT_DUR_MS;
  if (durMs == 0 || durMs > 10000UL) durMs = TEST_DEFAULT_DUR_MS;

  gMotors.stopAll();
  bool matched = true;
  if (strcmp(argTarget, "fl") == 0) gMotors.setWheel(WHEEL_FL, pwm);
  else if (strcmp(argTarget, "rl") == 0) gMotors.setWheel(WHEEL_RL, pwm);
  else if (strcmp(argTarget, "fr") == 0) gMotors.setWheel(WHEEL_FR, pwm);
  else if (strcmp(argTarget, "rr") == 0) gMotors.setWheel(WHEEL_RR, pwm);
  else if (strcmp(argTarget, "l") == 0) gMotors.setLeftRight(pwm, 0);
  else if (strcmp(argTarget, "r") == 0) gMotors.setLeftRight(0, pwm);
  else if (strcmp(argTarget, "all") == 0) gMotors.setLeftRight(pwm, pwm);
  else matched = false;

  if (!matched) {
    Serial.println(F("[ERR] Unknown target. Use: fl rl fr rr l r all"));
    return;
  }
  gTracker.startManualTest(millis(), durMs);
  Serial.print(F("[TEST] target=")); Serial.print(argTarget);
  Serial.print(F(" pwm=")); Serial.print(pwm);
  Serial.print(F(" dur=")); Serial.print(durMs); Serial.println(F(" ms"));
}

void processCommandLine(char* line) {
  char* tok0 = strtok(line, " \t\r\n");
  if (tok0 == nullptr) return;
  toLowerStr(tok0);
  const uint32_t nowMs = millis();

  if (strcmp(tok0, "x") == 0 || strcmp(tok0, "stop") == 0) {
    cancelAll();
    Serial.println(F("[CMD] STOP"));
  } else if (strcmp(tok0, "h") == 0 || strcmp(tok0, "?") == 0) {
    printHelp();
  } else if (strcmp(tok0, "p") == 0) {
    printDiagStatus(nowMs);
  } else if (strcmp(tok0, "u") == 0) {
    gStreamTelemetry = !gStreamTelemetry;
    Serial.println(gStreamTelemetry ? F("[CMD] Telemetry ON") : F("[CMD] Telemetry OFF"));
  } else if (strcmp(tok0, "e") == 0) {
    printEncoderSummary();
  } else if (strcmp(tok0, "ec") == 0) {
    gEncoders.reset();
    Serial.println(F("[ENC] Cleared all 4 wheel counts."));
  } else if (strcmp(tok0, "diag") == 0) {
    runPinVoltageDiag();
  } else if (strcmp(tok0, "w") == 0) {
    handleWheelTest(strtok(nullptr, " \t"), strtok(nullptr, " \t"), strtok(nullptr, " \t"));
  } else if (strcmp(tok0, "st") == 0) {
    char* t1 = strtok(nullptr, " \t");
    char* t2 = strtok(nullptr, " \t");
    if (t1 == nullptr) {
      Serial.println(F("[ERR] Usage: ST <pwm> [ms]"));
      return;
    }
    int16_t pwm = static_cast<int16_t>(constrain(atoi(t1), -MOTOR_PWM_MAX, MOTOR_PWM_MAX));
    uint32_t durMs = (t2 != nullptr) ? static_cast<uint32_t>(constrain(atol(t2), 100, 4000)) : 600UL;
    cancelAll();
    gMotors.setMecanum(0, pwm, 0);
    gTracker.startManualTest(nowMs, durMs);
  } else if (strcmp(tok0, "d") == 0) {
    char* t1 = strtok(nullptr, " \t");
    if (t1 == nullptr) return;
    cancelAll();
    gMission.startDriveDistanceMm(static_cast<int16_t>(constrain(atoi(t1), -3000, 3000)), nowMs);
  } else if (strcmp(tok0, "g") == 0) {
    cancelAll();
    gTracker.startForward(nowMs);
  } else if (strcmp(tok0, "b") == 0) {
    cancelAll();
    gTracker.startReverse(nowMs);
  } else if (strcmp(tok0, "tl") == 0) {
    cancelAll();
    gMission.startTurn90(true, 0, nowMs);
  } else if (strcmp(tok0, "tr") == 0) {
    cancelAll();
    gMission.startTurn90(false, 0, nowMs);
  } else if (strcmp(tok0, "sc") == 0) {
    cancelAll();
    gMission.startStrafeCrossTest(nowMs);
  } else if (strcmp(tok0, "f") == 0) {
    char* t1 = strtok(nullptr, " \t");
    uint8_t lanes = (t1 != nullptr) ? static_cast<uint8_t>(constrain(atoi(t1), 1, 14)) : AUTO_START_LANES;
    cancelAll();
    gMission.startFullMatch(lanes, nowMs);
  } else if (strcmp(tok0, "mv") == 0) {
    gOpenMv.printSummary(nowMs);
  } else if (strcmp(tok0, "mvraw") == 0) {
    cancelAll();
    gOpenMv.dumpRawBoth(1200);
  } else if (strcmp(tok0, "mvlog") == 0) {
    gOpenMv.setStreamLog(!gOpenMv.streamLog());
    Serial.println(gOpenMv.streamLog() ? F("[MV] Log ON") : F("[MV] Log OFF"));
  } else if (strcmp(tok0, "z") == 0) {
    gImu.zeroYaw();
    Serial.println(F("[IMU] Yaw zeroed -> 0.0 deg"));
  } else if (strcmp(tok0, "i") == 0) {
    cancelAll();
    gImu.dumpRawHex(1000);
  } else if (strcmp(tok0, "cal") == 0) {
    cancelAll();
    gImu.sendCalibrateImu(true);
    Serial.println(F("[IMU] Sent calibrate command."));
  } else if (strcmp(tok0, "rate") == 0) {
    char* t1 = strtok(nullptr, " \t");
    if (t1 != nullptr) {
      gImu.sendSetRateHz(static_cast<uint8_t>(constrain(atoi(t1), 10, 100)));
    }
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
    } else if (strcmp(t1, "zero") == 0) {
      gServos.setAngle(HARVEST_WORK_SERVO_CHANNEL, SERVO_CENTER_DEG);
    } else if (strcmp(t1, "off") == 0) {
      gServos.detachAll();
    } else if (isdigit(static_cast<unsigned char>(t1[0]))) {
      uint8_t deg = static_cast<uint8_t>(constrain(atoi(t1), 0, 180));
      gServos.setAngle(HARVEST_WORK_SERVO_CHANNEL, deg);
      Serial.print(F("[SERVO] D35 -> ")); Serial.println(deg);
    }
  } else {
    Serial.println(F("[ERR] Unknown cmd. Send H for help."));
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

}  // namespace

void setup() {
  gMotors.begin();
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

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
  printDiagStatus(millis());
  printHelp();
}

void loop() {
  pollSerial();
  uint32_t nowMs = millis();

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

  // 待机慢闪提示处于安全体检模式
  digitalWrite(LED_BUILTIN, (((nowMs / 500UL) % 2UL) == 0) ? HIGH : LOW);

  if (gStreamTelemetry && (nowMs - gLastTelemetryMs) >= TELEMETRY_INTERVAL_MS) {
    gLastTelemetryMs = nowMs;
    printTelemetry(nowMs);
  }
}
