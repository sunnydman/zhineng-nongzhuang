// ============================================================================
// 【视觉协议数据结构】左侧 OpenMV $HV2 / $HV3 解析后的单帧数据
// ============================================================================
#pragma once

#include <stdint.h>

struct HarvestFrame {
  bool received = false;
  uint16_t seq = 0;
  uint32_t rxMs = 0;
  bool nearFruit = false;
  char target = 'N';     // N=无目标，H=高位青果，L=低位青果
  bool aligned = false;
  bool stopMode = false; // HV2/HV3 停车对中模式
  int16_t errPx = 0;     // HV3：青果中心偏差 (cx - centerX)，>0 前移，<0 后退
  bool hasErr = false;   // HV3：当前帧是否存在有效青果偏差（非 999）
};
