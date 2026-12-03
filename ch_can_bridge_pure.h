#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "vehicle_profile.h"

static inline bool chCanBus1RemapId(uint32_t chId, uint8_t flags, uint8_t dlc,
                                   uint32_t &outId) {
  if (flags != 0 || dlc != 8) return false;
  switch (chId) {
    case 0x238: outId = 0x600; return true;
    case 0x239: outId = 0x601; return true;
    case 0x247: outId = 0x602; return true;
    case 0x24A: outId = 0x603; return true;
    case 0x2F8: outId = 0x604; return true;
    case 0x309: outId = 0x605; return true;
    case 0x389: outId = 0x606; return true;
    case 0x399: outId = 0x607; return true;
    case 0x5D9: outId = 0x608; return true;
    default: return false;
  }
}

static inline bool chCanBus1Eligible(uint8_t topology, bool passive,
                                    bool quiescing, bool administrativeHold) {
  return topology == VEHICLE_TOPOLOGY_STANDARD_BODY_CHASSIS &&
         !passive && !quiescing && !administrativeHold;
}

struct ChCanBus1TxBreaker {
  static constexpr uint8_t FAILURE_LIMIT = 5;
  static constexpr uint32_t COOLDOWN_MS = 2000;
  uint8_t failures = 0;
  uint32_t trippedMs = 0;

  bool allows(uint32_t now) const {
    return failures < FAILURE_LIMIT || (uint32_t)(now - trippedMs) >= COOLDOWN_MS;
  }

  void record(uint32_t now, bool success, bool controllerFault = false) {
    if (controllerFault) failures = FAILURE_LIMIT;
    else if (success) failures = 0;
    else if (failures < FAILURE_LIMIT) ++failures;
    if (failures == FAILURE_LIMIT) trippedMs = now;
  }
};

static constexpr uint8_t CH_CAN_BRIDGE_MAX_IDS = 24u;
static constexpr uint8_t CH_CAN_BRIDGE_PACKET_SIZE = 20u;
static constexpr uint8_t CH_CAN_BRIDGE_NAME_MAX = 23u;
static constexpr uint8_t CH_CAN_BRIDGE_PLANNER_ID_COUNT = 24u;
static constexpr uint32_t CH_CAN_BRIDGE_PLANNER_IDS[CH_CAN_BRIDGE_PLANNER_ID_COUNT] = {
  0x247, 0x24A, 0x399, 0x3E9, 0x239,
  0x238, 0x249, 0x3C2, 0x293, 0x3F8,
  0x331, 0x3FD, 0x398, 0x7FF,
  0x309, 0x3D9, 0x2F8, 0x3CA, 0x353,
  0x5D9, 0x5E9, 0x389, 0x3AB, 0x04F
};

enum ChCanBridgeRecordType : uint8_t {
  CH_CAN_BRIDGE_RECORD_RX = 0,
  CH_CAN_BRIDGE_RECORD_TX = 1,
  CH_CAN_BRIDGE_RECORD_BOOT = 2,
  CH_CAN_BRIDGE_RECORD_BUS_OFF = 3
};

static inline bool chCanBridgeParseId(const char *text, uint32_t &id) {
  if (!text || !*text) return false;
  const char *p = text;
  if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) p += 2;
  if (!*p) return false;
  uint32_t value = 0;
  uint8_t digits = 0;
  for (; *p; ++p) {
    const char c = *p;
    uint8_t nibble;
    if (c >= '0' && c <= '9') nibble = (uint8_t)(c - '0');
    else if (c >= 'a' && c <= 'f') nibble = (uint8_t)(c - 'a' + 10);
    else if (c >= 'A' && c <= 'F') nibble = (uint8_t)(c - 'A' + 10);
    else return false;
    if (++digits > 8u) return false;
    value = (value << 4) | nibble;
  }
  if (value > 0x1FFFFFFFUL) return false;
  id = value;
  return true;
}

static inline bool chCanBridgeShouldForward(bool enabled, const uint32_t *ids,
                                            uint32_t enabledMask, uint8_t count,
                                            uint32_t id) {
  if (!enabled || !ids || count > CH_CAN_BRIDGE_MAX_IDS) return false;
  for (uint8_t i = 0; i < count; ++i) {
    if (ids[i] == id) return (enabledMask & (1UL << i)) != 0;
  }
  return false;
}

static inline bool chCanBridgeEncodeRecord(uint32_t id, uint8_t flags, uint8_t dlc,
                                           const uint8_t *data, uint8_t recordType,
                                           uint8_t status, uint32_t timestampMs,
                                           uint8_t *out) {
  if (!out || flags > 3u || dlc > 8u || recordType > CH_CAN_BRIDGE_RECORD_BUS_OFF ||
      id > ((flags & 1u) ? 0x1FFFFFFFUL : 0x7FFUL)) return false;
  memset(out, 0, CH_CAN_BRIDGE_PACKET_SIZE);
  out[0] = (uint8_t)id;
  out[1] = (uint8_t)(id >> 8);
  out[2] = (uint8_t)(id >> 16);
  out[3] = (uint8_t)(id >> 24);
  out[4] = dlc;
  out[5] = flags;
  if (!(flags & 2u) && dlc) {
    if (!data) return false;
    memcpy(out + 6, data, dlc);
  }
  out[14] = recordType;
  out[15] = status;
  out[16] = (uint8_t)timestampMs;
  out[17] = (uint8_t)(timestampMs >> 8);
  out[18] = (uint8_t)(timestampMs >> 16);
  out[19] = (uint8_t)(timestampMs >> 24);
  return true;
}

static inline bool chCanBridgeEncodePacket(uint32_t id, uint8_t flags, uint8_t dlc,
                                           const uint8_t *data, uint8_t *out) {
  return chCanBridgeEncodeRecord(id, flags, dlc, data, CH_CAN_BRIDGE_RECORD_RX,
                                 0, 0, out);
}

static inline bool chCanBridgeValidName(const char *name) {
  if (!name) return false;
  const size_t length = strlen(name);
  if (!length || length > CH_CAN_BRIDGE_NAME_MAX) return false;
  for (size_t i = 0; i < length; ++i) {
    const uint8_t c = (uint8_t)name[i];
    if (c < 0x20u || c == 0x7Fu) return false;
  }
  return true;
}

static constexpr uint8_t CH_CAN_BRIDGE_MAX_OBSERVED = 96u;

struct ChCanBridgeObservedEntry {
  uint32_t id;
  uint32_t count;
  uint32_t lastMs;
  uint8_t data[8];
  uint8_t dlc;
  uint8_t flags;
};

enum ChCanBridgeCatalogResult : uint8_t {
  CH_CAN_BRIDGE_CATALOG_INVALID = 0,
  CH_CAN_BRIDGE_CATALOG_UPDATED,
  CH_CAN_BRIDGE_CATALOG_ADDED,
  CH_CAN_BRIDGE_CATALOG_FULL
};

static inline ChCanBridgeCatalogResult chCanBridgeCatalogObserve(
    ChCanBridgeObservedEntry *entries, uint8_t &count, uint32_t id,
    uint8_t flags, uint8_t dlc, const uint8_t *data, uint32_t now) {
  if (!entries || flags > 3u || dlc > 8u ||
      id > ((flags & 1u) ? 0x1FFFFFFFUL : 0x7FFUL) ||
      (!(flags & 2u) && dlc && !data)) return CH_CAN_BRIDGE_CATALOG_INVALID;
  uint8_t index = count;
  for (uint8_t i = 0; i < count; ++i) {
    if (entries[i].id == id && entries[i].flags == flags) {
      index = i;
      break;
    }
  }
  const bool added = index == count;
  if (added) {
    if (count >= CH_CAN_BRIDGE_MAX_OBSERVED) return CH_CAN_BRIDGE_CATALOG_FULL;
    entries[index] = {};
    ++count;
  }
  ChCanBridgeObservedEntry &entry = entries[index];
  entry.id = id;
  entry.flags = flags;
  entry.dlc = dlc;
  entry.lastMs = now;
  entry.count++;
  memset(entry.data, 0, sizeof(entry.data));
  if (!(flags & 2u) && dlc) memcpy(entry.data, data, dlc);
  return added ? CH_CAN_BRIDGE_CATALOG_ADDED : CH_CAN_BRIDGE_CATALOG_UPDATED;
}

static inline const char *chCanBridgeDescription(uint32_t id) {
  switch (id) {
    case 0x003: return "STW_ANGL_STAT：方向盘角度状态";
    case 0x00E: return "STW_ANGLHP_STAT：高精度方向盘角度";
    case 0x045: return "STW_ACTN_RQ：转向动作请求";
    case 0x309: return "UI_locationStatus：经纬度与定位精度（需配合 0x3D9）";
    case 0x3CA: return "DAS_gpsStatus：GPS 定位状态与精度";
    case 0x3AB: return "APP_driverMonitorStatus：驾驶员监测与握持状态";
    case 0x5E9: return "APP_alertLog：驾驶辅助告警日志";
    case 0x04F: return "GPS 位置：纬度、经度与定位精度";
    case 0x054: return "DI_autonomyHealth：自动驾驶健康状态";
    case 0x068: return "MCU_locationStatus2：车辆位置状态 2";
    case 0x06D: return "SBW_RQ_SCCM：线控转向请求";
    case 0x101: return "GTW_epasControl：网关转向控制";
    case 0x102: return "VCLEFT_doorStatus：左侧车门状态";
    case 0x103: return "VCRIGHT_doorStatus：右侧车门状态";
    case 0x106: return "DI_torque1：驱动扭矩 1";
    case 0x108: return "DI_torque1 / DI_torque：驱动扭矩（车型相关）";
    case 0x111: return "RCM_inertial2 / VC_Control：惯性测量/车辆控制（车型相关）";
    case 0x116: return "DI_torque2：驱动扭矩 2";
    case 0x118: return "DI_systemStatus / DI_torque2：系统状态/扭矩（车型相关）";
    case 0x129: return "SCCM_steeringAngleSensor：方向盘角度传感器";
    case 0x131: return "EPAS3P_sysStatus：转向系统状态";
    case 0x132: return "BMS_hvBusStatus / BatteryInfo_1：高压电池状态（车型相关）";
    case 0x135: return "ESP_135h：车身稳定系统状态";
    case 0x145: return "ESP_status / Gear_DriveMode：制动/档位（车型相关）";
    case 0x155: return "ESP_B：车身稳定与制动状态";
    case 0x175: return "ESP_wheelSpeeds：轮速";
    case 0x185: return "ESP_brakeTorque：制动扭矩";
    case 0x186: return "备用档位与行驶状态（车型相关）";
    case 0x1FC: return "APP_roadDisturbance：道路扰动检测";
    case 0x201: return "SDM1：安全诊断信息";
    case 0x209: return "DAS_longControl：辅助驾驶纵向控制";
    case 0x20A: return "BrakeMessage：制动信息";
    case 0x212: return "BMS_status：电池管理状态";
    case 0x214: return "EPB_epasControl：电子驻车/转向控制";
    case 0x218: return "UI_driverAssistRoadSign / MCU_chassisControl：道路标志/底盘控制（车型相关）";
    case 0x219: return "VCSEC_TPMSData：胎压监测数据";
    case 0x221: return "VCFRONT_LVPowerState：前车身低压电源状态";
    case 0x229: return "SCCM_rightStalk：右侧拨杆与转向输入";
    case 0x238: return "UI_driverAssistMapData / STW_ACTN_RQ：道路地图/转向请求（车型相关）";
    case 0x239: return "DAS_lanes：车道线与道路边界";
    case 0x23E: return "PARK_oocStatus：泊车与车外控制状态";
    case 0x246: return "UI_solarData：光照与太阳能数据";
    case 0x247: return "DAS_autopilotDebug：Autopilot 调试信息";
    case 0x249: return "SCCM_leftStalk：左侧拨杆与转向灯";
    case 0x24A: return "DAS_visualDebug：视觉行为与变道意图";
    case 0x24F: return "UI_radarMapData：雷达地图数据";
    case 0x256: return "DI_state：驱动单元状态";
    case 0x257: return "DI_speed：车速状态";
    case 0x25A: return "VCSEC_TPMSDisplay：胎压显示信息";
    case 0x25D: return "APP_trafficControl / DAS_road / SteeringAngle：交通/道路/转角（车型相关）";
    case 0x266: return "DIR_power：后驱动单元功率";
    case 0x27D: return "APS_eacMonitor：空气悬架监测";
    case 0x283: return "BODY_R1：车身控制信息";
    case 0x286: return "DI_state：驱动单元状态";
    case 0x292: return "BMS_socStatus：电池荷电状态";
    case 0x293: return "UI_chassisControl / DAS_settings：底盘与辅助驾驶设置（车型相关）";
    case 0x299: return "DAS_integratedSafetyFront：前向集成安全状态";
    case 0x2B9: return "DAS_control / WheelSpeed：辅助驾驶控制/轮速（车型相关）";
    case 0x2BF: return "DAS_control：辅助驾驶控制";
    case 0x2C8: return "UI_roadCurvature：道路曲率";
    case 0x2D8: return "UI_csaOfframpCurvature：出口匝道曲率";
    case 0x2E5: return "DIF_power：前驱动单元功率";
    case 0x2E8: return "UI_csaRoadCurvature：道路曲率";
    case 0x2F8: return "UI_gpsVehicleSpeed：GPS 车速";
    case 0x30A: return "DAS_object：辅助驾驶目标信息";
    case 0x30C: return "DriverSeat：驾驶座状态";
    case 0x311: return "UI_warning：车辆警告信息";
    case 0x315: return "DIR_temperature / BatteryInfo_2：驱动温度/电池信息（车型相关）";
    case 0x318: return "GTW_carState：网关车辆状态";
    case 0x31F: return "TPMS_data：胎压监测数据";
    case 0x334: return "UI_powertrain：踏板映射、驱动与能量回收";
    case 0x338: return "UI_status：车辆界面状态";
    case 0x33A: return "UI_range / ADAS_Sensor_2：续航/辅助驾驶传感器（车型相关）";
    case 0x343: return "VCRIGHT_status：右侧车身控制器状态";
    case 0x348: return "GTW_status：网关状态";
    case 0x353: return "UI_status：车辆界面状态";
    case 0x368: return "DI_state：驱动单元状态";
    case 0x370: return "EPAS_sysStatus / EPAS3S_sysStatus：转向扭矩与手握状态";
    case 0x372: return "EPAS 转向扭矩（车身 CAN 配置）";
    case 0x373: return "EPAS 转向扭矩（车身 CAN 配置）";
    case 0x376: return "DIF_temperature：前驱动单元温度";
    case 0x388: return "MCU_clusterBacklightRequest：仪表背光请求";
    case 0x389: return "DAS_status2 / VehicleSpeed：辅助驾驶状态/车速（车型相关）";
    case 0x398: return "GTW_carConfig：车辆配置";
    case 0x399: return "DAS_statusCH / AutopilotStatus / TrafficLight：AP/交通信息（车型相关）";
    case 0x39B: return "DAS_status：AP、手握与自动变道状态";
    case 0x39D: return "IBST_status / StopLine：制动状态/停止线（车型相关）";
    case 0x3B6: return "DI_odometerStatus：里程表状态";
    case 0x3C2: return "VCLEFT_switchStatus：车窗与左侧控制开关";
    case 0x3C8: return "UI_driverAssistMapData：道路与导航地图数据";
    case 0x3D2: return "BMS_kwhCounter：电池充放电累计电量（非 CH GPS）";
    case 0x3D8: return "MCU_locationStatus：车辆位置状态";
    case 0x3D9: return "UI_locationOffset：经纬度偏移（非绝对位置）";
    case 0x3DF: return "UI_status2：车辆界面状态 2";
    case 0x3E8: return "UI_driverAssistControl：辅助驾驶控制";
    case 0x3E9: return "DAS_bodyControls：辅助驾驶车身控制";
    case 0x3EE: return "UI_autopilotControl：Autopilot 控制";
    case 0x3F5: return "ID3F5VCFRONT_lighting：前车身灯光与转向状态";
    case 0x3F8: return "UI_driverAssistControl：SPR、变道与辅助驾驶设置";
    case 0x3FD: return "UI_driverAssistControl MUX：R79、TLSSC、DMS 与视觉限速";
    case 0x3FE: return "DI_estimatedBrakeTemp：估算制动温度";
    case 0x400: return "APP_pedestrianDetection：行人检测";
    case 0x428: return "UI_telemetryControl：遥测控制";
    case 0x438: return "UI_driverAssistAnonDebugParams：辅助驾驶调试参数";
    case 0x449: return "IntersectionInfo：路口信息";
    case 0x488: return "DAS_steeringControl：辅助驾驶转向控制";
    case 0x489: return "DAS_redundantBrakingControl：冗余制动控制";
    case 0x5D9: return "DAS_carLog：驾驶辅助车辆日志";
    case 0x7FF: return "国家/地区覆盖功能使用的授权上下文";
    default: return "未知 / 未标注报文";
  }
}
