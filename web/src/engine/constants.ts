/**
 * Shared protocol, CRC, WGS-84, and kinematic envelope constants.
 * Mirrors daemon/aegislink/engine/constants.py verbatim for exact parity.
 */

export const GDL90_FLAG = 0x7e;
export const GDL90_ESCAPE = 0x7d;
export const GDL90_ESCAPE_XOR = 0x20;

export const GDL90_MSG_HEARTBEAT = 0x00;
export const GDL90_MSG_OWNSHIP = 0x0a;
export const GDL90_MSG_OWNSHIP_GEO_ALT = 0x0b;
export const GDL90_MSG_TRAFFIC = 0x14;

export const GDL90_MSG_NAMES: Record<number, string> = {
  [GDL90_MSG_HEARTBEAT]: "HEARTBEAT",
  [GDL90_MSG_OWNSHIP]: "OWNSHIP_REPORT",
  [GDL90_MSG_OWNSHIP_GEO_ALT]: "OWNSHIP_GEO_ALT",
  [GDL90_MSG_TRAFFIC]: "TRAFFIC_REPORT",
};

export const MAVLINK_V1_MAGIC = 0xfe;
export const MAVLINK_V2_MAGIC = 0xfd;
export const MAVLINK_IFLAG_SIGNED = 0x01;
export const MAVLINK_SIGNATURE_LEN = 13;

export const MAVLINK_MSG_SCALED_PRESSURE = 29;
export const MAVLINK_MSG_GLOBAL_POSITION_INT = 33;
export const MAVLINK_MSG_ADSB_VEHICLE = 246;

export const MAVLINK_MSG_NAMES: Record<number, string> = {
  [MAVLINK_MSG_SCALED_PRESSURE]: "SCALED_PRESSURE",
  [MAVLINK_MSG_GLOBAL_POSITION_INT]: "GLOBAL_POSITION_INT",
  [MAVLINK_MSG_ADSB_VEHICLE]: "ADSB_VEHICLE",
};

export const MAVLINK_CRC_EXTRA: Record<number, number> = {
  [MAVLINK_MSG_SCALED_PRESSURE]: 115,
  [MAVLINK_MSG_GLOBAL_POSITION_INT]: 104,
  [MAVLINK_MSG_ADSB_VEHICLE]: 184,
};

export const MAVLINK_PAYLOAD_LEN: Record<number, number> = {
  [MAVLINK_MSG_SCALED_PRESSURE]: 14,
  [MAVLINK_MSG_GLOBAL_POSITION_INT]: 28,
  [MAVLINK_MSG_ADSB_VEHICLE]: 38,
};

export const MAVLINK_SEQ_MAX_BACKWARD_WINDOW = 55;
export const GDL90_DEDUP_RING_SIZE = 128;
export const GDL90_DEDUP_WINDOW_MS = 60_000;

export const WGS84_A = 6378137.0;
export const WGS84_F = 1.0 / 298.257223563;
export const WGS84_E2 = WGS84_F * (2.0 - WGS84_F);
export const GRAVITY_MPS2 = 9.80665;

export const FT_TO_M = 0.3048;
export const KT_TO_MPS = 0.514444;
export const FPM_TO_MPS = 0.00508;
export const DEG_TO_RAD = Math.PI / 180.0;
export const RAD_TO_DEG = 180.0 / Math.PI;

export const BARO_BIAS_SAMPLES = 5;
export const BARO_BIAS_EMA_ALPHA = 0.01;
export const BARO_BIAS_ADAPT_MAX_DIV_M = 40.0;
export const MAX_ALT_DIVERGENCE_M = 150.0;
export const MAX_ALT_RATE_DIVERGENCE_MPS = 35.0;
export const ALT_MEACONING_MAX_HORIZ_ERR_M = 500.0;

export const ISA_SEA_LEVEL_PRESS_HPA = 1013.25;
export const ISA_EXPONENT = 0.190294957;

export const FIXTURE_MAGIC = "AGLF";
export const FIXTURE_VERSION = 1;
export const FIXTURE_PROTO_GDL90 = 1;
export const FIXTURE_PROTO_MAVLINK = 2;

export interface AirframeProfile {
  readonly name: string;
  readonly sigmaA: number;
  readonly rPos: number;
  readonly nisGate: number;
  readonly maxSpeedMps: number;
  readonly maxLateralG: number;
  readonly maxClimbMps: number;
  readonly maxTurnRateDps: number;
  readonly trafficMaxSpeedMps: number;
  readonly trafficMaxClimbMps: number;
  readonly trafficMaxClosingMps: number;
  readonly trafficMaxTurnRateDps: number;
  readonly initPosVar: number;
  readonly initVelVar: number;
}

export const MANNED_AIRCRAFT_PROFILE: AirframeProfile = {
  name: "manned_aircraft",
  sigmaA: 4.0,
  rPos: 18.0,
  nisGate: 21.108,
  maxSpeedMps: 160.0,
  maxLateralG: 2.5,
  maxClimbMps: 20.0,
  maxTurnRateDps: 12.0,
  trafficMaxSpeedMps: 190.0,
  trafficMaxClimbMps: 25.0,
  trafficMaxClosingMps: 220.0,
  trafficMaxTurnRateDps: 15.0,
  initPosVar: 400.0,
  initVelVar: 10000.0,
};

export const AUTONOMOUS_VTOL_PROFILE: AirframeProfile = {
  name: "autonomous_vtol",
  sigmaA: 6.5,
  rPos: 8.0,
  nisGate: 21.108,
  maxSpeedMps: 65.0,
  maxLateralG: 3.5,
  maxClimbMps: 15.0,
  maxTurnRateDps: 45.0,
  trafficMaxSpeedMps: 90.0,
  trafficMaxClimbMps: 20.0,
  trafficMaxClosingMps: 110.0,
  trafficMaxTurnRateDps: 45.0,
  initPosVar: 400.0,
  initVelVar: 10000.0,
};

export const PROFILES: Record<string, AirframeProfile> = {
  gdl90: MANNED_AIRCRAFT_PROFILE,
  mavlink: AUTONOMOUS_VTOL_PROFILE,
};
