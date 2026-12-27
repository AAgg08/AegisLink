import {
  DEG_TO_RAD,
  ISA_EXPONENT,
  ISA_SEA_LEVEL_PRESS_HPA,
  RAD_TO_DEG,
  WGS84_A,
  WGS84_E2,
} from "./constants.ts";

export function geodeticToEcef(
  latDeg: number,
  lonDeg: number,
  altM: number
): [number, number, number] {
  const lat = latDeg * DEG_TO_RAD;
  const lon = lonDeg * DEG_TO_RAD;
  const sinLat = Math.sin(lat);
  const cosLat = Math.cos(lat);
  const sinLon = Math.sin(lon);
  const cosLon = Math.cos(lon);

  const n = WGS84_A / Math.sqrt(1.0 - WGS84_E2 * sinLat * sinLat);
  const x = (n + altM) * cosLat * cosLon;
  const y = (n + altM) * cosLat * sinLon;
  const z = (n * (1.0 - WGS84_E2) + altM) * sinLat;
  return [x, y, z];
}

export function ecefDistance(
  a: [number, number, number],
  b: [number, number, number]
): number {
  const dx = a[0] - b[0];
  const dy = a[1] - b[1];
  const dz = a[2] - b[2];
  return Math.sqrt(dx * dx + dy * dy + dz * dz);
}

export function horizDistanceM(
  lat1Deg: number,
  lon1Deg: number,
  lat2Deg: number,
  lon2Deg: number
): number {
  const dlat = (lat2Deg - lat1Deg) * DEG_TO_RAD;
  const dlon = (lon2Deg - lon1Deg) * DEG_TO_RAD;
  const lat1 = lat1Deg * DEG_TO_RAD;
  const lat2 = lat2Deg * DEG_TO_RAD;
  const sDlat = Math.sin(dlat * 0.5);
  const sDlon = Math.sin(dlon * 0.5);
  const a = sDlat * sDlat + Math.cos(lat1) * Math.cos(lat2) * sDlon * sDlon;
  const c = 2.0 * Math.atan2(Math.sqrt(a), Math.sqrt(Math.max(0.0, 1.0 - a)));
  return WGS84_A * c;
}

export function bearingDeg(
  lat1Deg: number,
  lon1Deg: number,
  lat2Deg: number,
  lon2Deg: number
): number {
  const lat1 = lat1Deg * DEG_TO_RAD;
  const lat2 = lat2Deg * DEG_TO_RAD;
  const dlon = (lon2Deg - lon1Deg) * DEG_TO_RAD;
  const y = Math.sin(dlon) * Math.cos(lat2);
  const x = Math.cos(lat1) * Math.sin(lat2) - Math.sin(lat1) * Math.cos(lat2) * Math.cos(dlon);
  return ((Math.atan2(y, x) * RAD_TO_DEG + 360.0) % 360.0 + 360.0) % 360.0;
}

export function angularDiffDeg(aDeg: number, bDeg: number): number {
  const raw = ((bDeg - aDeg + 180.0) % 360.0 + 360.0) % 360.0;
  return raw - 180.0;
}

export function isaPressureToAltM(pressHpa: number): number {
  if (pressHpa <= 0.0) return 0.0;
  return 44330.0 * (1.0 - Math.pow(pressHpa / ISA_SEA_LEVEL_PRESS_HPA, ISA_EXPONENT));
}

export function altMToIsaPressureHpa(altM: number): number {
  const ratio = Math.max(0.05, 1.0 - altM / 44330.0);
  return ISA_SEA_LEVEL_PRESS_HPA * Math.pow(ratio, 1.0 / ISA_EXPONENT);
}
