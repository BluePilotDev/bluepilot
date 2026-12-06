"""BluePilot (bp-full): Ford SYNC APIM GPS decoder (APIMGPS_Data_Nav_1/2/3_FD1, 1 Hz)."""
import datetime
import math
from dataclasses import dataclass

from opendbc.car.common.conversions import Conversions as CV

NAV_MESSAGES = ("APIMGPS_Data_Nav_1_FD1", "APIMGPS_Data_Nav_2_FD1", "APIMGPS_Data_Nav_3_FD1")

HORIZONTAL_ACCURACY_MIN = 10.0    # m, measured p90 vs the u-blox; HDOP alone claims ~2 m
DOP_TO_METERS = 5.0
VERTICAL_ACCURACY_3D_MIN = 15.0   # m
VERTICAL_ACCURACY_2D = 100.0      # m
SPEED_ACCURACY = 1.0              # m/s, whole mph
BEARING_ACCURACY_MOVING = 5.0     # deg
BEARING_ACCURACY_UNKNOWN = 180.0  # deg
MOVING_SPEED = 2.0                # m/s
MIN_YEAR = 2025
YEAR_FAULT = 2041                 # raw 31 "Fault" decodes to a valid-looking year
FOOT_TO_METER = 0.3048
ALTITUDE_UNKNOWN_FT = 20475.0   # raw 4094 Unknown / 4095 Fault decode to 20480 / 20490 ft
DOP_UNKNOWN = 5.9               # raw 30 Unknown / 31 Invalid decode to 6.0 / 6.2

_HEMISPHERE_NORTH, _HEMISPHERE_SOUTH = 2, 1   # GpsHsphLattSth_D_Actl
_HEMISPHERE_EAST, _HEMISPHERE_WEST = 1, 2     # GpsHsphLongEast_D_Actl
_DIMENSION_2D, _DIMENSION_3D = 1, 2           # GPS_dimension (0 = No_Fix)


@dataclass(frozen=True)
class FordGpsFix:
  has_fix: bool
  latitude: float
  longitude: float
  altitude: float
  speed: float
  bearing_deg: float
  v_ned: tuple[float, float, float]
  horizontal_accuracy: float
  vertical_accuracy: float
  speed_accuracy: float
  bearing_accuracy_deg: float
  unix_timestamp_millis: int
  satellite_count: int         # 0 = unknown


def _coordinate(degrees: float, minutes: float, min_dec: float, max_degrees: float) -> float | None:
  """Unsigned degrees, or None for a fault code. West longitude arrives negative: the sign comes from the hemisphere."""
  degrees = abs(degrees)
  if not (degrees <= max_degrees and 0.0 <= minutes < 60.0 and 0.0 <= min_dec < 1.0):
    return None
  return degrees + (minutes + min_dec) / 60.0


def _utc_millis(nav2) -> int | None:
  try:
    t = datetime.datetime(int(nav2["GpsUtcYr_No_Actl"]), int(nav2["GpsUtcMnth_No_Actl"]),
                          int(nav2["GpsUtcDay_No_Actl"]), int(nav2["GPS_UTC_hours"]),
                          int(nav2["GPS_UTC_minutes"]), int(nav2["GPS_UTC_seconds"]), tzinfo=datetime.UTC)
  except ValueError:   # fault codes
    return None
  return int(t.timestamp() * 1000) if MIN_YEAR <= t.year < YEAR_FAULT else None


def parse_apim_gps(nav1, nav2, nav3) -> FordGpsFix | None:
  """The fix, or None. Without a real fix the APIM sends a stale clock and a dead-reckoned position."""
  try:
    dimension = int(nav3["GPS_dimension"])
    if dimension not in (_DIMENSION_2D, _DIMENSION_3D) or int(nav2["Gps_B_Falt"]) != 0 or \
       int(nav2["GPS_Actual_vs_Infer_pos"]) != 0:
      return None

    lat_hemisphere, lon_hemisphere = int(nav1["GpsHsphLattSth_D_Actl"]), int(nav1["GpsHsphLongEast_D_Actl"])
    if lat_hemisphere not in (_HEMISPHERE_NORTH, _HEMISPHERE_SOUTH) or lon_hemisphere not in (_HEMISPHERE_EAST, _HEMISPHERE_WEST):
      return None
    latitude = _coordinate(nav1["GPS_Latitude_Degrees"], nav1["GPS_Latitude_Minutes"], nav1["GPS_Latitude_Min_dec"], 90.0)
    longitude = _coordinate(nav1["GPS_Longitude_Degrees"], nav1["GPS_Longitude_Minutes"], nav1["GPS_Longitude_Min_dec"], 180.0)
    millis = _utc_millis(nav2)
    if latitude is None or longitude is None or millis is None or latitude > 90.0 or longitude > 180.0:
      return None
    latitude = latitude if lat_hemisphere == _HEMISPHERE_NORTH else -latitude
    longitude = longitude if lon_hemisphere == _HEMISPHERE_EAST else -longitude

    speed_mph, heading = float(nav3["GPS_Speed"]), float(nav3["GPS_Heading"])
    motion_valid = 0.0 <= speed_mph <= 253.0 and 0.0 <= heading < 360.0   # 254/255 mph: not available
    speed = speed_mph * CV.MPH_TO_MS if motion_valid else 0.0
    moving = motion_valid and speed >= MOVING_SPEED
    bearing = heading if motion_valid else 0.0
    v_ned = (speed * math.cos(math.radians(bearing)), speed * math.sin(math.radians(bearing)), 0.0)

    hdop, vdop = float(nav3["GPS_Hdop"]), float(nav3["GPS_Vdop"])
    if hdop >= DOP_UNKNOWN:
      return None
    horizontal_accuracy = max(HORIZONTAL_ACCURACY_MIN, DOP_TO_METERS * hdop)
    altitude_ft = float(nav3["GPS_MSL_altitude"])
    has_altitude = dimension == _DIMENSION_3D and altitude_ft < ALTITUDE_UNKNOWN_FT and vdop < DOP_UNKNOWN
    vertical_accuracy = max(VERTICAL_ACCURACY_3D_MIN, DOP_TO_METERS * vdop) if has_altitude else VERTICAL_ACCURACY_2D
    satellites = int(nav3["GPS_Sat_num_in_view"])

    return FordGpsFix(
      has_fix=True,
      latitude=latitude,
      longitude=longitude,
      altitude=altitude_ft * FOOT_TO_METER if has_altitude else 0.0,
      speed=speed,
      bearing_deg=bearing,
      v_ned=v_ned,
      horizontal_accuracy=horizontal_accuracy,
      vertical_accuracy=vertical_accuracy,
      speed_accuracy=SPEED_ACCURACY if motion_valid else 50.0,
      bearing_accuracy_deg=BEARING_ACCURACY_MOVING if moving else BEARING_ACCURACY_UNKNOWN,
      unix_timestamp_millis=millis,
      satellite_count=satellites if 0 <= satellites < 30 else 0,   # 30/31: unknown
    )
  except (KeyError, TypeError, ValueError):
    return None


def nav_frame_nanos(cp) -> int:
  """Receive time (ns) of the oldest of the three messages' newest frames, or 0, so one stalled message ages the fix."""
  try:
    return int(min(max(cp.ts_nanos[name].values()) for name in NAV_MESSAGES))
  except (AttributeError, KeyError, TypeError, ValueError):
    return 0


def car_state_bp_gps(cp) -> dict:
  """CarStateBP.gps. Checks membership first: reading an unregistered message from cp.vl adds it and breaks CAN validity."""
  if not all(name in cp.vl for name in NAV_MESSAGES):
    return dict(hasFix=False, frameMonoTime=0)
  frame_nanos = nav_frame_nanos(cp)
  fix = parse_apim_gps(*(cp.vl[name] for name in NAV_MESSAGES)) if frame_nanos else None
  if fix is None:
    return dict(hasFix=False, frameMonoTime=frame_nanos)
  return dict(hasFix=True, frameMonoTime=frame_nanos, latitude=fix.latitude, longitude=fix.longitude,
              altitude=fix.altitude, speed=fix.speed, bearingDeg=fix.bearing_deg, vNED=list(fix.v_ned),
              horizontalAccuracy=fix.horizontal_accuracy, verticalAccuracy=fix.vertical_accuracy,
              speedAccuracy=fix.speed_accuracy, bearingAccuracyDeg=fix.bearing_accuracy_deg,
              unixTimestampMillis=fix.unix_timestamp_millis, satelliteCount=fix.satellite_count)
