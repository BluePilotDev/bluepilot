"""
BluePilot: the car's GPS (Ford SYNC, via carStateBP.gps) stands in while the comma's receiver has no fix (BPCarGps).

The receiver's no-fix messages are replaced with the car's fix, extrapolated to now plus gps_fuser's latency for
that service. A silent receiver is covered at its own rate.
"""
import math
import time

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log

PARAM = "BPCarGps"

MAX_CAR_AGE_NS = 2_500_000_000       # a car fix older than this is not used (the APIM sends at 1 Hz)
UBLOX_HOLD_NS = 2_500_000_000        # after the u-blox's last fix, wait this long before the car takes over
PUBLISH_INTERVAL_NS = {'gpsLocationExternal': 100_000_000, 'gpsLocation': 1_000_000_000}  # each receiver's own rate
EXTRAPOLATION_ACCURACY_PER_S = 2.0   # m of horizontal accuracy lost per second of extrapolation
EARTH_RADIUS = 6_378_137.0           # m (WGS-84 equatorial)


class CarGpsFallback:
  def __init__(self, service: str = 'gpsLocationExternal', lead_s: float | None = None):
    if lead_s is None:
      from openpilot.sunnypilot.selfdrive.locationd.gps_fuser import GPS_LATENCY
      lead_s = GPS_LATENCY[service]
    self.service = service
    self.lead_ns = int(lead_s * 1e9)
    self.publish_interval_ns = PUBLISH_INTERVAL_NS[service]
    self.enabled = False
    self.car = None                 # latest carStateBP.gps with a fix
    self.last_ublox_fix_ns = -UBLOX_HOLD_NS
    self.last_publish_ns = 0

  def update_car(self, gps):
    """Feed carStateBP.gps; a message without a fix drops the last one."""
    self.car = gps if gps.hasFix and gps.frameMonoTime > 0 else None

  def on_receiver(self, dat, now_ns: int):
    """The message to send in place of the receiver's own message `dat` on this service."""
    if getattr(dat, self.service).hasFix:
      self.last_ublox_fix_ns = now_ns
      self.last_publish_ns = now_ns
      return dat
    car = self._car_message(now_ns)
    self.last_publish_ns = now_ns
    return car if car is not None else dat

  def on_idle(self, now_ns: int):
    """A car message when the receiver has sent nothing for a publish interval, else None."""
    if now_ns - self.last_publish_ns < self.publish_interval_ns:
      return None
    car = self._car_message(now_ns)
    if car is not None:
      self.last_publish_ns = now_ns
    return car

  def _car_message(self, now_ns: int):
    car = self.car
    if not self.enabled or car is None or now_ns - self.last_ublox_fix_ns < UBLOX_HOLD_NS:
      return None
    age_ns = now_ns - car.frameMonoTime
    if not 0 <= age_ns <= MAX_CAR_AGE_NS:
      return None
    age = (age_ns + self.lead_ns) / 1e9

    north, east = car.vNED[0] * age, car.vNED[1] * age
    lat = car.latitude + math.degrees(north / EARTH_RADIUS)
    lon = car.longitude + math.degrees(east / (EARTH_RADIUS * max(math.cos(math.radians(car.latitude)), 1e-6)))

    dat = messaging.new_message(self.service, valid=True)
    dat.logMonoTime = now_ns
    gps = getattr(dat, self.service)
    gps.source = log.GpsLocationData.SensorSource.car
    gps.hasFix = True
    gps.flags = 1   # gnssFixOK, as the u-blox sets it with a fix
    gps.latitude, gps.longitude, gps.altitude = lat, lon, car.altitude
    gps.speed, gps.bearingDeg, gps.vNED = car.speed, car.bearingDeg, list(car.vNED)
    gps.horizontalAccuracy = car.horizontalAccuracy + EXTRAPOLATION_ACCURACY_PER_S * age
    gps.verticalAccuracy = car.verticalAccuracy
    gps.speedAccuracy = car.speedAccuracy
    gps.bearingAccuracyDeg = car.bearingAccuracyDeg
    gps.unixTimestampMillis = car.unixTimestampMillis + int(round(age * 1000))
    gps.satelliteCount = car.satelliteCount
    return dat


def read_enabled(params) -> bool:
  """BPCarGps; False if the key is missing."""
  try:
    return bool(params.get_bool(PARAM))
  except Exception:
    return False


def now_ns() -> int:
  return int(time.monotonic() * 1e9)
