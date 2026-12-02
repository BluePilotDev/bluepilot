"""BluePilot: the car's GPS (carStateBP.gps) stands in while the device's GNSS has no fix.

ubloxd (u-blox, gpsLocationExternal at 10 Hz) and qcomgpsd (Quectel, gpsLocation at 1 Hz) both use it.
"""
import math
import threading
import time

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.common.swaglog import cloudlog

PARAM = "BPCarGps"
PARAM_INTERVAL_S = 5.0

MAX_CAR_AGE_NS = 2_500_000_000       # the APIM sends at 1 Hz
UBLOX_HOLD_NS = 2_500_000_000        # u-blox keeps the channel this long after its last fix
PUBLISH_INTERVAL_NS = 100_000_000    # 10 Hz, the u-blox's rate
QCOM_PUBLISH_INTERVAL_NS = 1_000_000_000  # 1 Hz, the Quectel's rate
EXTRAPOLATION_ACCURACY_PER_S = 2.0   # m
# A device fix worse than this, and worse than the car's, counts as no fix: a GNSS-blocking windshield film
# can leave the receiver with a weak fix instead of none. Two limits so a fix near the line doesn't flap.
POOR_FIX_ACCURACY = 20.0             # m, hand over to the car above this
GOOD_FIX_ACCURACY = 10.0             # m, take back from the car at or below this
EARTH_RADIUS = 6_378_137.0           # m


class CarGpsFallback:
  def __init__(self, service: str = 'gpsLocationExternal', publish_interval_ns: int = PUBLISH_INTERVAL_NS):
    self.service = service
    self.publish_interval_ns = publish_interval_ns
    self.enabled = False
    self.car = None
    self.last_ublox_fix_ns = -UBLOX_HOLD_NS
    self.last_publish_ns = 0
    self.using_car = False

  def update_car(self, gps):
    self.car = gps if gps.hasFix and gps.frameMonoTime > 0 else None

  def on_ublox(self, dat, now_ns: int):
    if self._device_fix_usable(getattr(dat, self.service), now_ns):
      self.last_ublox_fix_ns = now_ns
      self.last_publish_ns = now_ns
      self.using_car = False
      return dat
    car = self._car_message(now_ns)
    self.last_publish_ns = now_ns
    self.using_car = car is not None
    return car if car is not None else dat

  def _device_fix_usable(self, gps, now_ns: int) -> bool:
    if not gps.hasFix:
      return False
    # Quectel leaves horizontalAccuracy at 0; same estimate as the GPS fuser
    accuracy = gps.horizontalAccuracy if gps.horizontalAccuracy > 0 else math.sqrt(3) * gps.verticalAccuracy
    if accuracy <= (GOOD_FIX_ACCURACY if self.using_car else POOR_FIX_ACCURACY):
      return True
    car = self._car_fix(now_ns)
    return car is None or accuracy <= car[0].horizontalAccuracy + EXTRAPOLATION_ACCURACY_PER_S * car[1]

  def on_idle(self, now_ns: int):
    """The car's fix when the u-blox has been silent for a publish interval."""
    if now_ns - self.last_publish_ns < self.publish_interval_ns:
      return None
    car = self._car_message(now_ns)
    if car is not None:
      self.last_publish_ns = now_ns
    return car

  def _car_fix(self, now_ns: int):
    """The car's fix and its age in seconds, or None when off, absent or stale."""
    car = self.car
    if not self.enabled or car is None:
      return None
    age_ns = now_ns - car.frameMonoTime
    if not 0 <= age_ns <= MAX_CAR_AGE_NS:
      return None
    return car, age_ns / 1e9

  def _car_message(self, now_ns: int):
    fix = self._car_fix(now_ns)
    if fix is None or now_ns - self.last_ublox_fix_ns < UBLOX_HOLD_NS:
      return None
    car, age = fix

    north, east = car.vNED[0] * age, car.vNED[1] * age
    lat = car.latitude + math.degrees(north / EARTH_RADIUS)
    lon = car.longitude + math.degrees(east / (EARTH_RADIUS * max(math.cos(math.radians(car.latitude)), 1e-6)))

    dat = messaging.new_message(self.service, valid=True)
    dat.logMonoTime = now_ns
    gps = getattr(dat, self.service)
    gps.source = log.GpsLocationData.SensorSource.car
    gps.hasFix = True
    gps.flags = 1   # gnssFixOK
    gps.latitude, gps.longitude, gps.altitude = lat, lon, car.altitude
    gps.speed, gps.bearingDeg, gps.vNED = car.speed, car.bearingDeg, list(car.vNED)
    gps.horizontalAccuracy = car.horizontalAccuracy + EXTRAPOLATION_ACCURACY_PER_S * age
    gps.verticalAccuracy = car.verticalAccuracy
    gps.speedAccuracy = car.speedAccuracy
    gps.bearingAccuracyDeg = car.bearingAccuracyDeg
    gps.unixTimestampMillis = car.unixTimestampMillis + int(round(age * 1000))
    gps.satelliteCount = car.satelliteCount
    return dat


def car_gps_supported(CP) -> bool:
  """The setting applies to CAN FD Fords, whose APIM sends a GPS fix. True while no car is known yet."""
  if CP is None:
    return True
  try:
    from opendbc.car.ford.values import FordFlags
  except ImportError:   # an empty opendbc_repo on a device
    return True
  return CP.brand == "ford" and bool(CP.flags & FordFlags.CANFD)


def read_enabled(params) -> bool:
  """Off when the params library predates the key."""
  try:
    return bool(params.get_bool(PARAM))
  except Exception:
    return False


def now_ns() -> int:
  return int(time.monotonic() * 1e9)


class CarGpsUbloxd:
  def __init__(self, params, service: str = 'gpsLocationExternal', publish_interval_ns: int = PUBLISH_INTERVAL_NS):
    self.params = params
    self.fallback = CarGpsFallback(service, publish_interval_ns)
    self.sock = messaging.sub_sock('carStateBP', conflate=True)
    self.param_read = float('-inf')

  # an exception here must not stop ubloxd: fall back to the u-blox's own message
  def on_ublox(self, dat):
    try:
      return self.fallback.on_ublox(dat, now_ns())
    except Exception:
      cloudlog.exception("car_gps: on_ublox failed")
      return dat

  def poll(self):
    try:
      if time.monotonic() - self.param_read > PARAM_INTERVAL_S:
        self.fallback.enabled = read_enabled(self.params)
        self.param_read = time.monotonic()
      msg = messaging.recv_one_or_none(self.sock)
      if msg is not None:
        self.fallback.update_car(msg.carStateBP.gps)
      return self.fallback.on_idle(now_ns())
    except Exception:
      cloudlog.exception("car_gps: poll failed")
      return None


class CarGpsQcomgpsd:
  """qcomgpsd blocks on the modem's diag port, which goes quiet without a fix, so the car's fix is sent from a thread."""
  def __init__(self, params, pm):
    self.pm = pm
    self.gps = CarGpsUbloxd(params, 'gpsLocation', QCOM_PUBLISH_INTERVAL_NS)
    self.lock = threading.Lock()
    threading.Thread(target=self._run, daemon=True, name='car_gps').start()

  def send(self, dat):
    with self.lock:
      self.pm.send('gpsLocation', self.gps.on_ublox(dat))

  def _run(self):
    while True:
      time.sleep(0.1)
      with self.lock:
        idle = self.gps.poll()
        if idle is not None:
          self.pm.send('gpsLocation', idle)
