"""BluePilot (bp-full): TRON main on/off ends MADS (sunnypilot/car/ford/bluepilot/mads_main_off.py)."""
import unittest
from types import SimpleNamespace as NS

from opendbc.can import CANPacker, CANParser
from opendbc.car import structs
from opendbc.car.ford.values import CAR, FordFlags
from opendbc.sunnypilot.car.ford.bluepilot.mads_main_off import HS2_SCCM_CARS, MadsMainOffExt, REFUSED_FRAMES, WINDOW_FRAMES

ButtonType = structs.CarState.ButtonEvent.Type
DBC = "ford_lincoln_base_pt"
CAN = NS(main=0, camera=2)


def stock_buttons(**values):
  stock = dict(CANParser(DBC, [("Steering_Data_FD1", 10)], 0).vl["Steering_Data_FD1"])
  stock.update(values)
  return stock


def decode(msg):
  address, dat, bus = msg
  parser = CANParser(DBC, [("Steering_Data_FD1", 10)], bus)
  parser.update([(0, [(address, dat, bus)])])
  return parser.vl["Steering_Data_FD1"]


class Truck:
  """The frames the car state reads, and one step of car state then controller, as card runs them."""
  def __init__(self, tron=True, car_fingerprint=None, acc_adaptive=True):
    self.ext = MadsMainOffExt(NS(flags=FordFlags.TRON if tron else 0, carFingerprint=car_fingerprint))
    self.packer = CANPacker(DBC)
    self.frame = 0
    self.main = 0
    self.cc_stat = 3
    self.mads = True
    self.op_enabled = False
    self.acc_adaptive = acc_adaptive
    self.stock = stock_buttons()

  def step(self):
    cp = NS(vl={"Steering_Data_FD1": {"CcButtnOnOffPress": self.main}, "EngBrakeData": {"CcStat_D_Actl": self.cc_stat}})
    ret = structs.CarState()
    ret.cruiseState.enabled = self.cc_stat in (4, 5)
    self.ext.update_carstate(ret, cp, self.acc_adaptive)
    CS = NS(buttons_stock_values={**self.stock, "CcButtnOnOffPress": self.main})
    sends = self.ext.update_controller(NS(enabled=self.op_enabled), NS(mads=NS(enabled=self.mads)), CS,
                                       self.packer, CAN, self.frame)
    self.frame += 1
    return ret, list(self.ext.button_events), sends

  def run(self, frames):
    return [self.step() for _ in range(frames)]

  def press_main(self, frames=15):
    self.main = 1
    out = self.run(frames)
    self.main = 0
    return out


class TestMadsMainOff(unittest.TestCase):
  def test_engage_is_hidden_and_off_is_pressed_until_cruise_is_off(self):
    t = Truck()
    t.run(5)
    t.main = 1
    out = t.run(5)                   # the truck engages 0.05 s into the press, as on the route
    t.cc_stat = 5
    out += t.run(10)                 # engaged, main still held: hidden, no Off yet
    t.main = 0
    after = t.run(20)                # released: Off on both buses every BUTTONS_STEP frames
    self.assertTrue(all(not r.cruiseState.enabled for r, _, _ in out + after))
    self.assertFalse(any(s for _, _, s in out))
    sends = [s for _, _, s in after if s]
    self.assertEqual(len(sends), 4)
    for msgs in sends:
      self.assertEqual(sorted(bus for _, _, bus in msgs), [CAN.main, CAN.camera])
      for m in msgs:
        self.assertEqual((decode(m)["CcButtnOffPress"], decode(m)["CcButtnOnOffPress"]), (1, 0))
    t.cc_stat = 0                    # the truck turns cruise off: nothing more is pressed or hidden
    rest = t.run(30)
    self.assertFalse(any(s for _, _, s in rest))
    self.assertFalse(any(e for _, e, _ in rest))

  def test_refused_press_turns_mads_off_and_leaves_standby(self):
    t = Truck()
    t.run(3)
    out = t.press_main(15) + t.run(REFUSED_FRAMES + 10)   # cruise stays in standby (slow or braking)
    events = [e for _, e, _ in out if e]
    self.assertEqual(len(events), 1)
    self.assertEqual([(e.type, e.pressed) for e in events[0]], [(ButtonType.lkas, True), (ButtonType.lkas, False)])
    self.assertFalse(any(s for _, _, s in out))

  def test_off_ignored_gives_back_the_engage_after_the_window(self):
    t = Truck()
    t.run(3)
    t.press_main(5)
    t.cc_stat = 5
    out = t.run(WINDOW_FRAMES + 10)
    hidden = [not r.cruiseState.enabled for r, _, _ in out]
    self.assertTrue(all(hidden[:WINDOW_FRAMES - 10]))
    self.assertFalse(any(hidden[-5:]))
    self.assertFalse(any(s for _, _, s in out[-5:]))

  def test_nothing_unless_mads_only_in_standby(self):
    cases = {"openpilot engaged": dict(op_enabled=True), "MADS off": dict(mads=False), "cruise off": dict(cc_stat=0),
             "cruise active": dict(cc_stat=5)}
    for name, state in cases.items():
      with self.subTest(name):
        t = Truck()
        for k, v in state.items():
          setattr(t, k, v)
        t.run(3)
        out = t.press_main(15) + t.run(REFUSED_FRAMES + 10)
        self.assertFalse(any(s for _, _, s in out))
        self.assertFalse(any(e for _, e, _ in out))
        self.assertEqual([r.cruiseState.enabled for r, _, _ in out], [t.cc_stat in (4, 5)] * len(out))

  def test_not_tron_does_nothing(self):
    t = Truck(tron=False)
    t.run(3)
    t.press_main(5)
    t.cc_stat = 5
    out = t.run(30)
    self.assertTrue(all(r.cruiseState.enabled for r, _, _ in out))
    self.assertFalse(any(s for _, _, s in out))

  def test_stock_values_pass_through(self):
    t = Truck()
    t.stock = stock_buttons(TurnLghtSwtch_D_Stat=1)
    t.run(3)
    t.press_main(5)
    t.cc_stat = 5
    sends = [s for _, _, s in t.run(20) if s]
    self.assertEqual(decode(sends[0][0])["TurnLghtSwtch_D_Stat"], 1)

  def test_hs2_sccm_uses_camera_cancel_and_lkas_event(self):
    # HS2-SCCM TRON cars (Maverick, Bronco Sport, Mach-E, Mustang): never emit dead 0x083 CcButtnOffPress;
    # ask CarController.tron_acc_cancel to drop PCM back to standby (3) via 0x3E0, then emit synthetic lkas to end MADS
    for car in HS2_SCCM_CARS:
      with self.subTest(car=car):
        t = Truck(car_fingerprint=car)
        t.run(5)
        t.main = 1
        out = t.run(5)
        t.cc_stat = 5
        out += t.run(5)
        self.assertFalse(t.ext.cancel_acc)
        self.assertFalse(any(s for _, _, s in out))
        t.main = 0
        after = t.run(5)
        self.assertTrue(t.ext.cancel_acc)
        self.assertTrue(all(not r.cruiseState.enabled for r, _, _ in out + after))
        self.assertFalse(any(s for _, _, s in after))
        t.cc_stat = 3
        ret, events, sends = t.step()
        self.assertFalse(t.ext.cancel_acc)
        self.assertEqual([(e.type, e.pressed) for e in events], [(ButtonType.lkas, True), (ButtonType.lkas, False)])
        self.assertFalse(sends)

    # Normal Cruise on HS2-SCCM cannot cancel via 0x3E0: disarms immediately instead of hiding live cruise for 1 s
    t = Truck(car_fingerprint=CAR.FORD_MAVERICK_MK1_5, acc_adaptive=False)
    t.run(5)
    t.press_main(5)
    t.cc_stat = 5
    ret, events, sends = t.step()
    self.assertTrue(ret.cruiseState.enabled)
    self.assertFalse(t.ext.cancel_acc)
    self.assertFalse(events)
    self.assertFalse(sends)


if __name__ == "__main__":
  unittest.main()
