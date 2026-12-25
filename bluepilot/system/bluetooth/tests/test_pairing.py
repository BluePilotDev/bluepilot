import asyncio
import fcntl
import hmac
import os
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch
from uuid import UUID, uuid4

from bluepilot.system.bluetooth import bond, companion_gatt, first_boot, pair_code, pairing, session, setup


class TestCompanionPairing(unittest.TestCase):
  def setUp(self):
    temp = self.enterContext(tempfile.TemporaryDirectory())
    self.root = Path(temp)
    self.params = self.root / "params"
    self.params.mkdir()
    (self.params / "IsOffroad").write_text("1")
    self.enterContext(patch.multiple(setup, STATE=self.root, ENABLED=self.root / "enabled",
                                     BOOT_ID=self.root / "boot-id"))
    setup.ENABLED.touch()
    setup.BOOT_ID.write_text("test-boot")
    self.enterContext(patch.multiple(pairing, PAIRING=self.root / "pairing.json",
                                     LOCK=self.root / "lock", PARAMS=self.params))
    self.enterContext(patch.multiple(bond, BOND_FILE=self.root / "bond.json", PHONE_FILE=self.root / "phone.json"))

  def request(self, grant):
    nonce = bytes(range(1, 9))
    return nonce + hmac.digest(grant.secret, pairing.REQUEST_PREFIX + nonce, "sha256")[:12]

  def test_reply_matches_phone_vector_and_window_is_single_use(self):
    secret = bytes(range(32))
    service = uuid4()
    with patch.object(pairing.secrets, "token_bytes", return_value=secret), patch.object(bond, "uuid4", return_value=service):
      grant = pairing.open_window()
    self.assertEqual(pairing.PAIRING.stat().st_mode & 0o777, 0o600)
    self.assertEqual(self.request(grant).hex(), "0102030405060708ac1b2869c3c0fdb12875087d")
    (self.params / pairing.SETTING).write_text("1")
    self.assertEqual(pairing.read_setting(grant, self.request(grant)).hex(), "c106f23d6e6828b58ec01eb36d69f11869")
    with self.assertRaises(PermissionError):
      pairing.read_setting(grant, self.request(grant))

  def test_invalid_authentication_leaves_window_available(self):
    grant = pairing.open_window()
    with self.assertRaises(PermissionError):
      pairing.read_setting(grant, bytes(20))
    self.assertEqual(pairing.active_grant(), grant)

  def test_first_boot_pairing_needs_a_live_parked_lease_through_enrollment(self):
    self.enterContext(patch.object(first_boot, "PARKED_LEASE", self.root / "first-boot-parked"))
    with self.assertRaises(PermissionError):
      pairing.open_window(during_first_boot=True)
    first_boot.refresh_parked(time.monotonic())
    grant = pairing.open_window(during_first_boot=True)
    self.assertEqual(pairing.active_grant(), grant)
    with patch.object(first_boot.time, "monotonic", return_value=time.monotonic() + first_boot.PARKED_LEASE_SECONDS):
      self.assertIsNone(pairing.active_grant())
    first_boot.refresh_parked(time.monotonic())
    self.assertEqual(pairing.active_grant(), grant)
    first_boot.clear_parked()
    self.assertIsNone(pairing.active_grant())
    with self.assertRaises(PermissionError):
      bond.enroll(grant.service, during_first_boot=True)
    self.assertFalse(bond.paired())

  def test_expired_window_wrong_boot_and_onroad_are_rejected(self):
    grant = pairing.open_window()
    with patch.object(time, "monotonic", return_value=grant.expires):
      with self.assertRaises(PermissionError):
        pairing.read_setting(grant, self.request(grant))
    setup.BOOT_ID.write_text("future-boot")
    self.assertIsNone(pairing.active_grant())
    (self.params / "IsOffroad").write_text("0")
    with self.assertRaises(PermissionError):
      pairing.open_window()

  def test_pairing_name_and_code_are_confined_to_the_active_window(self):
    grant = pairing.open_window()
    ad = companion_gatt.PairingAdvertisement(grant)
    self.assertEqual(ad.LocalName, f"BP-{grant.tag()}")
    self.assertFalse(hasattr(companion_gatt.Advertisement(str(grant.service)), "LocalName"))
    self.assertRegex(grant.digits(), r"^[0-9]{6}$")
    self.assertIsNone(pair_code.display(grant))
    exchange = pair_code.Exchange(grant)
    with patch.object(pair_code, "sodium", return_value=True):
      exchange.write("phone", b"\x01")
      self.assertEqual(pair_code.display(grant), grant.digits())
      with self.assertRaises(PermissionError):
        exchange.read("other")
      with self.assertRaises(PermissionError):
        exchange.write("other", bytes([2]) + bytes(16))
      (self.params / "IsOffroad").write_text("0")
      with self.assertRaises(PermissionError):
        exchange.read("phone")
      (self.params / "IsOffroad").write_text("1")
      with patch.object(time, "monotonic", return_value=grant.expires):
        with self.assertRaises(PermissionError):
          exchange.write("phone", b"\x01")
      pairing.close_window(grant)
      with self.assertRaises(PermissionError):
        exchange.write("phone", b"\x01")

  def test_bad_codes_lock_across_reconnections_but_leave_qr_available(self):
    grant = pairing.open_window()
    with (patch.object(pair_code, "sodium", return_value=True),
          patch.object(pair_code, "respond", return_value=(bytes(32), b"x" * 32, bytes(32), bytes(32)))):
      for _ in range(3):
        exchange = pair_code.Exchange(grant)
        exchange.write("phone", b"\x01")
        for step in (2, 3, 4):
          exchange.write("phone", bytes([step]) + bytes(16))
        with self.assertRaises(PermissionError):
          exchange.write("phone", bytes([5]) + bytes(16))
        self.assertIsNone(exchange.key)
      self.assertEqual(pair_code.display(grant), "locked")
      with self.assertRaises(PermissionError):
        pair_code.Exchange(grant).write("phone", b"\x01")
      (self.params / pairing.SETTING).write_text("1")
      self.assertTrue(pairing.read_setting(grant, self.request(grant)))
      self.assertIsNone(pair_code.display(pairing.open_window()))

  @unittest.skipUnless(pair_code.sodium(), "libsodium unavailable")
  def test_phone_vector_through_gatt_and_one_use_session(self):
    service = UUID("00000000-0000-4000-8000-000000000001")
    with patch.object(bond, "pairing_service", return_value=service):
      grant = pairing.open_window()
    gatt = companion_gatt.SettingCharacteristic(grant)
    options = {"device": companion_gatt.Variant("o", "/phone")}
    read = gatt.ReadValue.__wrapped__

    def write(packet):
      asyncio.run(gatt._write(packet, options))

    def send(step, value):
      write(bytes([step]) + value[:16])
      write(bytes([step + 1]) + value[16:])
      return read(gatt, options)[:20] + read(gatt, dict(options, offset=companion_gatt.Variant("q", 20)))

    write(b"\x01")
    self.assertEqual(read(gatt, options)[2:], grant.tag().encode())
    with (patch.object(pairing.Grant, "digits", return_value="000123"),
          patch.object(pair_code.sodium(), "crypto_core_ed25519_scalar_random", lambda y: setattr(y, "raw", bytes([6]) * 32))):
      server = send(2, bytes.fromhex("43824dbaff4d83e3d74f1c022f1337b622519b111f7d33ad59074476daa4f804"))
      self.assertEqual(server.hex(), "348c3a8fa197f1e6e21c60ca28941664b7ed5c960432f8e2f6c2bffb1dfef6e1")
      reply = send(4, bytes.fromhex("53459eb7d506aed9c07d93e1f942332123a1c6d8fc6f8e313964d937d380ac91"))
      self.assertEqual(reply.hex(), "e1f4a30b95307cf48c2b5f89f71bb87180013c22a01ddb7580fbd3f6e13cc8f8")
    key = bytes.fromhex("9cb0674c973e1cfe2b45a5349003bed7ee42eb31e28968a16d774aede01dd38e")
    nonce = bytes(8)
    proof = nonce + hmac.digest(key, session.SESSION_REQUEST + nonce, "sha256")[:12]
    with self.assertRaises(companion_gatt.DBusError):
      asyncio.run(gatt._write(proof, {"device": companion_gatt.Variant("o", "/other")}))
    with patch("bluepilot.system.bluetooth.service_params.ServiceParams"), patch.object(session.Session, "settings", return_value=b"\x00"):
      write(proof)
    self.assertIsNotNone(gatt.session)
    self.assertIsNone(pairing.active_grant())
    with self.assertRaises(PermissionError):
      session.authenticate(grant, proof, code_key=key)

  def test_closing_previous_code_leaves_new_code_available(self):
    old = pairing.open_window()
    with patch.object(bond, "pairing_service", return_value=old.service):
      new = pairing.open_window()
    pairing.close_window(old)
    self.assertEqual(pairing.active_grant(), new)
    pairing.close_window(new)
    self.assertIsNone(pairing.active_grant())


class TestPairingLock(unittest.TestCase):
  def setUp(self):
    self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.enterContext(patch.multiple(setup, STATE=self.root))
    self.enterContext(patch.multiple(pairing, LOCK=self.root / "pairing.lock"))

  def try_lock(self):
    with pairing.LOCK.open() as f:
      try:
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return True
      except BlockingIOError:
        return False

  @unittest.skipIf(os.geteuid() == 0, "root can write to any file, so this would pass without the fix")
  def test_a_lock_file_without_write_permission_can_be_taken(self):
    # The Companion service runs as root and creates the lock first; the screen (comma) cannot write to it
    pairing.LOCK.touch(mode=0o444)
    pairing.LOCK.chmod(0o444)
    with pairing.pairing_lock():
      pass

  def test_the_lock_excludes_while_held_and_is_created_when_missing(self):
    self.assertFalse(pairing.LOCK.exists())
    with pairing.pairing_lock():
      self.assertTrue(pairing.LOCK.exists())
      self.assertFalse(self.try_lock())
    self.assertTrue(self.try_lock())


class TestPhoneName(unittest.TestCase):
  def setUp(self):
    root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    params = root / "params"
    params.mkdir()
    (params / "IsOffroad").write_text("1")
    self.enterContext(patch.multiple(setup, STATE=root))
    self.enterContext(patch.multiple(bond, BOND_FILE=root / "bond.json", PHONE_FILE=root / "phone.json"))
    self.enterContext(patch.multiple(pairing, LOCK=root / "lock", PARAMS=params))

  def test_the_name_is_cleaned_shown_for_the_bond_and_removed_with_it(self):
    paired = bond.enroll(uuid4())
    bond.set_phone_name(paired, "  Sam\u2019s\n iPhone\x00 ".encode() + b"x" * 60)
    self.assertEqual([phone.name for phone in bond.listing()], [("Sam\u2019s iPhone " + "x" * 60)[:bond.MAX_PHONE_NAME]])
    with self.assertRaises(PermissionError):
      bond.set_phone_name(bond.Bond(uuid4(), bytes(32)), b"Other phone")
    # Naming keeps when the phone paired, which orders the comma's list
    paired_at = bond.listing()[0].paired
    bond.set_phone_name(paired, b"")
    self.assertEqual((bond.listing()[0].name, bond.listing()[0].paired), ("", paired_at))
    bond.revoke()
    self.assertEqual(bond.listing(), [])
    self.assertEqual(list(bond.BOND_FILE.parent.glob("phone*.json")), [])

