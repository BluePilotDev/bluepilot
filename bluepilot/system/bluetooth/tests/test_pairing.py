import fcntl
import hmac
import os
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch
from uuid import uuid4

from bluepilot.system.bluetooth import bond, pairing, setup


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

  def test_closing_previous_code_leaves_new_code_available(self):
    old = pairing.open_window()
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

