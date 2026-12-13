"""Up to bond.MAX_PHONES phones paired with one comma: what they share, what each keeps, and a single-phone pairing
from before carried over without pairing again."""
import hmac
import json
import struct
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from cryptography.hazmat.primitives.ciphers.aead import AESGCM
from uuid import UUID, uuid4

from bluepilot.system.bluetooth import bond, live, pairing, session, setup


class PhonesFixture(unittest.TestCase):
  def setUp(self):
    self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.params = self.root / "params"
    self.params.mkdir()
    (self.params / "IsOffroad").write_text("1")
    self.enterContext(patch.multiple(setup, STATE=self.root, ENABLED=self.root / "enabled", BOOT_ID=self.root / "boot-id"))
    setup.ENABLED.touch()
    setup.BOOT_ID.write_text("test-boot")
    self.enterContext(patch.multiple(pairing, PAIRING=self.root / "pairing.json", LOCK=self.root / "lock", PARAMS=self.params))
    self.enterContext(patch.multiple(bond, BOND_FILE=self.root / "bond.json", PHONE_FILE=self.root / "phone.json"))

  def pair(self):
    """A phone pairing through a window as the comma's UI opens one, enrolled for the window's service."""
    grant = pairing.open_window()
    pairing.close_window(grant)
    return bond.enroll(grant.service)

  def write_legacy(self, name="Old phone"):
    """The files a comma kept for its one phone before more could pair."""
    legacy = bond.Bond(uuid4(), bytes(range(32)))
    bond.BOND_FILE.write_text(json.dumps(legacy.payload()))
    bond.BOND_FILE.chmod(0o600)
    bond.BOND_FILE.with_suffix(".generation").write_text(str(UUID(int=7)))
    bond.BOND_FILE.with_suffix(".terminal").write_text(str(UUID(int=7)))
    bond.PHONE_FILE.write_text(json.dumps({"name": name}))
    return legacy



class TestPairedPhones(PhonesFixture):
  def test_every_phone_shares_the_comma_service_and_keeps_its_own_secret(self):
    first = self.pair()
    second = self.pair()
    third = self.pair()
    self.assertEqual({first.service, second.service, third.service}, {first.service})
    self.assertEqual(len({first.secret, second.secret, third.secret}), 3)
    self.assertEqual(bond.phones(), (first, second, third))
    self.assertTrue(all(bond.trusted(phone) for phone in (first, second, third)))
    self.assertFalse(bond.trusted(bond.Bond(first.service, bytes(32))))
    self.assertEqual(setup.read(self.root / "bond.service"), str(first.service))
    for phone in (first, second, third):
      credential = self.root / f"bond-{phone.id}.json"
      self.assertEqual(credential.stat().st_mode & 0o777, 0o600)
      self.assertEqual((self.root / f"phone-{phone.id}.json").stat().st_mode & 0o777, 0o644)

  def test_a_fourth_phone_is_refused_until_one_is_forgotten(self):
    phones = [self.pair() for _ in range(bond.MAX_PHONES)]
    with self.assertRaisesRegex(PermissionError, "Forget a phone"):
      pairing.open_window()
    self.assertIsNone(pairing.active_grant())
    with self.assertRaisesRegex(PermissionError, "Forget a phone"):
      bond.enroll(phones[0].service)
    self.assertEqual(len(bond.phones()), bond.MAX_PHONES)
    bond.revoke(phones[0].id)
    fourth = self.pair()
    self.assertEqual(bond.phones(), (*phones[1:], fourth))

  def test_a_window_for_another_comma_cannot_enroll(self):
    self.pair()
    with self.assertRaisesRegex(PermissionError, "another comma"):
      bond.enroll(uuid4())

  def test_the_comma_forgets_one_phone_and_keeps_the_others(self):
    first, second, third = self.pair(), self.pair(), self.pair()
    bond.set_phone_name(second, b"Pat's phone")
    generations = {phone.id: bond.generation(phone, initialize=True) for phone in (first, second, third)}
    bond.terminal_approval_path(second).write_text(str(generations[second.id]))
    self.assertEqual([phone.id for phone in bond.listing()], [first.id, second.id, third.id])
    self.assertEqual(bond.listing()[1].name, "Pat's phone")

    (self.params / "IsOffroad").write_text("0")
    with self.assertRaisesRegex(PermissionError, "Park"):
      bond.revoke(second.id)
    (self.params / "IsOffroad").write_text("1")
    bond.revoke(second.id)
    self.assertEqual(bond.phones(), (first, third))
    self.assertFalse(bond.trusted(second))
    self.assertEqual(bond.generations(), {generations[first.id], generations[third.id]})
    self.assertEqual(sorted(path.name for path in self.root.glob(f"*{second.id}*")), [])
    self.assertEqual(bond.generation(first), generations[first.id])
    self.assertEqual(setup.read(self.root / "bond.service"), str(first.service))

  def test_the_app_forgets_only_its_own_phone_and_the_last_one_frees_the_service(self):
    first, second = self.pair(), self.pair()
    bond.forget(second)
    self.assertEqual(bond.phones(), (first,))
    bond.forget(first)
    self.assertFalse(bond.paired())
    self.assertFalse((self.root / "bond.service").exists())
    self.assertNotEqual(self.pair().service, first.service)

  def test_terminal_approval_and_generation_belong_to_one_phone(self):
    first, second = self.pair(), self.pair()
    self.assertNotEqual(bond.terminal_approval_path(first), bond.terminal_approval_path(second))
    self.assertNotEqual(bond.generation(first, initialize=True), bond.generation(second, initialize=True))
    with self.assertRaises(PermissionError):
      bond.generation(bond.Bond(first.service, bytes(32)), initialize=True)

  def test_a_single_phone_from_before_stays_paired_without_pairing_again(self):
    legacy = self.write_legacy()
    self.assertEqual(bond.phones(), (legacy,))
    self.assertEqual(bond.phones()[0].id, bond.LEGACY)
    self.assertTrue(bond.paired())
    self.assertEqual([(phone.id, phone.name) for phone in bond.listing()], [(bond.LEGACY, "Old phone")])
    # Its exports and remembered terminal approval stay its own
    self.assertEqual(bond.generation(legacy), 7)
    self.assertEqual(bond.terminal_approval_path(legacy), bond.BOND_FILE.with_suffix(".terminal"))

    # The comma's UI can't read the credential to learn the service: a window waits for the Companion to record it
    with self.assertRaisesRegex(PermissionError, "starting"):
      pairing.open_window()
    with pairing.pairing_lock():
      bond.publish_service()
    second = self.pair()
    self.assertEqual(second.service, legacy.service)
    self.assertEqual(bond.phones(), (legacy, second))

    # Forgetting it removes only its files
    bond.revoke(bond.LEGACY)
    self.assertEqual(bond.phones(), (second,))
    for path in (bond.BOND_FILE, bond.PHONE_FILE, bond.BOND_FILE.with_suffix(".generation"), bond.BOND_FILE.with_suffix(".terminal")):
      self.assertFalse(path.exists(), path)

  def test_the_legacy_phone_reconnects_and_renames_itself(self):
    legacy = self.write_legacy()
    challenge, nonce = bytes(range(16)), bytes(range(8))
    tag = hmac.digest(legacy.secret, session.RECONNECT_REQUEST + challenge + nonce, "sha256")[:12]
    with patch("openpilot.common.params.Params", return_value=Mock()):
      connection, _ = session.reconnect(bond.phones(), challenge, nonce + tag)
    self.assertEqual(connection.phone, legacy)
    bond.set_phone_name(legacy, b"Renamed")
    self.assertEqual(bond.listing()[0].name, "Renamed")
    self.assertEqual(json.loads(bond.PHONE_FILE.read_text())["name"], "Renamed")


class TestPairingAgain(PhonesFixture):
  """A phone pairing again proves it holds its earlier secret for this comma (session.RETIRE_REQUEST), and the comma
  forgets that pairing as it saves the new one."""

  nonce = bytes(range(8))

  def enroll(self, retire=None):
    grant = pairing.open_window()
    pairing.close_window(grant)
    secret = bytes(range(40, 72))
    connection = session.Session(secret, self.nonce, Mock(), enrollment=grant.service)
    body = struct.pack(">II", 1, (6 << 24) | (1 if retire is not None else 0)) + (retire or b"")
    key = hmac.digest(secret, session.COMMAND_KEY + self.nonce, "sha256")
    reply = connection.command(body + hmac.digest(key, body, "sha256")[:12])
    response = AESGCM(hmac.digest(secret, session.RESPONSE_KEY + self.nonce, "sha256"))
    paired = json.loads(response.decrypt((1).to_bytes(12, "big"), reply, session.RESPONSE_AAD))
    return next(phone for phone in bond.phones() if phone.secret.hex() == paired["secret"])

  def retire_tag(self, secret):
    return hmac.digest(secret, session.RETIRE_REQUEST + self.nonce, "sha256")[:16]

  def test_the_phone_proof_matches_the_app_vector(self):
    self.assertEqual(hmac.digest(bytes(range(32)), session.RETIRE_REQUEST + bytes(range(8)), "sha256")[:16].hex(),
                     "4e4bc2994989f5aec927819f0acf1c2f")
    self.assertTrue(session.EXTENDED_CAPABILITIES & session.RETIRE_CAPABILITY)

  def test_pairing_again_replaces_only_the_phone_s_own_earlier_pairing(self):
    first, second = self.pair(), self.pair()
    again = self.enroll(self.retire_tag(second.secret))
    self.assertEqual(bond.phones(), (first, again))
    self.assertFalse(bond.trusted(second))

  def test_a_proof_for_no_saved_phone_retires_nothing(self):
    first = self.pair()
    again = self.enroll(self.retire_tag(bytes(32)))
    self.assertEqual(bond.phones(), (first, again))

  def test_an_older_app_pairing_again_takes_a_new_place(self):
    first = self.pair()
    again = self.enroll()
    self.assertEqual(bond.phones(), (first, again))

  def test_a_retire_proof_must_be_sixteen_bytes(self):
    self.pair()
    with self.assertRaises(ValueError):
      self.enroll(bytes(15))


class TestReconnectNamesThePhone(unittest.TestCase):
  def setUp(self):
    self.service = uuid4()
    self.first = bond.Bond(self.service, bytes(range(32)), "a" * 16)
    self.second = bond.Bond(self.service, bytes(range(1, 33)), "b" * 16)
    self.enterContext(patch.object(bond, "phones", return_value=(self.first, self.second)))
    self.enterContext(patch("openpilot.common.params.Params", return_value=Mock()))

  def test_a_parked_proof_opens_a_session_for_the_phone_that_made_it(self):
    challenge, nonce = bytes(16), bytes(range(8))
    with patch.object(session.pairing, "parked", return_value=True):
      for phone in (self.first, self.second):
        tag = hmac.digest(phone.secret, session.RECONNECT_REQUEST + challenge + nonce, "sha256")[:12]
        connection, _ = session.reconnect((self.first, self.second), challenge, nonce + tag)
        self.assertEqual(connection.phone, phone)
        self.assertEqual(connection.phone.id, phone.id)
      with self.assertRaises(PermissionError):
        session.reconnect((self.first, self.second), challenge, nonce + bytes(12))
      # A phone forgotten after the comma read the list is refused
      tag = hmac.digest(self.second.secret, session.RECONNECT_REQUEST + challenge + nonce, "sha256")[:12]
      with patch.object(bond, "phones", return_value=(self.first,)), self.assertRaises(PermissionError):
        session.reconnect((self.first, self.second), challenge, nonce + tag)

  def test_a_live_proof_opens_a_session_for_the_phone_that_made_it(self):
    offered, nonce = live.challenge(), bytes(range(8))
    with patch.object(live.pairing, "onroad", return_value=True):
      for phone in (self.first, self.second):
        tag = hmac.digest(phone.secret, live.DOMAIN + b" reconnect\0" + offered + nonce, "sha256")[:12]
        connection, _ = live.reconnect((self.first, self.second), offered, nonce + tag)
        self.assertEqual(connection.identity, phone)
        self.assertTrue(connection.credential_valid())
        with patch.object(bond, "phones", return_value=tuple(other for other in (self.first, self.second) if other != phone)):
          self.assertFalse(connection.credential_valid())
      with self.assertRaises(PermissionError):
        live.reconnect((self.first, self.second), offered, nonce + bytes(12))


if __name__ == "__main__":
  unittest.main()
