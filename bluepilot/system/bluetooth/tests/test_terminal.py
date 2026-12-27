import fcntl
import hmac
import os
from pathlib import Path
import pty
import struct
import subprocess
import sys
import tempfile
import termios
import time
import unittest
from unittest.mock import Mock, patch
from uuid import uuid4

from bluepilot.system.bluetooth import bond, pairing, session, setup, terminal


class TestTerminal(unittest.TestCase):
  def setUp(self):
    state = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.enterContext(patch.object(setup, "STATE", state))
    self.enterContext(patch.object(pairing, "LOCK", state / "pairing.lock"))
    self.enterContext(patch.object(bond, "BOND_FILE", state / "bond.json"))
    self.parked = self.enterContext(patch.object(pairing, "parked", return_value=True))
    self.bond = bond.enroll(uuid4())
    self.shell = Mock()
    self.shell.read.return_value = b""
    self.start = Mock(return_value=self.shell)
    self.backend = terminal.Terminal(lambda: pairing.parked() and bond.trusted(self.bond), self.start, identity=self.bond)
    self.addCleanup(self.backend.close)

  def command(self, operation, argument=0, fragment=b""):
    return self.backend.command(operation, argument, fragment)

  def approve(self, decision):
    token = terminal.pending_request()
    self.assertIsNotNone(token)
    self.assertTrue(terminal.answer(token, decision))
    return token

  def test_request_needs_current_approval_before_any_input(self):
    self.assertEqual(self.command(68), bytes([terminal.WAITING]))
    self.start.assert_not_called()
    self.assertFalse(terminal.answer(terminal.pending_request(), "write_once"))
    with self.assertRaises(ValueError):
      self.command(70, 1)
    self.assertFalse(terminal.answer("wrong", "always"))
    self.approve("deny")
    self.assertEqual(self.command(69), bytes([terminal.DENIED]))
    self.start.assert_not_called()
    self.assertEqual(self.command(68), bytes([terminal.WAITING]))
    self.approve("once")
    self.shell.read.return_value = b"comma$ "
    self.assertEqual(self.command(69), bytes([terminal.RUNNING]) + b"comma$ ")
    self.assertEqual(self.command(70, 0, b"pwd\n"), bytes([terminal.RUNNING]))
    self.command(70, 4)
    self.shell.write.assert_any_call(b"pwd\n")
    self.shell.write.assert_called_with(b"\x03")
    self.command(71)
    self.shell.close.assert_called_once()
    self.assertEqual(self.command(68), bytes([terminal.WAITING]))

  def test_writable_request_never_uses_or_changes_a_remembered_approval(self):
    size = terminal.PTY_MODE | 24 << 12 | 80
    self.command(68, size)
    self.approve("always")
    self.command(69)
    with self.assertRaises(PermissionError):
      self.command(terminal.OPEN_WRITABLE, size)
    self.command(71)
    self.start.reset_mock()
    remembered = bond.terminal_approval_path(self.bond).read_bytes()
    for bad in (0, 24 << 12 | 80, terminal.PTY_MODE | 1 << 12 | 80):
      with self.assertRaises(ValueError):
        self.command(terminal.OPEN_WRITABLE, bad)
    self.assertEqual(self.command(terminal.OPEN_WRITABLE, size), bytes([terminal.WAITING]))
    token = terminal.pending_request()
    self.assertTrue(terminal.requests_writes(token))
    for decision in ("once", "always"):
      self.assertFalse(terminal.answer(token, decision))
    self.assertEqual(self.command(69), bytes([terminal.WAITING]))
    self.start.assert_not_called()
    self.approve("write_once")
    self.assertEqual(self.command(69), bytes([terminal.RUNNING]))
    self.start.assert_called_once_with((24, 80), writable=True)
    with self.assertRaises(PermissionError):
      self.command(68, size)
    self.command(71)
    self.assertEqual(self.command(terminal.OPEN_WRITABLE, size), bytes([terminal.WAITING]))
    self.assertFalse(terminal.answer(token, "write_once"))
    self.approve("deny")
    self.assertEqual(self.command(69), bytes([terminal.DENIED]))
    self.assertEqual(bond.terminal_approval_path(self.bond).read_bytes(), remembered)
    self.assertEqual(self.command(68, size), bytes([terminal.RUNNING]))
    self.start.assert_called_with((24, 80))

  def test_writable_approval_rejects_a_generic_answer_and_expires_or_ends_when_leaving_park(self):
    size = terminal.PTY_MODE | 22 << 12 | 80
    self.command(terminal.OPEN_WRITABLE, size)
    setup.put(terminal._path("answer"), f"{terminal.pending_request()}:always")
    self.assertEqual(self.command(69), bytes([terminal.DENIED]))
    self.assertFalse(bond.terminal_approval_path(self.bond).exists())
    self.command(terminal.OPEN_WRITABLE, size)
    self.approve("write_once")
    self.backend.until = time.monotonic() - 1
    self.assertEqual(self.command(69), bytes([terminal.DENIED]))
    self.start.assert_not_called()
    self.command(terminal.OPEN_WRITABLE, size)
    self.approve("write_once")
    self.command(69)
    self.parked.return_value = False
    self.backend.maintain()
    self.shell.close.assert_called_once()
    self.assertEqual(self.backend.state, terminal.CLOSED)
    self.assertFalse(bond.terminal_approval_path(self.bond).exists())

  def test_writable_shell_uses_the_device_login_and_protects_pairing_data(self):
    user = Mock(pw_uid=1000, pw_shell="/bin/bash", pw_dir="/home/comma")
    with (patch.object(terminal.subprocess, "run") as run, patch.object(terminal, "_stop_unit"),
          patch.object(terminal.pwd, "getpwnam", return_value=user) as lookup):
      shell = terminal.Shell((24, 80), writable=True)
      command = run.call_args.args[0]
      shell.close()
      lookup.assert_called_once_with("comma")
    self.assertEqual(command[-3:], ["--", "/bin/bash", "-il"])
    self.assertFalse(any("ProtectSystem=" in option or "PrivateTmp=" in option or "PS1=" in option for option in command))
    for part in ("--uid=comma", "--working-directory=/home/comma", "--setenv=HOME=/home/comma", "--setenv=SHELL=/bin/bash",
                 f"--property=InaccessiblePaths={setup.STATE}", "--property=RuntimeMaxSec=600"):
      self.assertIn(part, command)

  def test_missing_or_root_account_cannot_open_a_login_shell(self):
    with patch.object(terminal.pwd, "getpwnam", side_effect=[KeyError, Mock(pw_uid=0)]), patch.object(terminal.subprocess, "run") as run:
      for size in (None, (24, 80), (24, 80)):
        with self.assertRaises(PermissionError):
          terminal.Shell(size, writable=True)
      run.assert_not_called()

  def test_remembered_approval_is_removed_when_phone_is_forgotten(self):
    self.command(68)
    self.approve("always")
    self.assertEqual(self.command(69), bytes([terminal.RUNNING]))
    self.command(71)
    self.assertEqual(self.command(68), bytes([terminal.RUNNING]))
    self.assertIsNone(terminal.pending_request())
    approval = bond.terminal_approval_path(self.bond)
    self.assertTrue(approval.exists())
    bond.forget(self.bond)
    self.backend.maintain()
    self.assertEqual(self.backend.state, terminal.CLOSED)
    self.assertFalse(approval.exists())
    with self.assertRaises(PermissionError):
      self.command(68)

  def test_leaving_park_or_stopping_polls_ends_shell(self):
    self.command(68)
    self.approve("always")
    self.command(69)
    self.parked.return_value = False
    self.backend.maintain()
    self.shell.close.assert_called_once()
    self.parked.return_value = True
    self.command(68)
    self.backend.last_poll -= terminal.POLL_GRACE_SECONDS + 1
    self.backend.maintain()
    self.assertEqual(self.backend.state, terminal.CLOSED)
    self.assertEqual(self.shell.close.call_count, 2)

  def test_an_expired_or_answered_request_cannot_be_reused(self):
    with patch.object(terminal.time, "monotonic", return_value=100):
      self.command(68)
      token = terminal.pending_request()
    with patch.object(terminal.time, "monotonic", return_value=100 + terminal.APPROVAL_SECONDS):
      self.assertFalse(terminal.answer(token, "always"))
      self.assertEqual(self.command(69), bytes([terminal.DENIED]))
    self.command(68)
    fresh = self.approve("once")
    self.assertNotEqual(token, fresh)
    self.assertFalse(terminal.answer(fresh, "always"))
    self.assertEqual(self.command(69), bytes([terminal.RUNNING]))
    self.assertFalse(bond.terminal_approval_path(self.bond).exists())

  def test_an_always_answer_is_remembered_for_the_phone_that_asked(self):
    self.command(68)
    self.approve("always")
    self.assertEqual(self.command(69), bytes([terminal.RUNNING]))
    self.command(71)
    other = bond.enroll(self.bond.service)
    second = terminal.Terminal(lambda: pairing.parked() and bond.trusted(other), self.start, identity=other)
    self.addCleanup(second.close)
    # Another paired phone still needs the driver's approval on the comma, which names the phone asking
    bond.set_phone_name(other, b"Pat's phone")
    self.assertEqual(second.command(68, 0, b""), bytes([terminal.WAITING]))
    self.assertIsNotNone(terminal.pending_request())
    self.assertEqual(terminal.requesting_phone(), "Pat's phone")
    bond.set_phone_name(other, b"")
    self.assertEqual(terminal.requesting_phone(), "Phone 2")
    # The first phone's remembered answer still opens its own shell at once
    self.assertEqual(self.command(68), bytes([terminal.RUNNING]))

  def test_encrypted_protocol_requires_bond_and_closes_on_session_teardown(self):
    self.enterContext(patch.object(terminal, "available", return_value=True))
    self.enterContext(patch.object(terminal, "Terminal", return_value=self.backend))
    params = Mock()
    params.get_bool.return_value = True
    nonce = b"testtest"
    secret = self.bond.secret
    body = struct.pack(">II", 1, 68 << 24)
    key = hmac.digest(secret, session.COMMAND_KEY + nonce, "sha256")
    request = body + hmac.digest(key, body, "sha256")[:12]
    with self.assertRaises(PermissionError):
      session.Session(secret, nonce, params).command(request)
    connection = session.Session(secret, nonce, params, trusted=self.bond)
    with self.assertRaises(PermissionError):
      connection.command(request[:-1] + bytes([request[-1] ^ 1]))
    connection.command(request)
    self.assertIsNotNone(terminal.pending_request())
    connection.close()
    self.assertIsNone(terminal.pending_request())
    self.start.assert_not_called()

  def test_pty_session_opens_with_a_window_and_resizes_only_while_running(self):
    size = terminal.PTY_MODE | 40 << 12 | 100
    self.assertEqual(self.command(68, size), bytes([terminal.WAITING]))
    with self.assertRaises(ValueError):
      self.command(terminal.RESIZE, 30 << 12 | 90)
    self.approve("once")
    self.shell.read.return_value = b"\x1b[1;34mcomma\x1b[0m$ "
    self.assertEqual(self.command(69), bytes([terminal.RUNNING]) + b"\x1b[1;34mcomma\x1b[0m$ ")
    self.start.assert_called_once_with((40, 100))
    self.shell.read.return_value = b"l"
    self.assertEqual(self.command(70, 0, b"l"), bytes([terminal.RUNNING]) + b"l", "a keystroke returns its echo")
    self.command(70, 0, b"x" * terminal.PTY_INPUT_LIMIT)
    with self.assertRaises(ValueError):
      self.command(70, 0, b"x" * (terminal.PTY_INPUT_LIMIT + 1))
    self.command(terminal.RESIZE, 30 << 12 | 90)
    self.shell.resize.assert_called_once_with(30, 90)
    for bad in (1 << 12 | 90, 30 << 12 | 1, 400 << 12 | 90, 30 << 12 | 900):
      with self.assertRaises(ValueError):
        self.command(terminal.RESIZE, bad)
    self.command(71)
    self.shell.close.assert_called_once()
    with self.assertRaises(ValueError):
      self.command(terminal.RESIZE, 30 << 12 | 90)

  def test_legacy_session_keeps_its_limits_and_cannot_resize(self):
    self.command(68)
    self.approve("once")
    self.command(69)
    self.start.assert_called_once_with()
    self.shell.read.return_value = b"echo"
    self.assertEqual(self.command(70, 0, b"l"), bytes([terminal.RUNNING]), "an older app does not expect output here")
    with self.assertRaises(ValueError):
      self.command(70, 0, b"x" * (terminal.INPUT_LIMIT + 1))
    with self.assertRaises(ValueError):
      self.command(terminal.RESIZE, 30 << 12 | 90)
    with self.assertRaises(ValueError):
      self.command(68, 1)

  def test_pty_shell_unit_gets_a_color_terminal_and_the_tmux_socket(self):
    calls = []
    with (patch.object(terminal.subprocess, "run", side_effect=lambda command, **kwargs: calls.append(command)),
          patch.object(terminal, "_tmux_directory", return_value="/tmp/tmux-1000"),
          patch.object(terminal, "_stop_unit")):
      shell = terminal.Shell((30, 90))
      self.addCleanup(shell.close)
      self.assertEqual((shell.input_limit, shell.output_limit), (terminal.PTY_INPUT_LIMIT, terminal.PTY_OUTPUT_LIMIT))
      rows, columns = struct.unpack("HHHH", fcntl.ioctl(shell.master, termios.TIOCGWINSZ, b"\0" * 8))[:2]
      self.assertEqual((rows, columns), (30, 90))
      shell.resize(50, 120)
      self.assertEqual(struct.unpack("HHHH", fcntl.ioctl(shell.master, termios.TIOCGWINSZ, b"\0" * 8))[:2], (50, 120))
      legacy = terminal.Shell()
      self.addCleanup(legacy.close)
    pty_command, legacy_command = calls
    self.assertIn("--setenv=TERM=xterm-256color", pty_command)
    self.assertIn("--property=BindPaths=-/tmp/tmux-1000", pty_command)
    self.assertIn("--setenv=TERM=dumb", legacy_command)
    self.assertFalse(any("BindPaths" in part for part in legacy_command))
    for command in calls:
      # The sandbox is the same for both: the shell runs as comma, cannot gain privileges and sees no pairing state.
      for part in ("--uid=comma", "--property=NoNewPrivileges=yes", "--property=ProtectSystem=strict", "--property=PrivateTmp=yes",
                   f"--property=InaccessiblePaths={setup.STATE}", "--property=RuntimeMaxSec=600"):
        self.assertIn(part, command)

  def test_pty_reads_real_shell_output_and_interrupts_foreground_command(self):
    # Exercise the PTY transport with a local child. AGNOS launches its child through systemd.
    child_code = "import fcntl,os,termios; fcntl.ioctl(0,termios.TIOCSCTTY,0); os.execl('/bin/sh','sh','-i')"
    master, slave = pty.openpty()
    os.set_blocking(master, False)
    child = subprocess.Popen([sys.executable, "-c", child_code],
                             stdin=slave, stdout=slave, stderr=slave, start_new_session=True)
    os.close(slave)
    self.addCleanup(os.close, master)
    self.addCleanup(child.wait, 3)
    self.addCleanup(child.kill)
    shell = terminal.Shell.__new__(terminal.Shell)
    shell.master, shell.pending = master, bytearray()
    self.assertTrue(termios.tcgetattr(master))
    fcntl.ioctl(master, termios.TIOCSWINSZ, struct.pack("HHHH", 24, 80, 0, 0))

    def read_until(marker):
      received = b""
      until = time.monotonic() + 3
      while marker not in received and time.monotonic() < until:
        received += shell.read() or b""
        time.sleep(0.01)
      self.assertIn(marker, received)

    shell.write(b"printf '%s_%s\\n' HELLO PTY\n")
    read_until(b"HELLO_PTY")

    def wait_for_foreground(shell_active):
      # The PTY can echo a command before sh has started the job or transferred the terminal to it.
      until = time.monotonic() + 3
      while time.monotonic() < until:
        foreground = os.tcgetpgrp(master)
        if foreground > 0 and (foreground == child.pid) == shell_active:
          return
        time.sleep(0.01)
      self.fail(f"Expected {'shell' if shell_active else 'sleep'} in foreground, got process group {foreground}")

    wait_for_foreground(True)
    shell.write(b"sleep 15\n")
    wait_for_foreground(False)
    shell.write(b"\x03")
    wait_for_foreground(True)
    shell.write(b"printf '%s_%s\\n' STILL HERE\n")
    read_until(b"STILL_HERE")
