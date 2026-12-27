"""A parked Companion terminal and its local approval handshake."""
from errno import EIO
import fcntl
import json
import os
import pty
import pwd
import secrets
import struct
import subprocess
import termios
import time
from contextlib import suppress
from pathlib import Path

from bluepilot.system.bluetooth import bond, pairing, setup

WAITING, RUNNING, CLOSED, DENIED, FAILED = range(1, 6)
APPROVAL_SECONDS = 45
POLL_GRACE_SECONDS = 8
INPUT_LIMIT = 128
OUTPUT_LIMIT = 192
# A PTY session (op 68 with PTY_MODE set) renders in a real terminal emulator on the phone. Its replies fill one
# Bluetooth payload (496 bytes, less the state byte), input may fill a request, and op 77 resizes the window.
PTY_MODE = 1 << 23
PTY_INPUT_LIMIT = 480
PTY_OUTPUT_LIMIT = 495
RESIZE = 77
OPEN_WRITABLE = 135  # A fresh phone risk acknowledgement, followed by an explicit local decision.
COMMANDS = (68, 69, 70, 71, RESIZE, OPEN_WRITABLE)
DECISIONS = ("deny", "once", "always")
SHELL_USER = "comma"


def available():
  return os.geteuid() == 0 and Path("/run/systemd/system").is_dir()


def _path(name):
  return setup.STATE / f"terminal-{name}"


def _read_request():
  try:
    data = json.loads(setup.read(_path("request")))
    if (data["boot"] == setup.read(setup.BOOT_ID) and isinstance(data["until"], (int, float))
        and isinstance(data["token"], str) and len(data["token"]) == 32):
      return data["token"], data["until"], data.get("writable") is True
  except (ValueError, KeyError, TypeError):
    pass
  return None


def pending_request():
  request = _read_request() if pairing.parked() else None
  return request[0] if request is not None and time.monotonic() < request[1] else None


def requests_writes(token: str) -> bool:
  request = _read_request()
  return request is not None and request[0] == token and request[2]


def requesting_phone() -> str:
  """The name of the paired phone asking for the terminal, as the comma's list shows it, or "" if unknown."""
  try:
    phone_id = json.loads(setup.read(_path("request"))).get("phone")
  except (ValueError, AttributeError):
    return ""
  for place, phone in enumerate(bond.listing()):
    if phone_id and phone.id == phone_id:
      return phone.name or f"Phone {place + 1}"
  return ""


def answer(token, decision):
  with pairing.pairing_lock():
    if not token or pending_request() != token:
      return False
    if decision not in (("deny", "write_once") if requests_writes(token) else DECISIONS):
      return False
    setup.put(_path("answer"), f"{token}:{decision}")
    _path("request").unlink(missing_ok=True)
    return True


def window_size(argument):
  """Rows and columns packed as rows << 12 | columns, within what a phone or tablet can show."""
  rows, columns = (argument >> 12) & 0x7ff, argument & 0xfff
  if not (2 <= rows <= 300 and 2 <= columns <= 500):
    raise ValueError("Invalid terminal size")
  return rows, columns


def _set_window(descriptor, rows, columns):
  fcntl.ioctl(descriptor, termios.TIOCSWINSZ, struct.pack("HHHH", rows, columns, 0, 0))


def _tmux_directory():
  # The manager's tmux socket lives in /tmp/tmux-<uid>. A PTY shell sees it so `tmux attach -r -t comma` works.
  try:
    return f"/tmp/tmux-{pwd.getpwnam(SHELL_USER).pw_uid}"
  except KeyError:
    return None


def _stop_unit(unit):
  with suppress(OSError, subprocess.TimeoutExpired):
    subprocess.run(["systemctl", "stop", unit], capture_output=True, timeout=2, check=False)


def _login_shell():
  """Use the device's comma login, home and profile. No account or command comes from the phone."""
  try:
    user = pwd.getpwnam(SHELL_USER)
  except KeyError as error:
    raise PermissionError("Device login unavailable") from error
  if user.pw_uid == 0 or not os.path.isabs(user.pw_dir) or not os.path.isabs(user.pw_shell):
    raise PermissionError("Device login unavailable")
  return [f"--working-directory={user.pw_dir}", f"--setenv=HOME={user.pw_dir}", f"--setenv=SHELL={user.pw_shell}"], [user.pw_shell, "-il"]


class Shell:
  input_limit = INPUT_LIMIT
  output_limit = OUTPUT_LIMIT

  def __init__(self, size=None, *, writable=False):
    if writable:
      if size is None:
        raise PermissionError("A device login needs an interactive terminal")
      options, shell = _login_shell()
    else:
      options = ["--property=NoNewPrivileges=yes", "--property=ProtectSystem=strict", "--property=PrivateTmp=yes"]
      shell = ["/bin/bash", "--noprofile", "--norc", "-i"]
    self.unit = f"bluepilot-terminal-{secrets.token_hex(12)}.service"
    master, slave = pty.openpty()
    self.master = master
    self.pending = bytearray()
    if size is not None:
      self.input_limit, self.output_limit = PTY_INPUT_LIMIT, PTY_OUTPUT_LIMIT
    if size is None:
      environment = ["--setenv=TERM=dumb", "--setenv=PS1=comma$ "]
    else:
      environment = ["--setenv=TERM=xterm-256color", "--setenv=COLORTERM=truecolor", "--setenv=LANG=C.UTF-8"]
      if not writable:
        environment.append("--setenv=PS1=\\[\\e[1;34m\\]comma\\[\\e[0m\\]:\\[\\e[36m\\]\\w\\[\\e[0m\\]$ ")
        if (tmux := _tmux_directory()) is not None:
          environment.append(f"--property=BindPaths=-{tmux}")
    try:
      os.set_blocking(master, False)
      if size is not None:
        _set_window(master, *size)
      subprocess.run([
        "systemd-run", "--quiet", "--collect", "--unit", self.unit, "--service-type=exec",
        f"--uid={SHELL_USER}", *options, "--property=KillMode=control-group", "--property=ProtectControlGroups=yes",
        f"--property=InaccessiblePaths={setup.STATE}",
        "--property=KillSignal=SIGKILL", "--property=RuntimeMaxSec=600", "--property=TimeoutStartSec=3",
        f"--property=BindsTo={setup.COMPANION_UNIT}", f"--property=After={setup.COMPANION_UNIT}",
        "--property=StandardInput=tty-fail", "--property=StandardOutput=inherit", "--property=StandardError=inherit",
        f"--property=TTYPath={os.ttyname(slave)}", *environment,
        "--", *shell,
      ], capture_output=True, timeout=4, check=True)
    except (OSError, subprocess.SubprocessError):
      self.close()
      raise
    finally:
      os.close(slave)

  def write(self, data):
    if not 0 < len(data) <= self.input_limit or len(self.pending) + len(data) > 4096:
      raise ValueError("Terminal input buffer is full")
    self.pending.extend(data)
    self.flush()

  def flush(self):
    if self.pending:
      with suppress(BlockingIOError):
        del self.pending[:os.write(self.master, self.pending)]

  def read(self):
    try:
      self.flush()
      return os.read(self.master, self.output_limit) or None
    except BlockingIOError:
      return b""
    except OSError as error:
      if error.errno != EIO:
        raise
      return None

  def resize(self, rows, columns):
    _set_window(self.master, rows, columns)

  def close(self):
    try:
      _stop_unit(self.unit)
    finally:
      os.close(self.master)


class Terminal:
  def __init__(self, authorized, start_shell=Shell, *, identity=None):
    self.authorized = authorized
    # The paired phone asking: an "always" answer is remembered for this phone only (bond.terminal_approval_path)
    self.identity = identity
    self.start_shell = start_shell
    self.token = None
    self.until = 0.0
    self.shell = None
    self.state = CLOSED
    self.last_poll = 0.0
    self.size = None
    self.request_writes = False

  def maintain(self):
    now = time.monotonic()
    if self.state == WAITING and (now >= self.until or not self.authorized()):
      self.close(DENIED)
    elif self.state == RUNNING and (not self.authorized() or now - self.last_poll > POLL_GRACE_SECONDS):
      self.close()

  def close(self, state=CLOSED):
    self.request_writes = False
    token, self.token = self.token, None
    shell, self.shell = self.shell, None
    self.state = state
    try:
      if token is not None:
        with pairing.pairing_lock():
          request = _read_request()
          if request is not None and request[0] == token:
            _path("request").unlink(missing_ok=True)
          if setup.read(_path("answer")).partition(":")[0] == token:
            _path("answer").unlink(missing_ok=True)
    finally:
      if shell is not None:
        shell.close()

  def _open_shell(self, *, writable=False):
    if not self.authorized():
      self.close()
      return
    try:
      if writable:
        self.shell = self.start_shell(self.size, writable=True)
        self.request_writes = True
      else:
        self.shell = self.start_shell() if self.size is None else self.start_shell(self.size)
    except (OSError, subprocess.SubprocessError):
      self.close(FAILED)
      return
    if self.authorized():
      self.state = RUNNING
      self.last_poll = time.monotonic()
    else:
      self.close()

  def begin(self, size=None, *, writable=False):
    if self.state in (WAITING, RUNNING):
      if writable or self.request_writes:
        raise PermissionError("Close the current terminal first")
      return
    self.size = size
    with pairing.pairing_lock():
      if not self.authorized():
        raise PermissionError("Park and pair before opening the terminal")
      approval = bond.terminal_approval_path(self.identity)
      remembered = not writable and setup.read(approval) == str(bond.generation(self.identity, initialize=True))
      if not remembered:
        self.request_writes = writable
        self.token = secrets.token_hex(16)
        self.until = time.monotonic() + APPROVAL_SECONDS
        _path("answer").unlink(missing_ok=True)
        setup.put(_path("request"), json.dumps({"token": self.token, "until": self.until, "boot": setup.read(setup.BOOT_ID),
                                                "phone": getattr(self.identity, "id", ""), "writable": writable}))
        self.state = WAITING
        return
    self._open_shell()

  def poll(self):
    self.last_poll = time.monotonic()
    if not self.authorized():
      self.close()
      return b""
    if self.state == WAITING:
      with pairing.pairing_lock():
        token, _, decision = setup.read(_path("answer")).partition(":")
        accepted = self.authorized() and token == self.token and time.monotonic() < self.until
        writable = self.request_writes
        if accepted and not writable and decision == "always":
          setup.put(bond.terminal_approval_path(self.identity), str(bond.generation(self.identity, initialize=True)))
      if accepted:
        self.close(DENIED)
        if writable and decision == "write_once":
          self._open_shell(writable=True)
        elif not writable and decision in ("once", "always"):
          self._open_shell()
      elif time.monotonic() >= self.until:
        self.close(DENIED)
    if self.shell is None:
      return b""
    output = self.shell.read()
    if output is None:
      self.close()
    return output or b""

  def command(self, operation, argument, fragment):
    if not self.authorized():
      self.close()
      raise PermissionError("Terminal session unavailable")
    output = b""
    pty_session = self.size is not None
    if operation == OPEN_WRITABLE and not fragment and PTY_MODE <= argument < PTY_MODE << 1:
      self.begin(window_size(argument), writable=True)
    elif operation == 68 and (argument == 0 or PTY_MODE <= argument < PTY_MODE << 1):
      self.begin(window_size(argument) if argument & PTY_MODE else None)
    elif operation == 69 and argument == 0:
      output = self.poll()
    elif operation == 70 and self.shell is not None:
      limit = PTY_INPUT_LIMIT if pty_session else INPUT_LIMIT
      if not ((argument == 0 and 0 < len(fragment) <= limit) or (not fragment and 1 <= argument <= 256)):
        raise ValueError("Invalid terminal input")
      self.shell.write(fragment or bytes([argument - 1]))
      if pty_session:
        # Echo usually arrives with the keystroke's own reply, which saves a poll round trip.
        output = self.poll()
    elif operation == RESIZE and pty_session and self.state == RUNNING and self.shell is not None:
      self.size = window_size(argument)
      self.shell.resize(*self.size)
    elif operation == 71 and argument == 0:
      self.close()
    else:
      raise ValueError("Invalid terminal command")
    return bytes([self.state]) + output
