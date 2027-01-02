"""The two ways a button press reaches the truck: a USB CAN adapter on the steering-column bus, or the panda through card.py."""
from __future__ import annotations

import errno
import fcntl
import glob
import os
import select
import subprocess
import termios
import time
from collections.abc import Callable

from bluepilot.aicbm.buttons import ADDR_083, BUTTON_BITS, BUTTON_MASKS
from bluepilot.aicbm.panda_bridge import PANDA_TX_PATH, clear_panda_tx_request, write_panda_tx_request

SLCAN_MAX_BUF_BYTES = 16384
SLCAN_MAX_POLL_BYTES = 65536

# Asked right before every frame goes out: None to send, or why not
PreSendCheck = Callable[[], "str | None"]


class SlcanDisconnectedError(OSError):
    """Raised when the slcan serial link hits EOF or an unrecoverable I/O error."""


class AdapterUnavailableError(SlcanDisconnectedError):
    """No USB CAN adapter to open: not plugged in, in use, or no access to it."""


def detect_physical_buttons(data: bytes) -> list[str]:
    """Return active physical cruise/gap/lane button names in an 8-byte SCCM 0x083 frame."""
    if len(data) != 8:
        return []
    hits: list[str] = []
    for name, (bi, mask) in BUTTON_BITS.items():
        if data[bi] & mask:
            hits.append(name)
    if not hits:
        for bi, mask in BUTTON_MASKS.items():
            if data[bi] & mask:
                hits.append(f"raw_b{bi}_0x{data[bi] & mask:02x}")
    return hits


def build_083_tx_payload(base_data: bytes, button: str) -> bytes:
    """Mirror live 8-byte SCCM 0x083 frame and set exactly one requested button bit."""
    if len(base_data) != 8:
        raise ValueError(f"Expected 8-byte 0x083 base frame, got {len(base_data)}")
    if button not in BUTTON_BITS:
        raise ValueError(f"Unknown button {button!r}")
    bi, mask = BUTTON_BITS[button]
    out = bytearray(base_data)
    out[bi] |= mask
    return bytes(out)


def format_slcan_tx(arb_id: int, payload: bytes) -> bytes:
    return f"t{arb_id:03X}{len(payload)}{payload.hex().upper()}\r".encode("ascii")


def parse_slcan_line(line: bytes) -> tuple[int, bytes] | None:
    if not line or line[0:1] != b"t" or len(line) < 5:
        return None
    try:
        arb_id = int(line[1:4], 16)
        dlc = int(line[4:5], 16)
        if dlc > 8 or len(line) < 5 + 2 * dlc:
            return None
        return arb_id, bytes.fromhex(line[5:5 + 2 * dlc].decode("ascii"))
    except ValueError:
        return None


class SlcanHs2Link:
    """Non-blocking CANable 2.0 (canable2-fw) 500 kbps slcan link on /dev/ttyACM0.

    Uses M1+O (silent/listen-only) in dry_run mode and M0+O (normal) in live mode.
    """

    def __init__(self, port: str, dry_run: bool = True, delay_ms: float = 12.0):
        self.port = port
        self.dry_run = dry_run
        self.delay_ms = delay_ms
        self.fd: int | None = None
        self._buf = bytearray()
        self.last_083: bytes | None = None
        self.last_083_time: float = 0.0
        self.last_wiper_stat: int = 0
        self.rx_083_count: int = 0
        self.tx_count: int = 0

    def open(self) -> None:
        try:
            self._open()
        except (OSError, termios.error) as exc:  # termios.error is no OSError
            raise AdapterUnavailableError(f"{self.port}: {exc}") from exc

    def _open(self) -> None:
        fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            self._claim_port(fd)
        except OSError:
            os.close(fd)  # not ours: close without writing to it, the daemon that has it is still using it
            raise
        self.fd = fd
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        attrs[4] = termios.B115200
        attrs[5] = termios.B115200
        attrs[6][termios.VMIN] = 1
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

        # CANable 2.0 (normaldotcom/canable2-fw): M1=silent, M0=normal, then O=open
        for cmd in (b"C\r", b"S6\r", b"M1\r" if self.dry_run else b"M0\r", b"O\r"):
            os.write(self.fd, cmd)
            time.sleep(0.05)
        termios.tcflush(self.fd, termios.TCIFLUSH)

    def _claim_port(self, fd: int) -> None:
        """One daemon per adapter: two would press on top of each other. Released when the port closes."""
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise SlcanDisconnectedError("in use by another process") from exc
        fcntl.ioctl(fd, termios.TIOCEXCL)

    def close(self) -> None:
        if self.fd is not None:
            try:
                os.write(self.fd, b"C\r")
                time.sleep(0.02)
                fcntl.ioctl(self.fd, termios.TIOCNXCL)
            except OSError:
                pass
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None

    def poll(self, timeout_s: float = 0.01) -> list[str]:
        """Drain incoming slcan frames; return any physical cruise/gap buttons seen on 0x083.

        Raises SlcanDisconnectedError on serial hangup/EOF (USB unplug/reset) or non-EAGAIN read
        error so the daemon exits cleanly and lets the supervisor wait for the port to re-enumerate.
        """
        if self.fd is None:
            return []
        poller = select.poll()
        poller.register(self.fd, select.POLLIN | select.POLLERR | select.POLLHUP | select.POLLNVAL)
        events = poller.poll(max(0, int(timeout_s * 1000)))
        if events:
            _, ev_mask = events[0]
            if ev_mask & (select.POLLERR | select.POLLNVAL):
                raise SlcanDisconnectedError(f"serial poll error mask=0x{ev_mask:x}")
            read_total = 0
            while read_total < SLCAN_MAX_POLL_BYTES:
                try:
                    chunk = os.read(self.fd, min(8192, SLCAN_MAX_POLL_BYTES - read_total))
                except BlockingIOError:
                    break
                except OSError as exc:
                    if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                        break
                    raise SlcanDisconnectedError(f"serial read error: {exc}") from exc
                if not chunk:
                    if read_total == 0:
                        raise SlcanDisconnectedError("EOF on serial port")
                    # On Linux TTYs with VMIN=0, a subsequent read on an empty buffer returns b""
                    # rather than EAGAIN; only treat 0 bytes on the first read (or POLLHUP) as EOF.
                    break
                self._buf.extend(chunk)
                read_total += len(chunk)
                # Only loop for another read if more bytes are immediately ready.
                more = poller.poll(0)
                if not more or not (more[0][1] & select.POLLIN):
                    break
            if (ev_mask & select.POLLHUP) and read_total == 0:
                raise SlcanDisconnectedError("HUP on serial port")

        physical_hits: list[str] = []
        now = time.monotonic()
        while True:
            idx_r = self._buf.find(b"\r")
            idx_n = self._buf.find(b"\n")
            idxs = [i for i in (idx_r, idx_n) if i != -1]
            if not idxs:
                break
            cut = min(idxs)
            line = bytes(self._buf[:cut])
            del self._buf[:cut + 1]
            parsed = parse_slcan_line(line)
            if parsed and parsed[0] == ADDR_083 and len(parsed[1]) == 8:
                data = parsed[1]
                self.rx_083_count += 1
                self.last_083_time = now
                self.last_wiper_stat = data[0] & 0x0F
                hits = detect_physical_buttons(data)
                if hits:
                    physical_hits.extend(hits)
                else:
                    self.last_083 = data
        if len(self._buf) > SLCAN_MAX_BUF_BYTES:
            del self._buf[:-SLCAN_MAX_BUF_BYTES]
        return physical_hits

    def send_button(
        self,
        button: str,
        now: float,
        dual_hold: bool = False,
        max_since_rx_ms: float = 35.0,
        pre_send: PreSendCheck | None = None,
    ) -> tuple[bool, str, list[str]]:
        """Transmit one phase-locked post-RX 0x083 pulse (or log-only if dry_run).

        Measured on 2025 Maverick (route 00000056 [V]): 36/36 pulses with >=39 ms
        before the next 100 ms SCCM idle frame ACKed cleanly, while 9/9 dropped
        pulses landed <=32 ms before SCCM idle. Waiting for a fresh SCCM RX when
        since_rx_ms > max_since_rx_ms guarantees >=65 ms clean pulse width.

        That wait can take 130 ms, so `pre_send` looks at the car again right before each frame.
        """
        if self.last_083 is None or (now - self.last_083_time) > 0.25:
            return False, "stale_or_missing_083", []
        if self.dry_run:
            tx_payload = build_083_tx_payload(self.last_083, button)
            self.tx_count += 1
            return True, f"dry_run:{tx_payload.hex()}", []
        if self.fd is None:
            return False, "port_closed", []

        # Phase-lock to [delay_ms, max_since_rx_ms] after a fresh SCCM 0x083 RX
        cur = time.monotonic()
        since_rx_ms = (cur - self.last_083_time) * 1000.0
        if since_rx_ms > max_since_rx_ms:
            prev_rx_count = self.rx_083_count
            deadline = cur + 0.13
            while time.monotonic() < deadline:
                hits = self.poll(timeout_s=0.005)
                if hits:
                    return False, f"aborted_physical_rx:{','.join(hits)}", hits
                if self.rx_083_count != prev_rx_count:
                    break
            cur = time.monotonic()
            since_rx_ms = (cur - self.last_083_time) * 1000.0
            if since_rx_ms > max_since_rx_ms:
                return False, "missed_sccm_rx_window", []

        if since_rx_ms < self.delay_ms:
            time.sleep((self.delay_ms - since_rx_ms) / 1000.0)
            # Re-check RX right before firing so we never collide with a physical press
            hits = self.poll(timeout_s=0.0)
            if hits:
                return False, f"aborted_physical_rx:{','.join(hits)}", hits

        blocked = pre_send() if pre_send is not None else None
        if blocked is not None:
            return False, f"aborted_car_state:{blocked}", []

        tx_offset_ms = (time.monotonic() - self.last_083_time) * 1000.0
        tx_payload = build_083_tx_payload(self.last_083, button)
        wire = format_slcan_tx(ADDR_083, tx_payload)
        try:
            os.write(self.fd, wire)
        except OSError as exc:
            raise SlcanDisconnectedError(f"serial write error: {exc}") from exc
        dual_abort_hits: list[str] = []
        dual_blocked: str | None = None
        if dual_hold:
            # Second frame at +38 ms stays well inside the same 100 ms SCCM slot (~50 ms margin).
            # Re-poll RX before firing the second frame so a physical press wins immediately.
            time.sleep(0.038)
            dual_abort_hits = self.poll(timeout_s=0.0)
            dual_blocked = pre_send() if pre_send is not None else None
            if not dual_abort_hits and dual_blocked is None:
                try:
                    os.write(self.fd, wire)
                except OSError as exc:
                    raise SlcanDisconnectedError(f"serial write error: {exc}") from exc
        self.tx_count += 1
        suffix = f":dual_aborted_rx:{','.join(dual_abort_hits)}" if dual_abort_hits else ""
        if dual_blocked is not None:
            suffix += f":dual_aborted_car_state:{dual_blocked}"
        return True, f"tx:{tx_payload.hex()}@{tx_offset_ms:.1f}ms{suffix}", dual_abort_hits


class PandaFordLink:
    """Zero-hardware-mod Ford panda button transport via openpilot `can` RX + `card.py` TX bridge.

    Reads live main-bus `0x083` (`Steering_Data_FD1`) frames from a non-conflated openpilot `can`
    socket (strictly `src == 0` on the internal panda, never TX echo `>= 128`) for
    idle-frame mirroring, wiper status, and instant physical-button abort detection. Sends button
    pulses as short-TTL atomic requests consumed by `AicbmPandaBridge` inside `openpilot/selfdrive/car/card.py`.
    """

    def __init__(self, tx_path: str = PANDA_TX_PATH, dry_run: bool = True):
        self.tx_path = tx_path
        self.dry_run = dry_run
        self.last_083: bytes | None = None
        self.last_083_time: float = 0.0
        self.rx_083_count: int = 0
        self.tx_count: int = 0
        self.last_wiper_stat: int = 0
        self._session: int = max(1, time.monotonic_ns())
        self._seq: int = 0

    def open(self) -> None:
        clear_panda_tx_request(self.tx_path)

    def close(self) -> None:
        clear_panda_tx_request(self.tx_path)

    def poll(self, timeout_s: float = 0.02) -> list[str]:
        if timeout_s > 0:
            time.sleep(timeout_s)
        return []

    def ingest_083_frame(self, dat: bytes, now: float) -> list[str]:
        """Ingest a bus-0 RX 0x083 frame; return any physical driver buttons detected."""
        if len(dat) != 8:
            return []
        self.rx_083_count += 1
        self.last_wiper_stat = dat[0] & 0x0F
        hits = detect_physical_buttons(dat)
        if hits:
            clear_panda_tx_request(self.tx_path)  # card yields to the driver on its own; don't leave it a press either
            return hits
        self.last_083 = dat
        self.last_083_time = now
        return []

    def send_button(
        self, button: str, now: float, dual_hold: bool = False, pre_send: PreSendCheck | None = None,
    ) -> tuple[bool, str, list[str]]:
        if self.last_083 is None or (now - self.last_083_time) > 0.5:
            return False, "no_recent_083_rx", []
        tx_payload = build_083_tx_payload(self.last_083, button)
        if self.dry_run:
            self.tx_count += 1
            return True, f"dry_run_panda:{tx_payload.hex()}", []
        blocked = pre_send() if pre_send is not None else None
        if blocked is not None:
            return False, f"aborted_car_state:{blocked}", []
        self._seq += 1
        ok = write_panda_tx_request(
            self.tx_path,
            seq=self._seq,
            button=button,
            payload=tx_payload,
            now_mono=time.monotonic(),
            dual_hold=dual_hold,
            session=self._session,
        )
        if not ok:
            return False, "panda_tx_write_failed", []
        self.tx_count += 1
        return True, f"panda_tx:{tx_payload.hex()}:seq={self._seq}", []


def find_acm_ports() -> list[str]:
    return sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/cu.usbmodem*"))


def ensure_port_access(port: str) -> None:
    """AGNOS 20 has no udev: an adapter shows up as root's, 0600. Give it the access AGNOS 19 did (root:dialout 0660)."""
    if os.access(port, os.R_OK | os.W_OK):
        return
    for cmd in (["chown", "root:dialout", port], ["chmod", "660", port]):
        subprocess.run(["sudo", "-n", *cmd], check=False, timeout=5, capture_output=True)
