import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from bluepilot.system.bluetooth import log_sources

LIST_UNITS = log_sources._units


def swag(daemon, message, level="INFO", created=1_765_000_000.5):
  return json.dumps({"msg": message, "ctx": {"daemon": daemon, "dongle_id": "0123456789abcdef"}, "level": level,
                     "created": created})


class TestLogDiscovery(unittest.TestCase):
  def setUp(self):
    self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.swaglog = self.root / "log"
    self.crashes = self.root / "crashes"
    self.enterContext(patch.object(log_sources, "_swaglog_root", return_value=self.swaglog))
    self.enterContext(patch.object(log_sources, "_crash_root", return_value=self.crashes))
    self.enterContext(patch.object(log_sources, "LOG_FILE_PATTERNS", (str(self.root / "bp_*.log"),)))
    self.pane = self.enterContext(patch.object(log_sources, "manager_pane", return_value=None))
    self.which = self.enterContext(patch.object(log_sources.shutil, "which", return_value=None))
    self.units = self.enterContext(patch.object(log_sources, "_units", return_value=[]))

  def ids(self):
    return [source["id"] for source in log_sources.discover()]

  def test_missing_sources_are_left_out(self):
    self.assertEqual(self.ids(), [])
    self.swaglog.mkdir()
    (self.swaglog / "swaglog.0000000001").write_text("")
    self.crashes.mkdir()
    self.assertEqual(self.ids(), [], "empty files and folders are not sources")

  def test_discovers_each_kind_present_on_the_device(self):
    self.swaglog.mkdir()
    (self.swaglog / "swaglog.0000000001").write_text("\n".join([swag("manager", "start"), swag("athenad", "ping"),
                                                                swag("mystery_d", "hello")]) + "\n")
    self.crashes.mkdir()
    (self.crashes / "error.log").write_text("Traceback\n")
    (self.crashes / "linked.log").symlink_to(self.crashes / "error.log")
    (self.root / "bp_example.log").write_text("ready\n")
    self.pane.return_value = ("/tmp/tmux-1000/default", "%0")
    self.which.side_effect = lambda name: f"/usr/bin/{name}"
    self.units.return_value = ["comma.service"]
    ids = self.ids()
    self.assertEqual(ids[0], "manager")
    for expected in ("swaglog", "swaglog:manager", "swaglog:athenad", "swaglog:mystery_d", "kernel", "journal",
                     "unit:comma.service", "crash:error.log", f"file:{self.root / 'bp_example.log'}"):
      self.assertIn(expected, ids)
    self.assertNotIn("crash:linked.log", ids, "a symbolic link is not followed")

  def test_dmesg_stands_in_for_the_kernel_journal(self):
    self.which.side_effect = lambda name: "/bin/dmesg" if name == "dmesg" else None
    sources = log_sources.discover()
    self.assertEqual([source["id"] for source in sources], ["kernel"])
    self.assertIsInstance(sources[0]["open"](), log_sources.SnapshotReader)

  def test_panda_log_source_can_open_startup_lines_from_a_rotated_file(self):
    self.swaglog.mkdir()
    (self.swaglog / "swaglog.0000000001").write_text(swag("pandad", "connected") + "\n")
    (self.swaglog / "swaglog.0000000002").write_text(swag("ui", "ready") + "\n")
    panda_logs = [source for source in log_sources.discover() if source["id"] == "swaglog:pandad"]
    self.assertEqual(len(panda_logs), 1)
    self.assertEqual(panda_logs[0]["open"]().tail(150, 12_000), [[1765000000.5, "I", "connected"]])

  def test_unit_listing_keeps_relevant_services_and_skips_terminals(self):
    listing = "".join(f"{unit} loaded active running description\n" for unit in (
      "comma.service", "bluepilot-terminal-abc.service", "bluepilot-bluetooth.service", "cron.service", "NetworkManager.service"))
    with patch.object(log_sources.subprocess, "run", return_value=subprocess.CompletedProcess([], 0, listing)):
      self.assertEqual(LIST_UNITS(), ["NetworkManager.service", "bluepilot-bluetooth.service", "comma.service"])


class TestFileReaders(unittest.TestCase):
  def setUp(self):
    self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.path = self.root / "app.log"

  def test_tail_follow_older_and_rotation(self):
    self.path.write_text("".join(f"line {number}\n" for number in range(100)))
    reader = log_sources.FileReader(self.path)
    self.assertEqual([line[2] for line in reader.tail(5, 4096)], [f"line {number}" for number in range(95, 100)])
    with open(self.path, "a") as file:
      file.write("line 100\nline 1")
    lines, more, skipped = reader.follow(50, 4096)
    self.assertEqual(([line[2] for line in lines], more, skipped), (["line 100"], False, 0), "a growing line waits")
    with open(self.path, "a") as file:
      file.write("01\n")
    self.assertEqual([line[2] for line in reader.follow(50, 4096)[0]], ["line 101"])
    older, remaining = reader.older(3, 4096)
    self.assertEqual(([line[2] for line in older], remaining), (["line 92", "line 93", "line 94"], True))
    self.path.unlink()
    self.path.write_text("fresh\n")
    self.assertEqual([line[2] for line in reader.follow(50, 4096)[0]], ["fresh"], "a rotated file is read from its start")

  def test_follow_pages_and_skips_a_backlog(self):
    self.path.write_text("start\n")
    reader = log_sources.FileReader(self.path)
    reader.tail(10, 100)
    with open(self.path, "a") as file:
      file.write("".join(f"entry {number:05}\n" for number in range(20)))
    lines, more, skipped = reader.follow(5, 4096)
    self.assertEqual((len(lines), more, skipped), (5, True, 0))
    self.assertEqual(lines[0][2], "entry 00000")
    with open(self.path, "a") as file:
      file.write("".join(f"entry {number:05}\n" for number in range(20, 2000)))
    lines, more, skipped = reader.follow(50, 100)
    self.assertGreater(skipped, 0)
    self.assertTrue(lines and lines[-1][2].startswith("entry "))

  def test_levels_are_guessed_for_plain_text(self):
    self.path.write_text("ERROR: broke\nWARNING: odd\nfine\n")
    self.assertEqual([line[1] for line in log_sources.FileReader(self.path).tail(10, 4096)], ["E", "W", None])

  def test_swaglog_lines_and_daemon_filter_span_rotated_files(self):
    (self.root / "swaglog.0000000001").write_text("\n".join(swag("athenad", f"old {n}") for n in range(3)) + "\n")
    (self.root / "swaglog.0000000002").write_text(swag("manager", "boot") + "\n" + swag("athenad", "new", "WARNING") + "\n")
    everything = log_sources.SwaglogReader(self.root)
    lines = everything.tail(10, 4096)
    self.assertEqual(lines[-1], [1_765_000_000.5, "W", "athenad: new"])
    self.assertNotIn("0123456789abcdef", json.dumps(lines), "context fields such as the dongle ID are not shown")
    athena = log_sources.SwaglogReader(self.root, "athenad")
    self.assertEqual([line[2] for line in athena.tail(10, 4096)], ["old 0", "old 1", "old 2", "new"])
    (self.root / "swaglog.0000000003").write_text(swag("athenad", "rotated") + "\n")
    texts = []
    for _ in range(3):
      lines, _, _ = athena.follow(10, 4096)
      texts += [line[2] for line in lines]
    self.assertEqual(texts, ["rotated"])

  def test_swaglog_record_with_exception(self):
    record = json.dumps({"msg": "crash", "ctx": {"daemon": "ui"}, "level": "ERROR", "created": 1.0, "exc_info": "Traceback\n  boom\n"})
    self.assertEqual(log_sources.swaglog_line(record), [1.0, "E", "ui: crash\nTraceback\n  boom"])
    self.assertEqual(log_sources.swaglog_line("not json"), [None, None, "not json"])
    self.assertIsNone(log_sources.swaglog_line("not json", "ui"))


class TestManagerTmux(unittest.TestCase):
  def test_only_read_commands_reach_tmux(self):
    calls = []

    def run(command, **kwargs):
      calls.append(command)
      if "list-panes" in command:
        return subprocess.CompletedProcess(command, 0, "1 0 %4\n0 1 %2\n0 0 %1\n")
      return subprocess.CompletedProcess(command, 0, "boot\nmanager started\n\n\n")

    with (patch.object(log_sources.glob, "glob", return_value=["/tmp/tmux-1000/default"]),
          patch.object(log_sources.os, "stat", return_value=os.stat_result((0o140600, *[0] * 9))),
          patch.object(log_sources.shutil, "which", return_value="/usr/bin/tmux"),
          patch.object(log_sources.subprocess, "run", side_effect=run)):
      socket, pane = log_sources.manager_pane()
      self.assertEqual((socket, pane), ("/tmp/tmux-1000/default", "%1"))
      reader = log_sources.SnapshotReader(log_sources.tmux_fetcher(socket, pane))
      self.assertEqual([line[2] for line in reader.tail(10, 4096)], ["boot", "manager started"])
    self.assertTrue(calls)
    for command in calls:
      self.assertEqual(command[:3], ["tmux", "-S", "/tmp/tmux-1000/default"])
      self.assertIn(command[3], log_sources.TMUX_COMMANDS)
      self.assertNotIn("send-keys", command)
    with self.assertRaises(PermissionError):
      log_sources._tmux("/tmp/tmux-1000/default", "send-keys", "-t", "comma", "C-c")

  def test_capture_follow_reports_only_new_lines(self):
    captures = [["a", "b", "c"], ["a", "b", "c", "d", "e"], ["c", "d", "e"], ["x", "y"]]
    reader = log_sources.SnapshotReader(lambda: captures.pop(0))
    reader.ANCHOR = 2
    self.assertEqual([line[2] for line in reader.tail(10, 4096)], ["a", "b", "c"])
    lines, more, skipped = reader.follow(10, 4096)
    self.assertEqual(([line[2] for line in lines], more, skipped), (["d", "e"], False, 0))
    self.assertIsNotNone(lines[0][0], "followed manager lines are stamped on arrival")
    self.assertEqual(reader.follow(10, 4096)[0], [])
    self.assertEqual([line[2] for line in reader.follow(1, 4096)[0]], ["y"])

  def test_new_lines(self):
    self.assertEqual(log_sources.new_lines([], ["a"]), ["a"])
    self.assertEqual(log_sources.new_lines(["a", "b"], ["a", "b", "a", "b", "c"], 2), ["c"])
    self.assertEqual(log_sources.new_lines(["q"], ["a", "b"], 2), ["a", "b"])


class TestJournal(unittest.TestCase):
  def entry(self, cursor, message, priority=6):
    return json.dumps({"__CURSOR": cursor, "__REALTIME_TIMESTAMP": "1765000000000000", "PRIORITY": str(priority),
                       "SYSLOG_IDENTIFIER": "kernel", "MESSAGE": message})

  def test_cursor_paging(self):
    calls = []

    def run_lines(command, count):
      calls.append(command)
      if any(part.startswith("--after-cursor=") for part in command):
        return [self.entry("c3", "usb attached", 3)]
      if "--reverse" in command:
        return [self.entry("c1", "first"), self.entry("c0", "zero")]
      return [self.entry("c1", "first"), self.entry("c2", [104, 105], 4)]

    reader = log_sources.JournalReader(["-k", "-b"])
    with patch.object(log_sources, "_run_lines", side_effect=run_lines):
      self.assertEqual(reader.tail(2, 4096), [[1_765_000_000.0, "I", "kernel: first"], [1_765_000_000.0, "W", "kernel: hi"]])
      self.assertEqual(reader.follow(10, 4096)[0], [[1_765_000_000.0, "E", "kernel: usb attached"]])
      self.assertEqual(reader.older(5, 4096), ([[1_765_000_000.0, "I", "kernel: zero"]], False))
    self.assertIn("--after-cursor=c2", calls[1])
    self.assertIn("--cursor=c1", calls[2])


if __name__ == "__main__":
  unittest.main()
