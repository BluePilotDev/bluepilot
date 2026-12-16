import json
import os
import tempfile
import unittest
from types import SimpleNamespace

from bluepilot.system.bluetooth import egpu_share, phone_bookmark, shm_note


class TestShmNote(unittest.TestCase):
  def test_written_whole_and_read_only_from_a_regular_file(self):
    with tempfile.TemporaryDirectory() as directory:
      path = os.path.join(directory, "note")
      self.assertIsNone(shm_note.read(path))
      self.assertTrue(shm_note.write(path, "hello\n"))
      self.assertEqual(shm_note.read(path), "hello\n")
      self.assertEqual(os.listdir(directory), ["note"])  # no temporary file left behind
      os.unlink(path)
      os.symlink(os.path.join(directory, "elsewhere"), path)
      self.assertIsNone(shm_note.read(path))  # a link is not followed
      self.assertTrue(shm_note.write(path, "replaced"))
      self.assertFalse(os.path.islink(path))  # the rename replaces the link, not what it points to
      self.assertFalse(os.path.exists(os.path.join(directory, "elsewhere")))
      shm_note.remove(path)
      shm_note.remove(path)  # already gone
      self.assertIsNone(shm_note.read(path))


class TestPhoneBookmark(unittest.TestCase):
  def test_each_fresh_request_bookmarks_once(self):
    with tempfile.TemporaryDirectory() as directory:
      path = os.path.join(directory, "bookmark")
      phone_bookmark.request(path, now=5.)
      watch = phone_bookmark.Watch(path)
      self.assertFalse(watch.poll(now=6.))  # left from before the UI started
      self.assertTrue(phone_bookmark.request(path, now=10.))
      self.assertFalse(watch.poll(now=6.05))  # polled at most every POLL_SECONDS
      self.assertTrue(watch.poll(now=10.5))
      self.assertFalse(watch.poll(now=11.))  # taken once
      phone_bookmark.request(path, now=20.)
      self.assertFalse(watch.poll(now=20. + phone_bookmark.FRESH_SECONDS))  # too old by the time it was read
      phone_bookmark.request(path, now=30.)
      self.assertFalse(watch.poll(now=29.))  # from the future: not this clock's
      with open(path, "w") as f:
        f.write("not a time")
      self.assertFalse(watch.poll(now=40.))


class TestEgpuShare(unittest.TestCase):
  def badge(self, level=2, text="61W", label="72°", fill=None, outline=False):
    return SimpleNamespace(level=level, text=text, label=label, fill=fill, outline=outline)

  def test_the_ui_shares_its_badge_once_a_second_while_bp_view_streams(self):
    with tempfile.TemporaryDirectory() as directory:
      path = os.path.join(directory, "badge")
      streaming = [False]
      share = egpu_share.Share(path, streaming=lambda: streaming[0])
      share.update(self.badge(), now=1.)
      self.assertIsNone(shm_note.read(path))  # nobody watching
      streaming[0] = True
      share.update(self.badge(), now=1.5)
      self.assertIsNone(shm_note.read(path))  # once a second
      share.update(self.badge(fill=1.7), now=2.)
      self.assertEqual(egpu_share.read(path, now=2.5),
                       {"level": "good", "text": "61W", "label": "72°", "fill": 1., "outline": False})
      self.assertIsNone(egpu_share.read(path, now=2. + egpu_share.FRESH_SECONDS))
      share.update(None, now=3.)
      self.assertIsNone(egpu_share.read(path, now=3.))  # no badge: the setting is off, or nothing to show

  def test_reading_a_bad_note_gives_no_badge(self):
    with tempfile.TemporaryDirectory() as directory:
      path = os.path.join(directory, "badge")
      for note in ("{", json.dumps({"at": 1.}), json.dumps({"at": 1., "badge": {"level": "purple"}}), json.dumps([1])):
        shm_note.write(path, note)
        self.assertIsNone(egpu_share.read(path, now=1.))
      shm_note.write(path, json.dumps({"at": 1., "badge": {"level": "fault", "text": "GPU", "label": "NO USB", "fill": "x"}}))
      self.assertEqual(egpu_share.read(path, now=1.), {"level": "fault", "text": "GPU", "label": "NO USB", "fill": None, "outline": False})

  def test_the_badge_goes_with_the_style_the_comma_draws(self):
    with tempfile.TemporaryDirectory() as directory:
      path = os.path.join(directory, "badge")
      self.assertEqual(egpu_share.read_style(path, now=1.), "badge")  # nothing shared, or an older UI
      share = egpu_share.Share(path, streaming=lambda: True)
      share.update(self.badge(), now=1., style="icon")
      self.assertEqual(egpu_share.read_style(path, now=1.5), "icon")
      self.assertEqual((egpu_share.read(path, now=1.5) or {}).get("text"), "61W")  # the badge too, in either style
      self.assertEqual(egpu_share.read_style(path, now=1. + egpu_share.FRESH_SECONDS), "badge")
      share.update(None, now=2., style="purple")
      self.assertEqual(egpu_share.read_style(path, now=2.), "badge")

  def test_the_icon_is_shared_as_the_ui_draws_it(self):
    with tempfile.TemporaryDirectory() as directory:
      path = os.path.join(directory, "icon")
      streaming = [False]
      share = egpu_share.IconShare(path, streaming=lambda: streaming[0])
      view = {"mode": "running", "link": False, "text": "142W", "temp": "71°", "tempColor": "#ffd200", "usage": .55, "caption": ""}
      share.update(view, now=1.)
      self.assertIsNone(egpu_share.read_icon(path, now=1.))  # nobody watching
      streaming[0] = True
      share.update(view, now=2.)
      self.assertEqual(egpu_share.read_icon(path, now=2.5), view)
      self.assertIsNone(egpu_share.read_icon(path, now=2. + egpu_share.FRESH_SECONDS))
      share.update(None, now=3.)
      self.assertIsNone(egpu_share.read_icon(path, now=3.))  # the badge style, or nothing to show

  def test_reading_a_bad_icon_note(self):
    with tempfile.TemporaryDirectory() as directory:
      path = os.path.join(directory, "icon")
      for note in ("{", json.dumps({"at": 1.}), json.dumps({"at": 1., "icon": {"mode": "spinning"}}), json.dumps([1])):
        shm_note.write(path, note)
        self.assertIsNone(egpu_share.read_icon(path, now=1.))
      shm_note.write(path, json.dumps({"at": 1., "icon": {"mode": "running", "text": "142W", "tempColor": "red", "usage": 3}}))
      self.assertEqual(egpu_share.read_icon(path, now=1.), {"mode": "running", "link": False, "text": "142W", "temp": "",
                                                            "tempColor": "#ffffff", "usage": 1., "caption": ""})


if __name__ == "__main__":
  unittest.main()
