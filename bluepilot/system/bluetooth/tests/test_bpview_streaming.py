import os
import tempfile
import unittest

from bluepilot.system.bluetooth.bpview_streaming import BEAT_SECONDS, FRESH_SECONDS, MARKER, PRESENTING, StreamingBeat, bp_view_presenting, bp_view_streaming


class TestBpViewStreaming(unittest.TestCase):
  def setUp(self):
    self.folder = tempfile.TemporaryDirectory()
    self.path = os.path.join(self.folder.name, "bp_view_streaming")
    self.beat = StreamingBeat(self.path)

  def tearDown(self):
    self.folder.cleanup()

  def refreshed(self):
    with open(self.path) as f:
      return float(f.read())

  def test_no_marker_is_no_stream(self):
    self.assertFalse(bp_view_streaming(self.path))

  def test_pip_keeps_the_metered_stream_but_releases_the_screen_even_if_the_sender_dies(self):
    self.assertNotEqual(MARKER, PRESENTING)
    path = os.path.join(self.folder.name, "presenting")
    display = StreamingBeat(path)
    self.beat.beat(now=100.)
    self.assertFalse(bp_view_presenting(path, now=100.))
    display.beat(now=100.)
    self.assertTrue(bp_view_presenting(path, now=101.9))
    self.assertFalse(bp_view_presenting(path, now=102.))
    self.assertTrue(bp_view_streaming(self.path, now=102.))
    display.beat(now=102.)
    display.end()
    self.assertFalse(bp_view_presenting(path, now=102.1))
    self.assertTrue(bp_view_streaming(self.path, now=102.1))

  def test_a_frame_sent_marks_the_stream_until_it_ends(self):
    self.beat.beat()
    self.assertTrue(bp_view_streaming(self.path))
    self.beat.end()
    self.assertFalse(bp_view_streaming(self.path))
    self.assertEqual(os.listdir(self.folder.name), [])

  def test_a_stream_that_never_marked_leaves_the_marker_alone(self):
    # a live camera stream without BP view ends while BP view's stream runs
    self.beat.beat()
    StreamingBeat(self.path).end()
    self.assertTrue(bp_view_streaming(self.path))

  def test_a_stale_marker_is_no_stream(self):
    # a worker that died mid-stream leaves its marker behind
    self.beat.beat(now=100.)
    self.assertTrue(bp_view_streaming(self.path, now=100. + FRESH_SECONDS - .1))
    self.assertFalse(bp_view_streaming(self.path, now=100. + FRESH_SECONDS))
    self.assertFalse(bp_view_streaming(self.path, now=99.))  # from before this boot's clock reached it

  def test_the_marker_is_refreshed_once_a_beat_not_every_frame(self):
    self.beat.beat(now=100.)
    self.beat.beat(now=100. + BEAT_SECONDS / 2)
    self.assertEqual(self.refreshed(), 100.)
    self.beat.beat(now=100. + BEAT_SECONDS)
    self.assertEqual(self.refreshed(), 100. + BEAT_SECONDS)

  def test_what_is_not_the_streams_file_is_no_stream(self):
    with open(self.path, "w") as f:
      f.write("not a time")
    self.assertFalse(bp_view_streaming(self.path))
    os.unlink(self.path)
    os.mkdir(self.path)
    self.assertFalse(bp_view_streaming(self.path))

  def test_a_link_in_the_markers_place_is_never_written_through(self):
    target = os.path.join(self.folder.name, "target")
    with open(target, "w") as f:
      f.write("keep")
    os.symlink(target, self.path)
    self.assertFalse(bp_view_streaming(self.path))
    self.beat.beat(now=100.)
    with open(target) as f:
      self.assertEqual(f.read(), "keep")
    self.assertFalse(os.path.islink(self.path))
    self.assertTrue(bp_view_streaming(self.path, now=100.5))


if __name__ == "__main__":
  unittest.main()
