import unittest
from unittest.mock import Mock, patch

from bluepilot.system.bluetooth import heap


class TestHeap(unittest.TestCase):
  def setUp(self):
    self.trim = Mock()
    self.enterContext(patch.object(heap, "_trim_function", return_value=self.trim))
    self.enterContext(patch.object(heap, "_last", 0.))

  def test_release_returns_every_arenas_free_pages(self):
    self.assertTrue(heap.release())
    self.trim.assert_called_once_with(0)

  def test_a_loop_releases_at_most_once_a_minute(self):
    with patch.object(heap.time, "monotonic", return_value=1000.):
      self.assertTrue(heap.release_now_and_then())
    self.assertFalse(heap.release_now_and_then(1000. + heap.TRIM_SECONDS - 1))
    self.assertTrue(heap.release_now_and_then(1000. + heap.TRIM_SECONDS))
    self.assertEqual(self.trim.call_count, 2)

  def test_without_malloc_trim_nothing_is_called(self):
    with patch.object(heap, "_trim_function", return_value=None):
      self.assertFalse(heap.release())
      self.assertFalse(heap.release_now_and_then(10 ** 6))


if __name__ == "__main__":
  unittest.main()
