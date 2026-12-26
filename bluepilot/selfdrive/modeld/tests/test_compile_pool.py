"""Tests for releasing tinygrad's compile pool and startup garbage before realtime."""
import unittest
from unittest import mock

import tinygrad.engine.worker as worker
from tinygrad.helpers import PARALLEL

from openpilot.bluepilot.selfdrive.modeld import compile_pool


class TestReleaseCompilePool(unittest.TestCase):
  def setUp(self):
    self.parallel = PARALLEL.value
    worker.terminate_worker_pool()
    PARALLEL.value = 2
    self.pool = worker.get_worker_pool()
    self.workers = list(self.pool._pool)

  def tearDown(self):
    worker.terminate_worker_pool()
    PARALLEL.value = self.parallel

  def test_stops_workers_and_keeps_pool_off(self):
    self.assertEqual(len(self.workers), 2)
    self.assertTrue(compile_pool.release_compile_pool(loader_running=False))
    self.assertFalse(any(p.is_alive() for p in self.workers))
    self.assertIsNone(worker.get_worker_pool())

  def test_running_loader_keeps_pool(self):
    with mock.patch.object(compile_pool, "cloudlog") as log:
      self.assertFalse(compile_pool.release_compile_pool(loader_running=True))
    log.warning.assert_called_once()
    self.assertIs(worker.get_worker_pool(), self.pool)
    self.assertTrue(all(p.is_alive() for p in self.workers))

  def test_release_startup_resources_releases_pool_then_collects_gc(self):
    order: list[str] = []
    with mock.patch.object(compile_pool, "release_compile_pool", side_effect=lambda **_kw: order.append("pool") or True), \
         mock.patch.object(compile_pool.gc, "collect", side_effect=lambda: order.append("gc")):
      self.assertTrue(compile_pool.release_startup_resources(loader_running=False))
    self.assertEqual(order, ["pool", "gc"])


if __name__ == "__main__":
  unittest.main()
