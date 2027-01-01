"""
Release tinygrad's compile worker pool and startup garbage once models are loaded.

modeld compiles the driving model and its warp at startup. tinygrad compiles in parallel on a pool of worker
processes (one per CPU core by default) and keeps that pool until the process exits, holding memory for the
whole drive. Stopping the pool and collecting load-time garbage before entering SCHED_FIFO realtime frees that
memory without affecting frame timing.

After release, PARALLEL is 0 so any later compile runs in-process instead of spawning a new pool. If the
chestnut big-model loader thread is still running after BIG_MODEL_TIMEOUT, the pool is left alive so the
loader thread cannot block waiting on a terminated pool.

The pool release originates from StarPilot (release_compile_pool, commit 3a770b3ab, MIT).
"""
import gc

from openpilot.common.swaglog import cloudlog


def release_compile_pool(loader_running: bool) -> bool:
  """Stop tinygrad's compile pool and keep it off for the rest of the process. Returns False when left running."""
  if loader_running:
    cloudlog.warning("modeld: the big model loader is still running, keeping tinygrad's compile pool")
    return False
  try:
    from tinygrad.engine.worker import terminate_worker_pool
    from tinygrad.helpers import PARALLEL
    terminate_worker_pool()
    PARALLEL.value = 0
  except Exception:
    cloudlog.exception("modeld: could not stop tinygrad's compile pool")
    return False
  return True


def release_startup_resources(loader_running: bool) -> bool:
  """Stop tinygrad's compile workers and drop load-time garbage before entering SCHED_FIFO realtime."""
  released = release_compile_pool(loader_running=loader_running)
  gc.collect()
  return released
