"""
The end-of-turn clear in modeld_v2 (sunnypilot #2205): jetlink_adapter.clear_turn_desire() clears the turn history on
the models that have one. JetLink's large model has none, and the joined model forwards the call to whichever drives,
so upstream's call killed modeld at the end of a lane turn with the large model driving (#741).

Runs with jetlink_repo present or absent; the test over JetLink's own JoiningModelState skips without it.
"""
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

from openpilot.common.basedir import BASEDIR

# on a PC nothing links jetlink in (launch_chffrplus.sh does on a comma): the submodule's checkout, when it has one
_JETLINK_REPO = Path(BASEDIR) / 'jetlink_repo'
if (_JETLINK_REPO / 'jetlink' / '__init__.py').is_file() and str(_JETLINK_REPO) not in sys.path:
  sys.path.append(str(_JETLINK_REPO))

from openpilot.bluepilot import jetlink_adapter

try:
  from jetlink.openpilot import joining
except ImportError:
  joining = None


class SmallModel:
  """modeld_v2's ModelState as the clear sees it."""
  chestnut = False

  def __init__(self):
    self.cleared = 0

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    return {'from': 'small'}

  def clear_turn_desire(self):
    self.cleared += 1


class LargeModel:
  """JetLink's JetlinkModelState as the clear sees it: no clear_turn_desire."""
  chestnut = True
  behind = None
  lat_delay = 0.

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    return {'from': 'large'}


@unittest.skipIf(joining is None, "jetlink_repo is not checked out")
class TestJoined(unittest.TestCase):
  """Over JetLink's real JoiningModelState, which forwards an unknown name to the model that drives."""

  def setUp(self):
    assert joining is not None
    tmp = Path(tempfile.mkdtemp())
    for patcher in (mock.patch.object(joining, 'SMALL_WARMUP_FRAMES', 0),
                    mock.patch.object(joining.gadget, 'MODELD', tmp / 'modeld')):
      patcher.start()
      self.addCleanup(patcher.stop)
    self.small, self.large = SmallModel(), LargeModel()
    self.joined = joining.JoiningModelState(self.small, lambda should_stop=None: (mock.MagicMock(), 'spec'),
                                            lambda client, spec: self.large, progress=mock.Mock(), log=mock.Mock())
    self.addCleanup(self.joined.close)

  def _drive(self, want):
    self.joined.in_control = want == 'small'
    for _ in range(500):
      if self.joined.run({}, {}, {}) == {'from': want}:
        return
      time.sleep(0.01)
    self.fail(f"the {want} model never drove")

  def test_large_model_driving(self):
    self._drive('large')
    jetlink_adapter.clear_turn_desire(self.joined, self.small)
    self.assertGreater(self.small.cleared, 0)

  def test_small_model_driving(self):
    self._drive('small')
    jetlink_adapter.clear_turn_desire(self.joined, self.small)
    self.assertGreater(self.small.cleared, 0)


class TestWithoutJetLink(unittest.TestCase):
  def test_one_model(self):
    # modeld_v2 with a big model of its own and no chestnut: small_model is None
    model = SmallModel()
    jetlink_adapter.clear_turn_desire(model, None)
    self.assertEqual(model.cleared, 1)

  def test_the_same_model_twice(self):
    # modeld_v2 with only the small model: model is small_model, cleared twice as upstream does
    model = SmallModel()
    jetlink_adapter.clear_turn_desire(model, model)
    self.assertEqual(model.cleared, 2)

  def test_two_models(self):
    # a chestnut's big model and the small one, both ModelStates
    model, small_model = SmallModel(), SmallModel()
    jetlink_adapter.clear_turn_desire(model, small_model)
    self.assertEqual((model.cleared, small_model.cleared), (1, 1))

  def test_model_without_one(self):
    small_model = SmallModel()
    jetlink_adapter.clear_turn_desire(LargeModel(), small_model)
    self.assertEqual(small_model.cleared, 1)

  def test_error_inside_the_clear_raises(self):
    # only a missing method is skipped, even an AttributeError from inside a real one reaches modeld
    for error in (RuntimeError('tinygrad'), AttributeError('adapter')):
      with self.subTest(error=error):
        model = SmallModel()
        model.clear_turn_desire = mock.Mock(side_effect=error)
        with self.assertRaises(type(error)):
          jetlink_adapter.clear_turn_desire(model, None)


class TestModeld(unittest.TestCase):
  def test_modeld_v2_clears_through_the_adapter(self):
    source = (Path(BASEDIR) / 'openpilot/sunnypilot/modeld_v2/modeld.py').read_text()
    self.assertEqual(source.count('jetlink_adapter.clear_turn_desire(small_model, model)'), 1)
    # no direct call left on the joined model, which a model without one would raise on (ModelState's own self call stays)
    self.assertEqual(source.count('.clear_turn_desire()'), source.count('self.clear_turn_desire()'))


if __name__ == '__main__':
  unittest.main()
