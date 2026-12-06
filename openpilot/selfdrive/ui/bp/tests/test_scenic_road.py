import datetime
import json
import math
import unittest

import numpy as np

from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.ui.bp.onroad.rendered_world import (
  DRIVING_SCENE_RENDERED, DRIVING_SCENE_SCENIC, NEAR_X, RENDERED, ROAD, SHOULDER_W, TREE_GAP, TREE_SPACING, FOG, RenderedWorld, fogged,
  migrate_scenic_scene, scene_trees, tree_layout,
)
from openpilot.selfdrive.ui.bp.onroad.scenic_sky import (
  DAY, DUSK, NIGHT, SKY_AUTO, SKY_DAY, SKY_NIGHT, SkyClock, palette_for_elevation, sun_elevation,
)


def utc(*args) -> float:
  return datetime.datetime(*args, tzinfo=datetime.UTC).timestamp()


class FakeGps:
  def __init__(self, lat, lon, unix_s, fix=True):
    self.latitude, self.longitude, self.unixTimestampMillis, self.hasFix = lat, lon, int(unix_s * 1000), fix


class FakeSM:
  def __init__(self, gps: FakeGps | None = None):
    self.data = {"gpsLocation": gps} if gps is not None else {}
    self.seen = dict.fromkeys(self.data, True)
    self.alive = dict.fromkeys(self.data, True)

  def __getitem__(self, k):
    return self.data[k]


class FakeParams:
  def __init__(self, position=None):
    self.position = position

  def get(self, key):
    return json.dumps(self.position) if key == "LastGPSPositionFused" and self.position else None


class TestSun(unittest.TestCase):
  def test_overhead_at_noon_on_the_equator_at_the_equinox(self):
    self.assertGreater(sun_elevation(0.0, 0.0, utc(2026, 3, 20, 12, 7)), 89.0)
    self.assertLess(sun_elevation(0.0, 0.0, utc(2026, 3, 21, 0, 7)), -89.0)

  def test_solstice_noon(self):
    # 40 N on the June solstice: the sun at noon is 90 - 40 + 23.44 degrees up
    self.assertAlmostEqual(sun_elevation(40.0, 0.0, utc(2026, 6, 21, 12, 2)), 73.44, delta=0.3)

  def test_rises_in_the_east(self):
    # at 90 W the sun is up hours after it is up at 0: the same instant is earlier in the morning there
    t = utc(2026, 3, 20, 9, 0)
    self.assertGreater(sun_elevation(0.0, 0.0, t), 40.0)
    self.assertLess(sun_elevation(0.0, -90.0, t), 0.0)


class TestPalettes(unittest.TestCase):
  def test_keyframes(self):
    self.assertEqual(palette_for_elevation(-30.0), NIGHT)
    self.assertEqual(palette_for_elevation(0.0), DUSK)
    self.assertEqual(palette_for_elevation(45.0), DAY)

  def test_between_keyframes_is_a_blend(self):
    p = palette_for_elevation(-6.0)
    self.assertNotIn(p, (NIGHT, DUSK))
    for a, b, c in zip(NIGHT.sky_bottom, p.sky_bottom, DUSK.sky_bottom, strict=True):
      self.assertTrue(min(a, c) <= b <= max(a, c))
    self.assertTrue(0.0 < p.night < 1.0)

  def test_dark_skies_have_stars_and_lights(self):
    self.assertEqual(DAY.stars, 0.0)
    self.assertEqual(DAY.night, 0.0)
    self.assertEqual(NIGHT.stars, 1.0)
    self.assertEqual(NIGHT.night, 1.0)

  def test_the_rendered_look_is_unchanged(self):
    # the rendered world draws with its own colors: the same as before palettes
    for x in (5.0, 100.0, 300.0):
      c = fogged(ROAD, x)
      t = min(1.0, max(0.0, (x - 30.0) / 230.0)) * 0.85
      want = [int(ROAD[i] + (FOG[i] - ROAD[i]) * t) for i in range(3)]
      self.assertEqual([c.r, c.g, c.b], want)
    self.assertEqual(RENDERED.road, ROAD)


class TestSkyClock(unittest.TestCase):
  def test_follows_the_gps_fix(self):
    clock = SkyClock(FakeParams())
    clock.update(FakeSM(FakeGps(1.0, 1.0, utc(2026, 3, 20, 0, 0))), now=0.0)
    self.assertEqual(clock.palette(SKY_AUTO), NIGHT)
    clock = SkyClock(FakeParams())
    clock.update(FakeSM(FakeGps(1.0, 1.0, utc(2026, 3, 20, 12, 0))), now=0.0)
    self.assertEqual(clock.palette(SKY_AUTO), DAY)

  def test_a_fix_without_a_position_is_not_used(self):
    clock = SkyClock(FakeParams())
    self.assertIsNone(clock.look(FakeSM(FakeGps(0.0, 0.0, utc(2026, 3, 20, 0, 0))), wall=0.0))
    self.assertIsNone(clock.look(FakeSM(FakeGps(1.0, 1.0, utc(2026, 3, 20, 0, 0), fix=False)), wall=0.0))

  def test_saved_position_and_the_clock_without_a_fix(self):
    clock = SkyClock(FakeParams({"latitude": 1.0, "longitude": 1.0}))
    e = clock.look(FakeSM(), now=0.0, wall=utc(2026, 3, 20, 12, 0))
    assert e is not None
    self.assertGreater(e, 80.0)

  def test_light_level_when_nothing_says_where(self):
    clock = SkyClock(FakeParams())
    clock.update(FakeSM(), light=0.0, now=0.0)
    self.assertEqual(clock.palette(SKY_AUTO), NIGHT)
    clock = SkyClock(FakeParams())
    clock.update(FakeSM(), light=90.0, now=0.0)
    self.assertEqual(clock.palette(SKY_AUTO), DAY)

  def test_day_when_nothing_is_known(self):
    clock = SkyClock(FakeParams())
    clock.update(FakeSM(), light=-1.0, now=0.0)
    self.assertIsNone(clock.elevation)
    self.assertEqual(clock.palette(SKY_AUTO), DAY)

  def test_a_held_sky(self):
    clock = SkyClock(FakeParams())
    clock.update(FakeSM(FakeGps(1.0, 1.0, utc(2026, 3, 20, 12, 0))), now=0.0)
    self.assertEqual(clock.palette(SKY_NIGHT), NIGHT)
    self.assertEqual(clock.palette(SKY_DAY), DAY)

  def test_the_sky_changes_slowly(self):
    # a tunnel's dark: the sky does not snap to night
    clock = SkyClock(FakeParams())
    clock.update(FakeSM(), light=90.0, now=0.0)
    t, start = 0.0, clock.elevation
    for _ in range(20 * 20):  # 20 s
      t += 0.05
      clock.update(FakeSM(), light=0.0, now=t)
    assert start is not None and clock.elevation is not None
    self.assertLess(clock.elevation, start)
    self.assertNotEqual(clock.palette(SKY_AUTO), NIGHT)


class TestTrees(unittest.TestCase):
  @staticmethod
  def bounds(xs):
    return np.full_like(xs, -5.5), np.full_like(xs, 5.5)

  def test_layout_is_fixed_and_passes_at_your_speed(self):
    a = scene_trees(100.0, self.bounds, 150.0)
    self.assertEqual(a, scene_trees(100.0, self.bounds, 150.0))
    b = scene_trees(103.0, self.bounds, 150.0)  # 3 m later: the same trees, 3 m nearer
    near_a = {(round(t.y, 3), round(t.height, 3)): t.x for t in a}
    moved = [near_a[(round(t.y, 3), round(t.height, 3))] - t.x for t in b if (round(t.y, 3), round(t.height, 3)) in near_a]
    self.assertGreater(len(moved), 5)
    for d in moved:
      self.assertAlmostEqual(d, 3.0, places=3)

  def test_beside_the_road_not_on_it(self):
    trees = scene_trees(0.0, self.bounds, 150.0)
    self.assertGreater(len(trees), 10)
    for t in trees:
      self.assertGreater(abs(t.y), 5.5 + SHOULDER_W + TREE_GAP[0] - 1e-3)
      self.assertGreater(t.x, NEAR_X)
    self.assertTrue(any(t.y < 0 for t in trees) and any(t.y > 0 for t in trees))

  def test_none_without_a_road(self):
    self.assertEqual(scene_trees(0.0, lambda xs: None, 150.0), [])

  def test_layout_repeats_with_the_travel_phase(self):
    # the phase wraps at 1200 m: the slots on either side of the wrap are the same trees
    self.assertEqual([s for _, s, _ in tree_layout(1200.0 - TREE_SPACING / 2, 10.0, 100.0)],
                     [s for _, s, _ in tree_layout(-TREE_SPACING / 2, 10.0, 100.0)])


class TestTurning(unittest.TestCase):
  def test_yaw_wraps(self):
    world = RenderedWorld()
    for _ in range(1000):
      world.advance(10.0, 0.05, True, yaw_rate=1.0)
    self.assertTrue(-math.pi <= world._yaw <= math.pi)


class TestSetting(unittest.TestCase):
  def test_off_by_default(self):
    # a fresh install: the plain view, no scenery, and the scenery's sky follows the sun once picked
    with OpenpilotPrefix():
      params = Params()
      self.assertEqual(params.get_default_value("BPDrivingScene"), 0)
      self.assertEqual(params.get_default_value("BPSceneScenery"), False)
      self.assertEqual(params.get_default_value("BPSceneSky"), SKY_AUTO)
      self.assertNotEqual(int(params.get("BPDrivingScene", return_default=True)), DRIVING_SCENE_SCENIC)

  def test_scenic_road_moves_to_scenery(self):
    # a device left on the old scenic road (2) becomes the rendered world with scenery on; others are left alone
    with OpenpilotPrefix():
      params = Params()
      params.put("BPDrivingScene", DRIVING_SCENE_SCENIC, block=True)
      migrate_scenic_scene(params)
      self.assertEqual(params.get("BPDrivingScene"), DRIVING_SCENE_RENDERED)
      self.assertTrue(params.get_bool("BPSceneScenery"))
      for scene in (0, DRIVING_SCENE_RENDERED):
        params.put("BPDrivingScene", scene, block=True)
        params.put_bool("BPSceneScenery", False, block=True)
        migrate_scenic_scene(params)
        self.assertEqual(params.get("BPDrivingScene"), scene)
        self.assertFalse(params.get_bool("BPSceneScenery"))

  def test_scenery_off_wins_over_a_scenic_scene_restored_later(self):
    # the panel was built (and migrated) before a backup brought scene 2 back: turning Scenery off must stick, where
    # scene 2 alone would keep the renderer drawing scenery
    from types import SimpleNamespace
    from openpilot.selfdrive.ui.bp.layouts.settings import bluepilot
    with OpenpilotPrefix():
      params = Params()
      params.put("BPDrivingScene", DRIVING_SCENE_SCENIC, block=True)
      params.put_bool("BPSceneScenery", False, block=True)
      toggled = []
      def toggle(state, key):
        params.put_bool(key, state, block=True)
        toggled.append((key, state))
      panel = SimpleNamespace(_params=params, _toggle_callback=toggle)
      bluepilot.BluePilotLayout._set_scenery(panel, False)  # ty: ignore[invalid-argument-type]
      self.assertEqual(params.get("BPDrivingScene"), DRIVING_SCENE_RENDERED)
      self.assertFalse(params.get_bool("BPSceneScenery"))
      self.assertEqual(toggled, [("BPSceneScenery", False)])

  def test_in_the_bluepilot_panel(self):
    import inspect
    from openpilot.selfdrive.ui.bp.layouts.settings import bluepilot
    src = inspect.getsource(bluepilot.BluePilotLayout)
    for code in ('buttons=[lambda: tr("Plain"), lambda: tr("Rendered")]', '"BPSceneScenery"', 'migrate_scenic_scene(self._params)',
                 'self._params.put("BPSceneSky", button_index)', '"BPSceneMapRoads"',
                 'self._scene_sky_btn.action_item.set_enabled(rendered and scenery)',
                 'self._scene_map_roads.action_item.set_enabled(rendered)'):
      self.assertTrue(code in src, code)
    self.assertFalse('tr("Scenic")' in src)


if __name__ == "__main__":
  unittest.main()
