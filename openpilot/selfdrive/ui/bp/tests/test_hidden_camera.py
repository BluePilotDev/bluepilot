"""A hidden road camera (Minimal Driving View, Rad Racer, the comma four's Dashboard) is received but never converted (#837).

No window here: the camera stream, the native conversion and the rectangle draw are stubbed.
"""
import types
from unittest import mock

import raylib_nb as rl

from openpilot.cereal.visionipc import VisionStreamType
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.bp.mici.onroad.cameraview_bp import MiciCameraViewBP
from openpilot.selfdrive.ui.bp.onroad.cameraview_bp import CameraViewBP
from openpilot.selfdrive.ui.ui_state import ui_state

ROAD = VisionStreamType.VISION_STREAM_NARROW_ROAD
CABIN = VisionStreamType.VISION_STREAM_CABIN
RECT = rl.Rectangle(0, 0, 400, 200)


class FakeClient:
  """A connected camera stream: each frame put in `queue` is received once."""
  num_buffers = 5

  def __init__(self):
    self.queue: list = []

  def is_connected(self) -> bool:
    return True

  def recv(self, timeout_ms=0):
    return self.queue.pop(0) if self.queue else None


def frame(data: str):
  return types.SimpleNamespace(data=data, uv_offset=0, stride=1928, width=1928, height=1208)


class TestHiddenCamera(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    self.nv12 = mock.Mock()
    for patch in (mock.patch.object(rl.cpu, "nv12", self.nv12),
                  mock.patch.object(rl.cpu, "target_raylib"),
                  mock.patch.object(rl, "draw_rectangle_rec"),
                  mock.patch.object(ui_state, "is_onroad", return_value=True)):
      patch.start()
      self.addCleanup(patch.stop)

  def _view(self, cls, stream=ROAD, **settings):
    params = Params()
    for key, default in (("BPHideCameraView", False), ("BPThemePack", "")):
      params.put(key, settings.get(key, default), block=True)
    view = cls("camerad", stream)
    view.client = FakeClient()
    return view

  def _draw(self, view, data: str | None = None) -> list:
    """Draws one frame, with a new camera frame if given; the (frame data, new frame flag) of each conversion."""
    if data is not None:
      view.client.queue.append(frame(data))
    self.nv12.reset_mock()
    view.render(RECT)
    self.assertIs(rl.cpu.nv12, self.nv12)  # put back for every other camera view
    return [(call.args[0], call.args[-1]) for call in self.nv12.call_args_list]

  def test_hidden_frames_are_received_but_not_converted(self):
    hidden = ((CameraViewBP, {"BPHideCameraView": True}), (CameraViewBP, {"BPThemePack": "rad_racer"}),
              (MiciCameraViewBP, {"BPHideCameraView": True}), (MiciCameraViewBP, {"BPThemePack": "rad_racer"}),
              (MiciCameraViewBP, {"BPThemePack": "dashboard"}))
    for cls, settings in hidden:
      with self.subTest(view=cls.__name__, **settings):
        view = self._view(cls, **settings)
        for data in ("first", "second"):
          self.assertEqual(self._draw(view, data), [])
          self.assertEqual(view.frame.data, data)

  def test_shown_and_cabin_frames_are_converted(self):
    for cls in (CameraViewBP, MiciCameraViewBP):
      for stream, hide in ((ROAD, False), (CABIN, False), (CABIN, True)):
        with self.subTest(view=cls.__name__, stream=stream, hide=hide):
          view = self._view(cls, stream, BPHideCameraView=hide)
          self.assertEqual(self._draw(view, "first"), [("first", True)])

  def test_camera_is_back_on_the_frame_that_reads_the_setting(self):
    for cls in (CameraViewBP, MiciCameraViewBP):
      with self.subTest(view=cls.__name__):
        view = self._view(cls, BPHideCameraView=True)
        self._draw(view, "before")
        Params().put("BPHideCameraView", False, block=True)
        for _ in range(58):
          self.assertEqual(self._draw(view), [])
        # no camera frame came in with this one: the last one received was never converted, so it counts as new
        self.assertEqual(self._draw(view), [("before", True)])

  def test_conversion_is_put_back_when_the_render_raises(self):
    for cls in (CameraViewBP, MiciCameraViewBP):
      with self.subTest(view=cls.__name__):
        view = self._view(cls, BPHideCameraView=True)
        with mock.patch.object(view.client, "recv", side_effect=RuntimeError), self.assertRaises(RuntimeError):
          view.render(RECT)
        self.assertIs(rl.cpu.nv12, self.nv12)
