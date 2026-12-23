import hmac
from http.client import HTTPConnection
from http.server import HTTPServer, BaseHTTPRequestHandler
import json
from threading import Event
import unittest
from unittest.mock import Mock, patch

from bluepilot.system.bluetooth import hotspot


class TestHotspot(unittest.TestCase):
  def test_route_part_renews_only_an_active_matching_media_hotspot(self):
    authorized = True
    lease = hotspot.Hotspot(lambda: authorized)
    with patch.multiple(hotspot, ADDRESS="127.0.0.1", PORT=0):
      lease._serve()
    self.addCleanup(lease.close)
    lease._server.renew(10)
    origin = lease.origin
    self.assertEqual(lease.renew_download("http://other.local"), 0)
    self.assertLessEqual(lease.credentials()["expiresIn"], 10)
    self.assertEqual(lease.renew_download(origin), hotspot.LEASE_SECONDS)
    self.assertGreater(lease.credentials()["expiresIn"], 590)
    authorized = False
    self.assertEqual(lease.renew_download(origin), 0)
    authorized = True
    lease._server.renew(0)
    self.assertEqual(lease.renew_download(origin), 0)

  def test_temporary_wifi_profile_follows_bus_and_restores_previous_profile(self):
    bus = Mock()
    lease = hotspot.Hotspot(lambda: True)
    with (patch.object(hotspot, "open_dbus_connection", return_value=bus),
          patch.object(hotspot, "_call", side_effect=[("/device",), ("/settings/ap", "/active/ap", {}), (), ("/active/sta",)]) as call,
          patch.object(hotspot, "_get", side_effect=[2, 0x40, "/active/old", "/settings/sta", 2, "/active/ap", 2]),
          patch.object(lease, "_serve")):
      lease.start()
      lease.close()
    options = call.call_args_list[1].args[-1][-1]
    self.assertEqual(options, {"persist": ("s", "volatile"), "bind-activation": ("s", "dbus-client")})
    self.assertEqual(call.call_args_list[2].args[3:], ("DeactivateConnection", "o", ("/active/ap",)))
    self.assertEqual(call.call_args.args[3:], ("ActivateConnection", "ooo", ("/settings/sta", "/device", "/")))
    bus.close.assert_called_once()

  def test_cancel_pending_activation_while_previous_wifi_is_deactivating(self):
    bus = Mock()
    lease = hotspot.Hotspot(lambda: True)
    lease._bus = bus
    lease._device = "/device"
    lease._previous = "/settings/sta"
    lease._active = "/active/ap"
    with (patch.object(hotspot, "_call", side_effect=[(), ("/active/sta",)]) as call,
          patch.object(hotspot, "_get", side_effect=["/active/old", "/settings/sta", 3, 1, 2]),
          patch.object(hotspot.time, "sleep")):
      lease.close()
    self.assertEqual([entry.args[3] for entry in call.call_args_list], ["DeactivateConnection", "ActivateConnection"])
    bus.close.assert_called_once()

  def test_challenge_proof_stops_when_the_bluetooth_session_ends(self):
    authorized = True
    lease = hotspot.Hotspot(lambda: authorized)
    with patch.multiple(hotspot, ADDRESS="127.0.0.1", PORT=0):
      lease._serve()
    self.addCleanup(lease.close)
    connection = HTTPConnection("127.0.0.1", lease._server.server_port, timeout=2)
    self.addCleanup(connection.close)
    nonce = bytes(range(16))
    path = f"/api/companion/proof?nonce={nonce.hex()}"
    connection.request("GET", path)
    response = connection.getresponse()
    self.assertEqual(response.status, 200)
    expected = hmac.digest(bytes.fromhex(lease.credentials()["key"]), nonce, "sha256").hex()
    self.assertEqual(json.load(response), {"proof": expected})
    connection.request("GET", "/api/companion/settings")
    response = connection.getresponse()
    self.assertEqual(response.status, 404)
    response.read()
    authorized = False
    connection.request("GET", path)
    response = connection.getresponse()
    self.assertEqual(response.status, 403)
    response.read()


  def test_hotspot_advertises_a_free_media_port_if_another_server_owns_the_default(self):
    with HTTPServer(("127.0.0.1", 0), BaseHTTPRequestHandler) as portal:
      lease = hotspot.Hotspot(lambda: True)
      self.addCleanup(lease.close)
      with patch.multiple(hotspot, ADDRESS="127.0.0.1", PORT=portal.server_port):
        lease._serve()
      self.assertNotEqual(lease._server.server_port, portal.server_port)
      self.assertEqual(lease.credentials()["address"], f"http://127.0.0.1:{lease._server.server_port}")

  def test_camera_hotspot_separates_network_and_camera_proofs_and_blocks_downloads(self):
    lease = hotspot.Hotspot(lambda: True, camera=True)
    with patch.multiple(hotspot, ADDRESS="127.0.0.1", PORT=0):
      lease._serve()
    self.addCleanup(lease.close)
    credentials = lease.credentials()
    self.assertNotEqual(credentials["key"], credentials["cameraKey"])
    self.assertFalse(lease.expired)
    connection = HTTPConnection("127.0.0.1", lease._server.server_port, timeout=2)
    self.addCleanup(connection.close)
    connection.request("GET", "/api/companion/download")
    response = connection.getresponse()
    self.assertEqual(response.status, 404)
    response.read()
    lease._server.camera.close()
    self.assertTrue(lease.expired)

  def test_camera_worker_yields_pending_and_closes_when_cancelled_during_activation(self):
    entered = Event()
    activated = Event()
    closed = Event()
    with (patch("openpilot.common.params.Params") as params,
          patch("bluepilot.system.bluetooth.software.snapshot", return_value={"busy": False}),
          patch.object(hotspot, "Hotspot") as network):
      params.return_value.get.return_value = None

      def activate():
        entered.set()
        activated.wait(2)

      network.return_value.start.side_effect = activate
      network.return_value.close.side_effect = closed.set
      worker = hotspot.HotspotWorker(lambda: True, camera=True)
      self.assertTrue(entered.wait(2))
      self.assertEqual(worker.result, {"pending": True})
      worker.cancel()
      self.assertFalse(network.call_args.args[0]())
      activated.set()
      self.assertTrue(closed.wait(2))
      self.assertTrue(worker.wait_for_stop(2))
      network.return_value.close.assert_called_once()

  def test_busy_updater_does_not_start_a_camera_hotspot(self):
    finalized = Event()
    with (patch("openpilot.common.params.Params"),
          patch("bluepilot.system.bluetooth.software.snapshot", return_value={"busy": True}),
          patch.object(hotspot, "Hotspot") as network):
      network.return_value.close.side_effect = finalized.set
      worker = hotspot.HotspotWorker(lambda: True, camera=True)
      self.assertTrue(finalized.wait(2))
      self.assertTrue(worker.wait_for_stop(2))
      self.assertIn("finish updating", worker.result["error"])
      network.return_value.start.assert_not_called()
