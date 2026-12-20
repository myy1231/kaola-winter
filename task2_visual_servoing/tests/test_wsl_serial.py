"""模拟 usbipd 和 WSL 节点，不打开串口。"""
import json
from unittest import TestCase
from unittest.mock import Mock, call, patch

from ..core import wsl_serial
from ..core.servo_bus import SO101ServoBus


class WslPortTests(TestCase):
    def setUp(self):
        self.port = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B90100526-if00"
        self.arm = SO101ServoBus({"port": self.port}, Mock())
        self.connect = self.enterContext(patch.object(self.arm, "_connect_once"))
        self.enterContext(patch.object(wsl_serial.platform, "release", return_value="microsoft-standard-WSL2"))
        self.exists = self.enterContext(patch.object(wsl_serial.Path, "exists", return_value=False))
        self.ready = self.enterContext(patch.object(wsl_serial.Path, "is_char_device", return_value=True))
        self.enterContext(patch.object(wsl_serial.time, "sleep"))
        self.usbipd = self.enterContext(patch.object(wsl_serial, "_usbipd"))
        self.follower = dict(BusId="4-2", InstanceId=r"USB\VID_1A86&PID_55D3\5B90100526",
                             PersistedGuid="shared", ClientIPAddress=None)
        self.leader = dict(self.follower, BusId="3-1", InstanceId=r"USB\VID_1A86&PID_55D3\5B90103214")

    def state(self, *devices):
        self.usbipd.return_value = json.dumps({"Devices": devices})

    def test_handshake_disconnect_recovers_once_by_identity(self):
        self.exists.side_effect = [True, False]
        self.ready.side_effect = [False, True]
        self.state(self.leader, self.follower)
        self.connect.side_effect = [ConnectionError("empty read"), None]
        self.arm.connect()
        self.assertEqual(self.connect.call_count, 2)
        self.assertEqual(self.usbipd.call_args_list, [call("state"), call("attach", "--wsl", "--busid", "4-2")])

    def test_already_restored_does_not_retry_a_second_failure(self):
        self.state(self.follower)
        self.connect.side_effect = ConnectionError("still unavailable")
        with self.assertRaisesRegex(ConnectionError, "still unavailable"):
            self.arm.connect()
        self.connect.assert_called_once()
        self.assertEqual(self.usbipd.call_count, 2)

    def test_no_attach_for_wrong_or_unshared_device(self):
        for devices in ([self.leader], [dict(self.follower, BusId=None)],
                        [self.follower, self.follower], [dict(self.follower, PersistedGuid=None)]):
            with self.subTest(devices=devices):
                self.state(*devices)
                self.usbipd.reset_mock()
                with self.assertRaises(RuntimeError):
                    self.arm.connect()
                self.usbipd.assert_called_once_with("state")
                self.connect.assert_not_called()

    def test_attached_elsewhere_or_no_node_never_opens_bus(self):
        self.state(dict(self.follower, ClientIPAddress="127.0.0.1"))
        with patch.object(wsl_serial.time, "monotonic", side_effect=[0., 5.]):
            with self.assertRaisesRegex(RuntimeError, "未等到"):
                self.arm.connect()
        self.usbipd.assert_called_once_with("state")
        self.connect.assert_not_called()

    def test_existing_port_busy_bad_calibration_and_unrelated_paths(self):
        self.assertFalse(wsl_serial.restore_wsl_port("/dev/ttyACM0"))
        with patch.object(wsl_serial.platform, "release", return_value="linux"):
            self.assertFalse(wsl_serial.restore_wsl_port(self.port))
        self.exists.return_value = True
        for error in (RuntimeError("busy"), ValueError("EEPROM"), ConnectionError("empty read")):
            self.connect.reset_mock()
            self.connect.side_effect = error
            with self.assertRaises(type(error)):
                self.arm.connect()
            self.connect.assert_called_once()
        self.usbipd.assert_not_called()
