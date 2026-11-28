"""
Unit tests for direct MAV_CMD_DO_AUX_FUNCTION command handling in Sub and MonoSlamBridge.

colcon test --packages-select orca_bridge
colcon test-result --all --verbose
"""

import importlib.util
import pathlib
import unittest
from unittest.mock import MagicMock

import pymavlink.dialects.v20.ardupilotmega as apm

from orca_bridge.sub import Sub


def load_slam_bridge_module():
    script_path = pathlib.Path(__file__).resolve().parents[1] / 'scripts' / 'slam_bridge.py'
    spec = importlib.util.spec_from_file_location('slam_bridge', script_path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def make_command_long(
    target_system: int,
    target_component: int,
    command: int = apm.MAV_CMD_DO_AUX_FUNCTION,
    param1: float = 1.0,
    param2: float = 2.0,
    src_system: int = 255,
    src_component: int = 190,
):
    msg = apm.MAVLink_command_long_message(
        target_system,
        target_component,
        command,
        0,
        param1,
        param2,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
    )
    msg.get_srcSystem = lambda: src_system
    msg.get_srcComponent = lambda: src_component
    return msg


class TestAuxCommand(unittest.TestCase):
    def setUp(self):
        self.logger = MagicMock()
        self.slam_bridge_mod = load_slam_bridge_module()

    def make_bridge_stub(self, service_ready: bool = True):
        bridge = object.__new__(self.slam_bridge_mod.MonoSlamBridge)
        bridge.get_logger = MagicMock(return_value=self.logger)
        bridge.conn = MagicMock()
        bridge.mono_param_client = MagicMock()
        bridge.mono_param_client.service_is_ready.return_value = service_ready
        return bridge

    def test_sub_dispatches_command_long(self):
        sub = Sub()
        conn = MagicMock()
        conn.target_system = 1
        cmd_msg = make_command_long(200, 197, param1=1.0, param2=2.0)
        conn.recv_match.side_effect = [cmd_msg, None]

        received = []
        sub.update(conn, now_s=10.0, logger=self.logger, on_command_long=received.append)

        self.assertIn('COMMAND_LONG', Sub.MAVLINK_MSGS)
        self.assertEqual(received, [cmd_msg])

    def test_enable_and_disable_slam_from_aux_function(self):
        bridge = self.make_bridge_stub(service_ready=True)

        # Cockpit "SLAM on" action: (200, 197), param1=1, param2=2
        on_msg = make_command_long(200, 197, param1=1.0, param2=2.0)
        bridge.handle_command_long(on_msg)

        bridge.mono_param_client.call_async.assert_called_once()
        req_on = bridge.mono_param_client.call_async.call_args[0][0]
        self.assertEqual(req_on.parameters[0].name, 'enable_slam')
        self.assertTrue(req_on.parameters[0].value.bool_value)
        bridge.conn.mav.command_ack_send.assert_called_once_with(
            apm.MAV_CMD_DO_AUX_FUNCTION,
            apm.MAV_RESULT_ACCEPTED,
            0,
            0,
            255,
            190,
        )

        bridge.mono_param_client.call_async.reset_mock()
        bridge.conn.mav.command_ack_send.reset_mock()

        # Cockpit "SLAM off" action: (200, 197), param1=1, param2=0
        off_msg = make_command_long(200, 197, param1=1.0, param2=0.0)
        bridge.handle_command_long(off_msg)

        bridge.mono_param_client.call_async.assert_called_once()
        req_off = bridge.mono_param_client.call_async.call_args[0][0]
        self.assertEqual(req_off.parameters[0].name, 'enable_slam')
        self.assertFalse(req_off.parameters[0].value.bool_value)
        bridge.conn.mav.command_ack_send.assert_called_once_with(
            apm.MAV_CMD_DO_AUX_FUNCTION,
            apm.MAV_RESULT_ACCEPTED,
            0,
            0,
            255,
            190,
        )

    def test_ignores_other_targets(self):
        bridge = self.make_bridge_stub()

        for target in [(1, 1), (200, 1), (0, 0)]:
            msg = make_command_long(*target, param1=1.0, param2=2.0)
            bridge.handle_command_long(msg)

        bridge.mono_param_client.call_async.assert_not_called()
        bridge.conn.mav.command_ack_send.assert_not_called()

    def test_broadcast_component_on_companion_system(self):
        bridge = self.make_bridge_stub()

        # Unknown command to MAV_COMP_ID_ALL on system 200 should be silently ignored
        other_cmd = make_command_long(200, apm.MAV_COMP_ID_ALL, command=apm.MAV_CMD_REQUEST_MESSAGE)
        bridge.handle_command_long(other_cmd)
        bridge.conn.mav.command_ack_send.assert_not_called()

        # AUX_FUNCTION to MAV_COMP_ID_ALL on system 200 is accepted
        aux_cmd = make_command_long(200, apm.MAV_COMP_ID_ALL, param1=1.0, param2=2.0)
        bridge.handle_command_long(aux_cmd)
        bridge.mono_param_client.call_async.assert_called_once()
        bridge.conn.mav.command_ack_send.assert_called_once()

    def test_invalid_commands_and_params_send_negative_ack(self):
        bridge = self.make_bridge_stub()

        # Unsupported command addressed to (200, 197)
        bridge.handle_command_long(make_command_long(200, 197, command=apm.MAV_CMD_REQUEST_MESSAGE))
        self.assertEqual(bridge.conn.mav.command_ack_send.call_args[0][1], apm.MAV_RESULT_UNSUPPORTED)

        # Unsupported aux_func
        bridge.conn.mav.command_ack_send.reset_mock()
        bridge.handle_command_long(make_command_long(200, 197, param1=99.0, param2=2.0))
        self.assertEqual(bridge.conn.mav.command_ack_send.call_args[0][1], apm.MAV_RESULT_UNSUPPORTED)

        # Unsupported switch position (e.g. 1 = middle)
        bridge.conn.mav.command_ack_send.reset_mock()
        bridge.handle_command_long(make_command_long(200, 197, param1=1.0, param2=1.0))
        self.assertEqual(bridge.conn.mav.command_ack_send.call_args[0][1], apm.MAV_RESULT_DENIED)

        bridge.mono_param_client.call_async.assert_not_called()

    def test_service_not_ready_returns_temporarily_rejected(self):
        bridge = self.make_bridge_stub(service_ready=False)

        bridge.handle_command_long(make_command_long(200, 197, param1=1.0, param2=2.0))

        bridge.mono_param_client.call_async.assert_not_called()
        bridge.conn.mav.command_ack_send.assert_called_once_with(
            apm.MAV_CMD_DO_AUX_FUNCTION,
            apm.MAV_RESULT_TEMPORARILY_REJECTED,
            0,
            0,
            255,
            190,
        )


if __name__ == '__main__':
    unittest.main()
