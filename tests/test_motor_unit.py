import asyncio
import importlib
import io
import sys
import types
import unittest
from contextlib import redirect_stdout
from unittest.mock import MagicMock, patch


class FakeMotor:
    def __init__(self):
        self.effort = 0.0
        self.speed = 0.0
        self.position = 0.0
        self.measured_speed = 0.0

    def set_effort(self, effort):
        self.effort = effort

    def set_speed(self, speed):
        self.speed = speed

    def get_position(self):
        return self.position

    def get_speed(self):
        return self.measured_speed

    def reset_encoder_position(self):
        self.position = 0.0


def _load_usb_control():
    """Import usb_control with MicroPython and XRPLib modules stubbed out."""
    left_motor = FakeMotor()
    right_motor = FakeMotor()
    motor_three = FakeMotor()
    motor_four = FakeMotor()

    xrplib_pkg = types.ModuleType("XRPLib")
    defaults_mod = types.ModuleType("XRPLib.defaults")
    defaults_mod.Board = MagicMock()
    defaults_mod.drivetrain = MagicMock()
    defaults_mod.imu = MagicMock()
    defaults_mod.left_motor = left_motor
    defaults_mod.right_motor = right_motor

    encoded_motor_mod = types.ModuleType("XRPLib.encoded_motor")

    class FakeEncodedMotor:
        @staticmethod
        def get_default_encoded_motor(idx):
            if idx == 3:
                return motor_three
            if idx == 4:
                return motor_four
            raise ValueError(f"Unexpected index {idx}")

    encoded_motor_mod.EncodedMotor = FakeEncodedMotor

    rangefinder_mod = types.ModuleType("XRPLib.rangefinder")
    rangefinder_mod.Rangefinder = MagicMock()

    servo_mod = types.ModuleType("XRPLib.servo")
    servo_mod.Servo = MagicMock()

    micropython_mod = types.ModuleType("micropython")
    micropython_mod.kbd_intr = MagicMock()

    uselect_mod = types.ModuleType("uselect")

    fake_modules = {
        "uselect": uselect_mod,
        "micropython": micropython_mod,
        "XRPLib": xrplib_pkg,
        "XRPLib.defaults": defaults_mod,
        "XRPLib.encoded_motor": encoded_motor_mod,
        "XRPLib.rangefinder": rangefinder_mod,
        "XRPLib.servo": servo_mod,
    }

    with patch.dict(sys.modules, fake_modules):
        with patch.object(asyncio, "run") as mock_run:
            # Close the unawaited main() coroutine passed to asyncio.run
            mock_run.side_effect = lambda coro: coro.close()
            sys.modules.pop("xrp_usb_controller.usb_control", None)
            mod = importlib.import_module("xrp_usb_controller.usb_control")

    return mod, {1: left_motor, 2: right_motor, 3: motor_three, 4: motor_four}


class USBControlMotorTests(unittest.TestCase):
    def setUp(self):
        self.mod, self.motors = _load_usb_control()

    def _run_cmd(self, line: str) -> str:
        buf = io.StringIO()
        with redirect_stdout(buf):
            asyncio.run(self.mod.handle_command(line))
        return buf.getvalue().strip()

    def test_motor_effort_speed_stop_all_four(self):
        for mid in (1, 2, 3, 4):
            self.assertEqual(self._run_cmd(f"MOTOR,{mid},EFFORT,0.45"), f"ACK:MOTOR,{mid},EFFORT")
            self.assertAlmostEqual(self.motors[mid].effort, 0.45)

            self.assertEqual(self._run_cmd(f"MOTOR,{mid},SPEED,60"), f"ACK:MOTOR,{mid},SPEED")
            self.assertAlmostEqual(self.motors[mid].speed, 60.0)

            self.assertEqual(self._run_cmd(f"MOTOR,{mid},STOP"), f"ACK:MOTOR,{mid},STOP")
            self.assertEqual(self.motors[mid].effort, 0)

    def test_motor_telemetry_and_reset(self):
        self.motors[1].position = 2.5
        self.motors[1].measured_speed = 42.25
        self.assertEqual(self._run_cmd("MOTOR,1,GET_POS"), "ACK:MOTOR,1,2.5000")
        self.assertEqual(self._run_cmd("MOTOR,1,GET_SPEED"), "ACK:MOTOR,1,42.25")
        self.assertEqual(self._run_cmd("MOTOR,1,RESET_POS"), "ACK:MOTOR,1,RESET_POS")
        self.assertEqual(self.motors[1].position, 0.0)

    def test_motor_validation_errors(self):
        self.assertTrue(self._run_cmd("MOTOR").startswith("ERR:BAD_ARGS:MOTOR"))
        self.assertTrue(self._run_cmd("MOTOR,1").startswith("ERR:BAD_ARGS:MOTOR"))
        self.assertTrue(self._run_cmd("MOTOR,5,STOP").startswith("ERR:INVALID_VAL:"))
        self.assertTrue(self._run_cmd("MOTOR,0,STOP").startswith("ERR:INVALID_VAL:"))
        self.assertTrue(self._run_cmd("MOTOR,1,EFFORT").startswith("ERR:INVALID_VAL:"))
        self.assertTrue(self._run_cmd("MOTOR,1,SPEED").startswith("ERR:INVALID_VAL:"))
        self.assertTrue(self._run_cmd("MOTOR,1,STOP,1").startswith("ERR:INVALID_VAL:"))
        self.assertTrue(self._run_cmd("MOTOR,1,GET_POS,1").startswith("ERR:INVALID_VAL:"))
        self.assertTrue(self._run_cmd("MOTOR,1,BOGUS").startswith("ERR:INVALID_VAL:"))


class XRPControllerMotorClientTests(unittest.TestCase):
    def _make_controller(self, responses):
        from xrp_usb_controller.usb_controller import XRPController

        fake_ser = MagicMock()
        fake_ser.is_open = True
        fake_ser.in_waiting = 0
        encoded = [(r + "\n").encode("utf-8") for r in responses]
        fake_ser.readline.side_effect = encoded

        with patch("xrp_usb_controller.usb_controller.serial.Serial", return_value=fake_ser):
            with patch.object(XRPController, "sync_connection", return_value=True):
                with patch.object(XRPController, "get_version", return_value="0.4.0"):
                    bot = XRPController()
        return bot, fake_ser

    def test_client_motor_commands(self):
        bot, fake_ser = self._make_controller([
            "ACK:MOTOR,3,EFFORT",
            "ACK:MOTOR,3,SPEED",
            "ACK:MOTOR,3,STOP",
            "ACK:MOTOR,3,1.2500",
            "ACK:MOTOR,3,55.50",
            "ACK:MOTOR,3,RESET_POS",
            "ERR:INVALID_VAL:Invalid motor ID: 9",
        ])

        self.assertEqual(bot.set_motor_effort(3, 0.75), "ACK:MOTOR,3,EFFORT")
        self.assertEqual(bot.set_motor_speed(3, 60.0), "ACK:MOTOR,3,SPEED")
        self.assertEqual(bot.stop_motor(3), "ACK:MOTOR,3,STOP")
        self.assertAlmostEqual(bot.get_motor_position(3), 1.25)
        self.assertAlmostEqual(bot.get_motor_speed(3), 55.5)
        self.assertEqual(bot.reset_motor_position(3), "ACK:MOTOR,3,RESET_POS")
        self.assertIsNone(bot.get_motor_position(9))

        sent = [call.args[0] for call in fake_ser.write.call_args_list]
        self.assertEqual(sent, [
            b"MOTOR,3,EFFORT,0.75\n",
            b"MOTOR,3,SPEED,60.0\n",
            b"MOTOR,3,STOP\n",
            b"MOTOR,3,GET_POS\n",
            b"MOTOR,3,GET_SPEED\n",
            b"MOTOR,3,RESET_POS\n",
            b"MOTOR,9,GET_POS\n",
        ])


if __name__ == "__main__":
    unittest.main()
