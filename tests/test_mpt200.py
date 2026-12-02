"""Unit tests for src/mpt200.py"""
# pylint: disable=protected-access,redefined-outer-name
import sys
from unittest.mock import MagicMock, patch

import pytest
import serial

from src import mpt200
from src.mpt200 import ErrorCode, MPT200PressureSensor


def checksum(text):
    """Pfeiffer protocol checksum: sum of ASCII values mod 256, as 3 digits."""
    return f"{sum(ord(c) for c in text) % 256:03d}"


def build_frame(address, param_num, data, action="10"):
    """Build a valid gauge reply frame (with checksum) for the given data."""
    body = f"{address:03d}{action}{param_num:03d}{len(data):02d}{data}"
    return body + checksum(body) + "\r"


def as_reads(frame):
    """Convert a frame into a list of single-byte serial.read() results."""
    return [c.encode() for c in frame]


def make_sensor(address=1, connected=True):
    """Create an MPT200PressureSensor with a mocked serial port."""
    sensor = MPT200PressureSensor(log=False, address=address)
    sensor.serial = MagicMock()
    sensor.serial.write.return_value = 1
    sensor._set_connected(connected)
    return sensor


def queue_reply(sensor, param_num, data, address=None):
    """Queue a valid gauge reply on the sensor's mocked serial port."""
    addr = sensor.address if address is None else address
    sensor.serial.read.side_effect = as_reads(build_frame(addr, param_num, data))


@pytest.fixture
def sensor():
    """A connected sensor with a mocked serial port."""
    return make_sensor()


# ---------------------------------------------------------------------------
# Construction
# ---------------------------------------------------------------------------

def test_constructor_defaults():
    """Constructor should set sane defaults and not be connected."""
    s = MPT200PressureSensor(log=False)
    assert s.address == 1
    assert s.read_timeout == 1.0
    assert s.port == "/dev/ttyS0"
    assert s.baud == 9600
    assert s.serial is None
    assert s.last_command_num == 0
    assert not s.is_connected()
    assert not s.is_initialized()
    assert s.logger is None


def test_constructor_custom_args():
    """Constructor should honour address and read_timeout."""
    s = MPT200PressureSensor(log=False, read_timeout=2.5, address=7)
    assert s.address == 7
    assert s.read_timeout == 2.5


# ---------------------------------------------------------------------------
# connect / disconnect
# ---------------------------------------------------------------------------

def test_connect_success():
    """connect should open a serial port with the expected settings."""
    s = MPT200PressureSensor(log=False, read_timeout=0.5)
    with patch.object(mpt200.serial, "Serial") as mock_serial:
        s.connect("/dev/ttyUSB0", 19200)
    mock_serial.assert_called_once_with(port="/dev/ttyUSB0", baudrate=19200,
                                        bytesize=serial.EIGHTBITS, timeout=0.5,
                                        parity=serial.PARITY_NONE,
                                        stopbits=serial.STOPBITS_ONE)
    assert s.is_connected()
    assert s.port == "/dev/ttyUSB0"
    assert s.baud == 19200
    assert s.serial is mock_serial.return_value


def test_connect_serial_exception():
    """connect should stay disconnected when the port cannot be opened."""
    s = MPT200PressureSensor(log=False)
    with patch.object(mpt200.serial, "Serial",
                      side_effect=serial.SerialException("boom")):
        s.connect("/dev/ttyUSB0", 9600)
    assert not s.is_connected()


@pytest.mark.parametrize("port, baud", [(123, 9600), ("/dev/ttyS0", "9600")])
def test_connect_invalid_params(port, baud):
    """connect should reject non-string ports and non-integer baud rates."""
    s = MPT200PressureSensor(log=False)
    with patch.object(mpt200.serial, "Serial") as mock_serial:
        s.connect(port, baud)
    mock_serial.assert_not_called()
    assert not s.is_connected()


def test_connect_unsupported_type():
    """connect should refuse non-serial connection types."""
    s = MPT200PressureSensor(log=False)
    with patch.object(mpt200.serial, "Serial") as mock_serial:
        s.connect("/dev/ttyS0", 9600, con_type="tcp")
    mock_serial.assert_not_called()
    assert not s.is_connected()


def test_disconnect_closes_port(sensor):
    """disconnect should close the serial port and mark disconnected."""
    port = sensor.serial
    sensor.disconnect()
    port.close.assert_called_once()
    assert not sensor.is_connected()


def test_disconnect_when_not_connected():
    """disconnect should be a no-op when already disconnected."""
    s = make_sensor(connected=False)
    s.disconnect()
    s.serial.close.assert_not_called()


def test_disconnect_serial_exception(sensor):
    """disconnect should remain connected if closing the port fails."""
    sensor.serial.close.side_effect = serial.SerialException("boom")
    sensor.disconnect()
    assert sensor.is_connected()


# ---------------------------------------------------------------------------
# _send_command
# ---------------------------------------------------------------------------

def test_send_command_formats_status_request(sensor):
    """_send_command should write a correctly formatted status request with checksum."""
    assert sensor._send_command("pressure_value") is True

    expected = "0010074002=?"
    expected += checksum(expected) + "\r"
    sensor.serial.write.assert_called_once_with(expected.encode())
    assert sensor.last_command_num == 740


def test_send_command_uses_address():
    """_send_command should embed the configured gauge address."""
    s = make_sensor(address=12)
    s._send_command("serial_number")
    sent = s.serial.write.call_args[0][0].decode()
    assert sent.startswith("01200355")


@pytest.mark.parametrize("name, num", list(MPT200PressureSensor.status_requests.items()))
def test_send_command_all_status_requests(sensor, name, num):
    """Every status request should produce a well-formed frame."""
    assert sensor._send_command(name)
    sent = sensor.serial.write.call_args[0][0].decode()
    assert sent == f"00100{num:03d}02=?" + checksum(f"00100{num:03d}02=?") + "\r"
    assert sensor.last_command_num == num


def test_send_command_formats_control_command(sensor):
    """_send_command should write a correctly formatted control command."""
    assert sensor._send_command("set_on_off", "1") is True
    expected = "0011004101" + "1"
    expected += checksum(expected) + "\r"
    sensor.serial.write.assert_called_once_with(expected.encode())
    assert sensor.last_command_num == 41


def test_send_command_control_without_data(sensor):
    """Control commands with data_str=None should not be sent."""
    assert sensor._send_command("set_on_off", None) is False
    sensor.serial.write.assert_not_called()


def test_send_command_invalid(sensor):
    """Unknown commands should not be sent."""
    assert sensor._send_command("bogus") is False
    sensor.serial.write.assert_not_called()


def test_send_command_write_returns_zero(sensor):
    """_send_command should return False if nothing was written."""
    sensor.serial.write.return_value = 0
    assert sensor._send_command("pressure_value") is False


# ---------------------------------------------------------------------------
# _read_reply
# ---------------------------------------------------------------------------

def test_read_reply_valid(sensor):
    """_read_reply should extract the data field from a valid frame."""
    sensor.last_command_num = 740
    queue_reply(sensor, 740, "123423")
    assert sensor._read_reply() == "123423"


def test_read_reply_too_short(sensor):
    """_read_reply should reject short replies."""
    sensor.serial.read.side_effect = [b"1", b"2", b"3", b""]
    assert sensor._read_reply() is None


def test_read_reply_not_terminated(sensor):
    """_read_reply should reject frames without a trailing CR."""
    sensor.last_command_num = 740
    frame = build_frame(1, 740, "123423")[:-1]
    sensor.serial.read.side_effect = as_reads(frame) + [b""]
    assert sensor._read_reply() is None


def test_read_reply_bad_checksum(sensor):
    """_read_reply should reject frames with an invalid checksum."""
    sensor.last_command_num = 740
    frame = build_frame(1, 740, "123423")
    bad = frame[:-4] + f"{(int(frame[-4:-1]) + 1) % 256:03d}\r"
    sensor.serial.read.side_effect = as_reads(bad)
    assert sensor._read_reply() is None


def test_read_reply_wrong_address(sensor):
    """_read_reply should reject replies from a different address."""
    sensor.last_command_num = 740
    queue_reply(sensor, 740, "123423", address=2)
    assert sensor._read_reply() is None


def test_read_reply_wrong_param(sensor):
    """_read_reply should reject replies for a different parameter."""
    sensor.last_command_num = 740
    queue_reply(sensor, 741, "000000")
    assert sensor._read_reply() is None


def test_read_reply_skips_invalid_chars(sensor):
    """_read_reply should drop non-ASCII bytes and still parse the frame."""
    sensor.last_command_num = 740
    reads = as_reads(build_frame(1, 740, "123423"))
    reads.insert(3, b"\xff")
    sensor.serial.read.side_effect = reads
    assert sensor._read_reply() == "123423"


@pytest.mark.parametrize("code", ["NO_DEF", "_RANGE", "_LOGIC"])
def test_read_reply_device_errors_return_none(sensor, code):
    """Device error strings should be logged and treated as no data."""
    sensor.last_command_num = 740
    queue_reply(sensor, 740, code)
    assert sensor._read_reply() is None


@pytest.mark.parametrize("code", ["NO_DEF", "_RANGE", "_LOGIC"])
def test_device_errors_propagate_to_getters(sensor, code):
    """Public getters should return None when the gauge reports an error."""
    queue_reply(sensor, 349, code)
    assert sensor.read_device_name() is None


def test_read_reply_stops_at_cr(sensor):
    """_read_reply should stop reading at the CR terminator."""
    sensor.last_command_num = 740
    frame = build_frame(1, 740, "123423")
    sensor.serial.read.side_effect = as_reads(frame) + [b"X"]
    assert sensor._read_reply() == "123423"
    assert sensor.serial.read.call_count == len(frame)


# ---------------------------------------------------------------------------
# on/off
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("turn_on, data", [(True, "1"), (False, "0")])
def test_set_sensor_onoff(sensor, turn_on, data):
    """set_sensor_onoff should send 1 for on and 0 for off."""
    assert sensor.set_sensor_onoff(turn_on) is True
    sent = sensor.serial.write.call_args[0][0].decode()
    assert sent.startswith("0011004101" + data)


@pytest.mark.parametrize("turn_on", [True, False])
def test_set_sensor_onoff_send_fails(sensor, turn_on):
    """set_sensor_onoff should return False when the write fails."""
    sensor.serial.write.return_value = 0
    assert sensor.set_sensor_onoff(turn_on) is False


@pytest.mark.parametrize("data, expected", [("1", True), ("0", False), ("2", None),
                                            ("abc", None)])
def test_get_sensor_onoff(sensor, data, expected):
    """get_sensor_onoff should decode on/off and reject bad values."""
    queue_reply(sensor, 41, data)
    assert sensor.get_sensor_onoff() is expected


def test_get_sensor_onoff_no_reply(sensor):
    """get_sensor_onoff should return None when there is no reply."""
    sensor.serial.read.return_value = b""
    assert sensor.get_sensor_onoff() is None


def test_get_sensor_onoff_send_fails(sensor):
    """get_sensor_onoff should return None when the write fails."""
    sensor.serial.write.return_value = 0
    assert sensor.get_sensor_onoff() is None
    sensor.serial.read.assert_not_called()


# ---------------------------------------------------------------------------
# switching ranges
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("stype", [0, 1])
def test_set_switching_ranges(sensor, stype):
    """set_switching_ranges should send a 3-digit value."""
    assert sensor.set_switching_ranges(stype) is True
    sent = sensor.serial.write.call_args[0][0].decode()
    assert sent.startswith(f"0011004903{stype:03d}")


@pytest.mark.parametrize("stype", [-1, 2])
def test_set_switching_ranges_invalid(sensor, stype):
    """set_switching_ranges should reject values other than 0 or 1."""
    assert sensor.set_switching_ranges(stype) is False
    sensor.serial.write.assert_not_called()


def test_set_switching_ranges_send_fails(sensor):
    """set_switching_ranges should return False when the write fails."""
    sensor.serial.write.return_value = 0
    assert sensor.set_switching_ranges(1) is False


@pytest.mark.parametrize("data, expected", [("000", 0), ("001", 1), ("005", 5),
                                            ("xyz", None)])
def test_get_switching_ranges(sensor, data, expected):
    """get_switching_ranges should return the integer value (or None if unparsable)."""
    queue_reply(sensor, 49, data)
    assert sensor.get_switching_ranges() == expected


def test_get_switching_ranges_no_reply(sensor):
    """get_switching_ranges should return None when there is no reply."""
    sensor.serial.read.return_value = b""
    assert sensor.get_switching_ranges() is None


def test_get_switching_ranges_send_fails(sensor):
    """get_switching_ranges should return None when the write fails."""
    sensor.serial.write.return_value = 0
    assert sensor.get_switching_ranges() is None


# ---------------------------------------------------------------------------
# errors
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("data, expected", [("000000", ErrorCode.NO_ERROR),
                                            ("Err001", ErrorCode.DEFECTIVE_SENSOR),
                                            ("Err002", ErrorCode.DEFECTIVE_MEMORY)])
def test_read_current_error(sensor, data, expected):
    """read_current_error should map device codes to ErrorCode."""
    queue_reply(sensor, 303, data)
    assert sensor.read_current_error() is expected
    assert sensor.last_error_code is expected


def test_read_current_error_unknown(sensor):
    """read_current_error should return None for unknown codes."""
    queue_reply(sensor, 303, "Err999")
    assert sensor.read_current_error() is None


def test_read_current_error_no_reply(sensor):
    """read_current_error should return None when there is no reply."""
    sensor.serial.read.return_value = b""
    assert sensor.read_current_error() is None


def test_read_current_error_send_fails(sensor):
    """read_current_error should return None when the write fails."""
    sensor.serial.write.return_value = 0
    assert sensor.read_current_error() is None


# ---------------------------------------------------------------------------
# device info
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("method, param", [("read_firmware_version", 312),
                                           ("read_hardware_version", 354)])
def test_read_versions(sensor, method, param):
    """Version reads should return a (major, minor, sub) tuple."""
    queue_reply(sensor, param, "010203")
    assert getattr(sensor, method)() == (1, 2, 3)


@pytest.mark.parametrize("method", ["read_firmware_version", "read_hardware_version"])
def test_read_versions_no_reply(sensor, method):
    """Version reads should return None when there is no reply."""
    sensor.serial.read.return_value = b""
    assert getattr(sensor, method)() is None


@pytest.mark.parametrize("method", ["read_firmware_version", "read_hardware_version"])
def test_read_versions_send_fails(sensor, method):
    """Version reads should return None when the write fails."""
    sensor.serial.write.return_value = 0
    assert getattr(sensor, method)() is None


@pytest.mark.parametrize("method, param, data", [("read_device_name", 349, "MPT200"),
                                                 ("read_serial_number", 355, "123456"),
                                                 ("read_order_number", 388, "PT R40")])
def test_read_string_values(sensor, method, param, data):
    """String-valued reads should return the raw data field."""
    queue_reply(sensor, param, data)
    assert getattr(sensor, method)() == data


@pytest.mark.parametrize("method", ["read_device_name", "read_serial_number",
                                    "read_order_number"])
def test_read_string_values_no_reply(sensor, method):
    """String-valued reads should return None when there is no reply."""
    sensor.serial.read.return_value = b""
    assert getattr(sensor, method)() is None


@pytest.mark.parametrize("method", ["read_device_name", "read_serial_number",
                                    "read_order_number"])
def test_read_string_values_send_fails(sensor, method):
    """String-valued reads should return None when the write fails."""
    sensor.serial.write.return_value = 0
    assert getattr(sensor, method)() is None


# ---------------------------------------------------------------------------
# pressure switch points
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("point, param", [(1, 730), (2, 732)])
def test_set_pressure_switch_point(sensor, point, param):
    """set_pressure_switch_point should encode the value as mantissa+exponent."""
    assert sensor.set_pressure_switch_point(point, 100.0) is True
    sent = sensor.serial.write.call_args[0][0].decode()
    assert sent.startswith(f"00110{param}06100022")


@pytest.mark.parametrize("point", [0, 3])
def test_set_pressure_switch_point_invalid(sensor, point):
    """set_pressure_switch_point should reject points other than 1 or 2."""
    assert sensor.set_pressure_switch_point(point, 100.0) is False
    sensor.serial.write.assert_not_called()


def test_set_pressure_switch_point_send_fails(sensor):
    """set_pressure_switch_point should return False when the write fails."""
    sensor.serial.write.return_value = 0
    assert sensor.set_pressure_switch_point(1, 100.0) is False


@pytest.mark.parametrize("point, param", [(1, 730), (2, 732)])
def test_get_pressure_switch_point(sensor, point, param):
    """get_pressure_switch_point should decode the mantissa/exponent value."""
    queue_reply(sensor, param, "250017")
    assert sensor.get_pressure_switch_point(point) == pytest.approx(2.5e-3)


@pytest.mark.parametrize("point", [0, 3])
def test_get_pressure_switch_point_invalid(sensor, point):
    """get_pressure_switch_point should reject points other than 1 or 2."""
    assert sensor.get_pressure_switch_point(point) is None
    sensor.serial.write.assert_not_called()


def test_get_pressure_switch_point_bad_data(sensor):
    """get_pressure_switch_point should return None for unparsable data."""
    queue_reply(sensor, 730, "abcdef")
    assert sensor.get_pressure_switch_point(1) is None


def test_get_pressure_switch_point_no_reply(sensor):
    """get_pressure_switch_point should return None when there is no reply."""
    sensor.serial.read.return_value = b""
    assert sensor.get_pressure_switch_point(1) is None


def test_get_pressure_switch_point_send_fails(sensor):
    """get_pressure_switch_point should return None when the write fails."""
    sensor.serial.write.return_value = 0
    assert sensor.get_pressure_switch_point(2) is None


# ---------------------------------------------------------------------------
# pressure adjustment point
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("data, expected", [("000", 0), ("001", 1), ("abc", None)])
def test_read_pressure_adjustment_point(sensor, data, expected):
    """read_pressure_adjustment_point should return an int (or None if unparsable)."""
    queue_reply(sensor, 741, data)
    assert sensor.read_pressure_adjustment_point() == expected


def test_read_pressure_adjustment_point_no_reply(sensor):
    """read_pressure_adjustment_point should return None when there is no reply."""
    sensor.serial.read.return_value = b""
    assert sensor.read_pressure_adjustment_point() is None


def test_read_pressure_adjustment_point_send_fails(sensor):
    """read_pressure_adjustment_point should return None when the write fails."""
    sensor.serial.write.return_value = 0
    assert sensor.read_pressure_adjustment_point() is None


# ---------------------------------------------------------------------------
# pressure
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("data, expected", [("123423", 1234.0),
                                            ("100023", 1000.0),
                                            ("500014", 5.0e-6),
                                            ("100020", 1.0)])
def test_read_pressure(sensor, data, expected):
    """read_pressure should convert a valid gauge reply into hPa."""
    queue_reply(sensor, 740, data)
    assert sensor.read_pressure() == pytest.approx(expected)


def test_read_pressure_returns_none_on_short_reply(sensor):
    """read_pressure should return None when the gauge reply is too short to be valid."""
    sensor.serial.read.side_effect = [b"1", b"2", b"3", b""]
    assert sensor.read_pressure() is None


def test_read_pressure_send_fails(sensor):
    """read_pressure should return None when the write fails."""
    sensor.serial.write.return_value = 0
    assert sensor.read_pressure() is None


def test_pressure_switch_point_round_trip(sensor):
    """A value encoded by set_pressure_switch_point should decode back to itself."""
    sensor.set_pressure_switch_point(1, 100.0)
    sent = sensor.serial.write.call_args[0][0].decode()
    data = sent[10:-4]
    queue_reply(sensor, 730, data)
    assert sensor.get_pressure_switch_point(1) == pytest.approx(100.0)


# ---------------------------------------------------------------------------
# correction factors
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("gtype, param", [("pirani", 742), ("Pirani", 742),
                                          ("cold_cathode", 743), ("COLD_CATHODE", 743)])
def test_read_pressure_correction_factor(sensor, gtype, param):
    """read_pressure_correction_factor should return the value scaled by 0.01."""
    queue_reply(sensor, param, "000150")
    assert sensor.read_pressure_correction_factor(gtype) == pytest.approx(1.5)


def test_read_pressure_correction_factor_invalid_type(sensor):
    """read_pressure_correction_factor should reject unknown gauge types."""
    assert sensor.read_pressure_correction_factor("ion") is None
    sensor.serial.write.assert_not_called()


def test_read_pressure_correction_factor_bad_data(sensor):
    """read_pressure_correction_factor should return None for unparsable data."""
    queue_reply(sensor, 742, "abcdef")
    assert sensor.read_pressure_correction_factor("pirani") is None


def test_read_pressure_correction_factor_no_reply(sensor):
    """read_pressure_correction_factor should return None when there is no reply."""
    sensor.serial.read.return_value = b""
    assert sensor.read_pressure_correction_factor("pirani") is None


# ---------------------------------------------------------------------------
# get_atomic_value / initialize
# ---------------------------------------------------------------------------

def test_get_atomic_value_pressure(sensor):
    """get_atomic_value('pressure') should read the pressure."""
    queue_reply(sensor, 740, "123423")
    assert sensor.get_atomic_value("pressure") == pytest.approx(1234.0)


def test_get_atomic_value_unknown_item(sensor):
    """get_atomic_value should return None for unknown items."""
    assert sensor.get_atomic_value("temperature") is None
    sensor.serial.write.assert_not_called()


def test_get_atomic_value_not_connected():
    """get_atomic_value should return None when not connected."""
    s = make_sensor(connected=False)
    assert s.get_atomic_value("pressure") is None
    s.serial.write.assert_not_called()


def test_initialize(sensor):
    """initialize should read the firmware version and mark initialized."""
    queue_reply(sensor, 312, "010203")
    assert sensor.initialize() is True
    assert sensor.software_version == (1, 2, 3)
    assert sensor.is_initialized()


def test_initialize_not_connected():
    """initialize should fail when not connected."""
    s = make_sensor(connected=False)
    assert s.initialize() is False
    assert not s.is_initialized()


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

@pytest.fixture
def cli_sensor():
    """Patch the CLI's sensor class with a mock and return the mock instance."""
    with patch.object(mpt200, "MPT200PressureSensor") as cls:
        inst = cls.return_value
        inst.is_connected.return_value = True
        yield inst


def run_cli(*argv):
    """Run the CLI main() with the given arguments."""
    with patch.object(sys, "argv", ["pfeiffer", *argv]):
        mpt200.main()


def test_cli_no_args_prints_help(capsys):
    """Running with no arguments should print help and exit 0."""
    with pytest.raises(SystemExit) as exc:
        run_cli()
    assert exc.value.code == 0
    assert "Pfeiffer MPT 200 CLI" in capsys.readouterr().out


def test_cli_get_pressure(cli_sensor, capsys):
    """'get pressure' should print the pressure in hPa and mTorr."""
    cli_sensor.get_atomic_value.return_value = 1.0
    run_cli("get", "pressure", "--port", "/dev/ttyUSB1", "--baud", "19200")
    cli_sensor.connect.assert_called_once_with("/dev/ttyUSB1", 19200)
    out = capsys.readouterr().out
    assert "Pressure: 1.0 hPa, 750.062 mTorr" in out
    cli_sensor.disconnect.assert_called_once()


def test_cli_get_pressure_none(cli_sensor, capsys):
    """'get pressure' should report a null value."""
    cli_sensor.get_atomic_value.return_value = None
    run_cli("get", "pressure")
    assert "returned a null value" in capsys.readouterr().out


def test_cli_get_error(cli_sensor, capsys):
    """'get error' should print the current error code."""
    cli_sensor.read_current_error.return_value = ErrorCode.NO_ERROR
    run_cli("get", "error")
    assert "Current error: ErrorCode.NO_ERROR" in capsys.readouterr().out


def test_cli_get_error_none(cli_sensor, capsys):
    """'get error' should report a null value."""
    cli_sensor.read_current_error.return_value = None
    run_cli("get", "error")
    assert "returned a null value" in capsys.readouterr().out


def test_cli_get_help(cli_sensor, capsys):  # pylint: disable=unused-argument
    """'get help' should list the available commands."""
    run_cli("get", "help")
    assert "Available commands" in capsys.readouterr().out


def test_cli_get_unknown(cli_sensor, capsys):  # pylint: disable=unused-argument
    """'get <unknown>' should report an unknown parameter."""
    run_cli("get", "temperature")
    assert "Unknown parameter" in capsys.readouterr().out


def test_cli_get_missing_param(cli_sensor, capsys):  # pylint: disable=unused-argument
    """'get' without a parameter should report an error."""
    run_cli("get")
    assert "'get' requires a parameter" in capsys.readouterr().out


@pytest.mark.parametrize("state, expected", [("on", True), ("off", False)])
def test_cli_set_on_off(cli_sensor, capsys, state, expected):
    """'set on/off' should call set_sensor_onoff."""
    cli_sensor.set_sensor_onoff.return_value = True
    run_cli("set", state)
    cli_sensor.set_sensor_onoff.assert_called_once_with(expected)
    assert f"Setting {state}: [True]" in capsys.readouterr().out


def test_cli_set_unknown(cli_sensor, capsys):
    """'set <unknown>' should report an unknown state."""
    run_cli("set", "maybe")
    cli_sensor.set_sensor_onoff.assert_not_called()
    assert "Unknown state" in capsys.readouterr().out


def test_cli_set_missing_param(cli_sensor, capsys):  # pylint: disable=unused-argument
    """'set' without a parameter should report an error."""
    run_cli("set")
    assert "'set' requires a state value" in capsys.readouterr().out


def test_cli_invalid_action(cli_sensor):  # pylint: disable=unused-argument
    """An invalid action should be rejected by argparse."""
    with pytest.raises(SystemExit) as exc:
        run_cli("reset")
    assert exc.value.code == 2


def test_cli_exception_is_reported(cli_sensor, capsys):
    """Exceptions during the command should be caught, reported, and disconnect called."""
    cli_sensor.get_atomic_value.side_effect = RuntimeError("kaboom")
    run_cli("get", "pressure")
    assert "Pfeiffer gauge error: kaboom" in capsys.readouterr().out
    cli_sensor.disconnect.assert_called_once()


def test_cli_no_disconnect_when_not_connected(cli_sensor):
    """The CLI should not disconnect if the connection was never made."""
    cli_sensor.is_connected.return_value = False
    run_cli("get", "help")
    cli_sensor.disconnect.assert_not_called()
