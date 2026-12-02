"""Unit tests for src/pfeiffer_vacuum_protocol.py"""
# pylint: disable=protected-access,redefined-outer-name
from unittest.mock import MagicMock

import pytest

from src import pfeiffer_vacuum_protocol as pvp


def checksum(text):
    """Pfeiffer protocol checksum: sum of ASCII values mod 256, as 3 digits."""
    return f"{sum(ord(c) for c in text) % 256:03d}"


def build_frame(address, param_num, data, action="10"):
    """Build a valid gauge reply frame (with checksum) for the given data."""
    body = f"{address:03d}{action}{param_num:03d}{len(data):02d}{data}"
    return body + checksum(body) + "\r"


def make_serial(frame=None, reads=None):
    """Create a mock serial object that returns the given frame byte by byte."""
    ser = MagicMock()
    if reads is None:
        reads = [c.encode() for c in frame]
    ser.read.side_effect = reads
    return ser


@pytest.fixture(autouse=True)
def reset_filter():
    """Ensure the global char filter is disabled before and after every test."""
    pvp.disable_valid_char_filter()
    yield
    pvp.disable_valid_char_filter()


# ---------------------------------------------------------------------------
# Framing
# ---------------------------------------------------------------------------

def test_send_data_request():
    """_send_data_request should write a status request with checksum."""
    ser = MagicMock()
    pvp._send_data_request(ser, 1, 740)
    expected = "0010074002=?"
    ser.write.assert_called_once_with((expected + checksum(expected) + "\r").encode())


def test_send_control_command():
    """_send_control_command should write a control frame and return write()'s result."""
    ser = MagicMock()
    ser.write.return_value = 17
    assert pvp._send_control_command(ser, 2, 741, "001") == 17
    expected = "00210741" + "03" + "001"
    ser.write.assert_called_once_with((expected + checksum(expected) + "\r").encode())


def test_read_gauge_response_valid():
    """_read_gauge_response should split a valid frame into its parts."""
    ser = make_serial(build_frame(1, 740, "123423"))
    assert pvp._read_gauge_response(ser) == (1, 1, 740, "123423")


def test_read_gauge_response_too_short():
    """Short replies should raise ValueError."""
    ser = make_serial(reads=[b"0", b"0", b""])
    with pytest.raises(ValueError, match="too short"):
        pvp._read_gauge_response(ser)


def test_read_gauge_response_not_terminated():
    """Replies without CR should raise ValueError."""
    frame = build_frame(1, 740, "123423")[:-1]
    ser = make_serial(reads=[c.encode() for c in frame] + [b""])
    with pytest.raises(ValueError, match="incorrectly terminated"):
        pvp._read_gauge_response(ser)


def test_read_gauge_response_bad_checksum():
    """Replies with a bad checksum should raise ValueError."""
    frame = build_frame(1, 740, "123423")
    bad = frame[:-4] + f"{(int(frame[-4:-1]) + 1) % 256:03d}\r"
    with pytest.raises(ValueError, match="checksum"):
        pvp._read_gauge_response(make_serial(bad))


@pytest.mark.parametrize("code, msg", [("NO_DEF", "undefined parameter"),
                                       ("_RANGE", "out of range"),
                                       ("_LOGIC", "logic access")])
def test_read_gauge_response_device_errors(code, msg):
    """Device error strings should raise ValueError."""
    with pytest.raises(ValueError, match=msg):
        pvp._read_gauge_response(make_serial(build_frame(1, 740, code)))


def test_read_gauge_response_invalid_char_raises():
    """Non-ASCII bytes should raise InvalidCharError when the filter is off."""
    reads = [c.encode() for c in build_frame(1, 740, "123423")]
    reads.insert(2, b"\xff")
    with pytest.raises(pvp.InvalidCharError):
        pvp._read_gauge_response(make_serial(reads=reads))


def test_read_gauge_response_invalid_char_filtered_globally():
    """With the global filter on, non-ASCII bytes should be ignored."""
    pvp.enable_valid_char_filter()
    reads = [c.encode() for c in build_frame(1, 740, "123423")]
    reads.insert(2, b"\xff")
    assert pvp._read_gauge_response(make_serial(reads=reads))[3] == "123423"


def test_read_gauge_response_invalid_char_filter_override():
    """An explicit valid_char_filter argument should override the global setting."""
    pvp.enable_valid_char_filter()
    reads = [c.encode() for c in build_frame(1, 740, "123423")]
    reads.insert(2, b"\xff")
    with pytest.raises(pvp.InvalidCharError):
        pvp._read_gauge_response(make_serial(reads=reads), valid_char_filter=False)


def test_enable_disable_filter():
    """enable/disable_valid_char_filter should toggle the module flag."""
    pvp.enable_valid_char_filter()
    assert pvp._filter_invalid_char is True
    pvp.disable_valid_char_filter()
    assert pvp._filter_invalid_char is False


# ---------------------------------------------------------------------------
# High-level reads
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("data, expected", [("000000", pvp.ErrorCode.NO_ERROR),
                                            ("Err001", pvp.ErrorCode.DEFECTIVE_TRANSMITTER),
                                            ("Err002", pvp.ErrorCode.DEFECTIVE_MEMORY)])
def test_read_error_code(data, expected):
    """read_error_code should map device codes to ErrorCode."""
    assert pvp.read_error_code(make_serial(build_frame(1, 303, data)), 1) is expected


def test_read_error_code_unknown():
    """read_error_code should raise on unknown codes."""
    with pytest.raises(ValueError, match="unexpected error code"):
        pvp.read_error_code(make_serial(build_frame(1, 303, "Err999")), 1)


def test_read_software_version():
    """read_software_version should return a (major, minor, sub) tuple."""
    assert pvp.read_software_version(make_serial(build_frame(1, 312, "010203")), 1) == (1, 2, 3)


@pytest.mark.parametrize("data, name", [("    A1", "CPT 100"), ("    A2", "RPT 100"),
                                        ("    A3", "PPT 100"), ("    A4", "HPT 100"),
                                        ("    A5", "MPT 100")])
def test_read_gauge_type(data, name):
    """read_gauge_type should map device codes to model names."""
    assert pvp.read_gauge_type(make_serial(build_frame(1, 349, data)), 1) == name


def test_read_gauge_type_unknown():
    """read_gauge_type should raise on unknown codes."""
    with pytest.raises(ValueError, match="unrecognized gauge type"):
        pvp.read_gauge_type(make_serial(build_frame(1, 349, "    Z9")), 1)


@pytest.mark.parametrize("data, expected", [("123423", 1234.0), ("500014", 5.0e-6)])
def test_read_pressure(data, expected):
    """read_pressure should decode the mantissa/exponent value in hPa."""
    assert pvp.read_pressure(make_serial(build_frame(1, 740, data)), 1) == pytest.approx(expected)


def test_read_correction_value():
    """read_correction_value should scale the value by 1/100."""
    assert pvp.read_correction_value(make_serial(build_frame(1, 742, "000150")), 1) \
        == pytest.approx(1.5)


@pytest.mark.parametrize("func, param, data", [
    (pvp.read_error_code, 303, "000000"),
    (pvp.read_software_version, 312, "010203"),
    (pvp.read_gauge_type, 349, "    A1"),
    (pvp.read_pressure, 740, "123423"),
    (pvp.read_correction_value, 742, "000100"),
])
@pytest.mark.parametrize("bad", ["address", "rw", "param"])
def test_reads_validate_response(func, param, data, bad):
    """All reads should reject replies with the wrong address, rw flag or parameter."""
    addr, action, pnum = 1, "10", param
    if bad == "address":
        addr = 2
    elif bad == "rw":
        action = "00"
    else:
        pnum = 999
    with pytest.raises(ValueError, match="invalid response"):
        func(make_serial(build_frame(addr, pnum, data, action=action)), 1)


# ---------------------------------------------------------------------------
# Writes
# ---------------------------------------------------------------------------

def test_write_pressure_setpoint():
    """write_pressure_setpoint should send the value and accept a matching echo."""
    ser = make_serial(build_frame(1, 741, "001"))
    pvp.write_pressure_setpoint(ser, 1, 1)
    sent = ser.write.call_args[0][0].decode()
    assert sent.startswith("0011074103001")


def test_write_pressure_setpoint_bad_ack():
    """write_pressure_setpoint should raise if the echo does not match."""
    with pytest.raises(ValueError, match="invalid acknowledgment"):
        pvp.write_pressure_setpoint(make_serial(build_frame(1, 741, "000")), 1, 1)


def test_write_pressure_setpoint_bad_response():
    """write_pressure_setpoint should raise on a reply for the wrong parameter."""
    with pytest.raises(ValueError, match="invalid response"):
        pvp.write_pressure_setpoint(make_serial(build_frame(1, 740, "001")), 1, 1)


def test_write_correction_value():
    """write_correction_value should send value*100 as 6 digits."""
    ser = make_serial(build_frame(1, 742, "000150"))
    pvp.write_correction_value(ser, 1, 1.5)
    sent = ser.write.call_args[0][0].decode()
    assert sent.startswith("0011074206000150")


def test_write_correction_value_bad_ack():
    """write_correction_value should raise if the echo does not match."""
    with pytest.raises(ValueError, match="invalid acknowledgment"):
        pvp.write_correction_value(make_serial(build_frame(1, 742, "000100")), 1, 1.5)


def test_write_correction_value_bad_response():
    """write_correction_value should raise on a reply from the wrong address."""
    with pytest.raises(ValueError, match="invalid response"):
        pvp.write_correction_value(make_serial(build_frame(2, 742, "000150")), 1, 1.5)
