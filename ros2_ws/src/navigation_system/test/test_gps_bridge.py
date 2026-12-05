"""Input guards of gps_bridge_node.py: what reaches /gps/fix (and so rover_ekf) from bad NMEA input.

Needs a sourced ROS 2 environment with pyserial; skipped otherwise. The serial port is replaced with a fake.
"""
import os
import sys

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('serial')

from sensor_msgs.msg import NavSatStatus  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
import gps_bridge_node as gb  # noqa: E402


def sentence(body):
    checksum = 0
    for ch in body:
        checksum ^= ord(ch)
    return f'${body}*{checksum:02X}'


GOOD_GGA = sentence('GNGGA,123519,5127.600,N,11242.000,W,1,08,0.9,800.0,M,0.0,M,,')


class FakeSerial:
    def __init__(self):
        self.is_open = True
        self.pending = b''

    @property
    def in_waiting(self):
        return len(self.pending)

    def read(self, n):
        out, self.pending = self.pending[:n], self.pending[n:]
        return out

    def close(self):
        self.is_open = False


class RecordingPublisher:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


@pytest.fixture
def node():
    rclpy.init(args=['--ros-args', '-p', 'port:=/nonexistent/gps_test_port'])   # never opens a real receiver
    n = gb.GPSBridgeNode()
    n.ser = FakeSerial()
    n.fix_pub = RecordingPublisher()
    n.raw_nmea_pub = RecordingPublisher()
    yield n
    n.ser = None
    n.destroy_node()
    rclpy.shutdown()


def feed(n, text):
    n.ser.pending += text.encode('ascii')
    n.read_serial_data()


def test_position_fields_are_validated():
    lat, lon = gb.nmea_position('5127.600', 'N', '11242.000', 'W')
    assert lat == pytest.approx(51.46) and lon == pytest.approx(-112.70)
    assert gb.nmea_position('', 'N', '11242.000', 'W') is None          # empty while the receiver has no position
    assert gb.nmea_position('5127.600', '', '11242.000', 'W') is None   # no hemisphere: the sign is unknown
    assert gb.nmea_position('5167.600', 'N', '11242.000', 'W') is None  # 67 minutes
    assert gb.nmea_position('9127.600', 'N', '11242.000', 'W') is None  # latitude 91
    assert gb.nmea_position('nan', 'N', '11242.000', 'W') is None
    assert gb.nmea_position('0000.000', 'N', '00000.000', 'E') is None  # (0, 0)


def test_gga_with_fix_flag_but_empty_coordinates_is_no_fix(node):
    feed(node, sentence('GNGGA,123519,,,,,1,08,0.9,800.0,M,0.0,M,,') + '\r\n')
    assert len(node.fix_pub.msgs) == 1
    assert node.fix_pub.msgs[0].status.status == NavSatStatus.STATUS_NO_FIX


def test_valid_gga_is_published_as_a_fix(node):
    feed(node, GOOD_GGA + '\r\n')
    fix = node.fix_pub.msgs[-1]
    assert fix.status.status == NavSatStatus.STATUS_FIX
    assert fix.latitude == pytest.approx(51.46) and fix.longitude == pytest.approx(-112.70)


def test_rmc_with_empty_coordinates_publishes_nothing(node):
    feed(node, sentence('GNRMC,123519,A,,,,,0.0,0.0,011226,,,A') + '\r\n')
    assert node.fix_pub.msgs == []


def test_buffer_is_capped_and_a_sentence_after_noise_still_parses(node):
    feed(node, 'x' * 20000)                        # no newline at all, e.g. the wrong baud rate
    assert len(node.buffer) <= gb.MAX_BUFFER_CHARS
    feed(node, GOOD_GGA + '\r\n')                  # same line as the noise
    assert node.fix_pub.msgs[-1].status.status == NavSatStatus.STATUS_FIX
