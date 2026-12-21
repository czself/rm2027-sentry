"""Decode a real MID-360 series status reply without opening a socket."""
from pathlib import Path
import struct
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import livox_temperature as temp


class TemperatureTest(unittest.TestCase):
    reply = bytes.fromhex(
        'aa004d009e9600000101010100000000000032c529a21f1e000300'
        '07800400b71400000e80020000001180200002000104' + '00' * 28)

    def test_live_status_reply(self):
        self.assertEqual(temp.decode(self.reply, 38558), {
            'core_temp_c': 53.03, 'raw': 5303,
            'diag_status': '0x0000', 'hms': ['0x04010002']})

    def test_unrelated_truncated_or_damaged_reply(self):
        for data, seq in ((self.reply, 1), (self.reply[:20], 38558),
                          (self.reply[:-1] + b'X', 38558)):
            with self.assertRaises(ValueError):
                temp.decode(data, seq)

    def test_only_read_internal_info(self):
        data = temp.request(55)
        self.assertEqual(struct.unpack_from('<HBB', data, 8), (0x0101, 0, 0))
        self.assertEqual(struct.unpack('<5H', data[24:]), (3, 0, 0x8007, 0x800e, 0x8011))

    def test_timeout_retry_is_bounded(self):
        with patch.object(temp, 'endpoints', return_value=('192.0.2.1', ('192.0.2.2', 56100))), \
                patch.object(temp.socket, 'socket') as make_socket, \
                patch.object(temp.time, 'monotonic_ns', return_value=38558):
            recv = make_socket.return_value.__enter__.return_value.recv
            recv.side_effect = [temp.socket.timeout(), self.reply]
            self.assertEqual(temp.query({})['raw'], 5303)
            self.assertEqual(recv.call_count, 2)
            recv.reset_mock()
            recv.side_effect = temp.socket.timeout()
            with self.assertRaises(temp.socket.timeout):
                temp.query({})
            self.assertEqual(recv.call_count, 3)

    def test_config_uses_sensor_port(self):
        cfg = {'Mid360s': {'lidar_net_info': {'cmd_data_port': 56100},
                           'host_net_info': [{'host_ip': '192.0.2.1', 'cmd_data_port': 56101}]},
               'lidar_configs': [{'ip': '192.0.2.2'}]}
        self.assertEqual(temp.endpoints(cfg), ('192.0.2.1', ('192.0.2.2', 56100)))
        cfg['lidar_configs'].append({'ip': '192.0.2.3'})
        with self.assertRaises(ValueError):
            temp.endpoints(cfg)


if __name__ == '__main__':
    unittest.main()
