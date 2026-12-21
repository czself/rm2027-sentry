#!/usr/bin/env python3
"""Read the configured MID-360 series core temperature, without taking over its ports.

Protocol: https://github.com/Livox-SDK/livox_wiki_en/blob/master/source/tutorials/new_product/mid360/livox_eth_protocol_mid360.md
"""
import argparse
import binascii
import ipaddress
import json
from pathlib import Path
import socket
import struct
import time


QUERY = 0x0101
CORE_TEMP = 0x8007
DIAGNOSTICS = 0x800E
HMS = 0x8011
KEYS = (CORE_TEMP, DIAGNOSTICS, HMS)
DEFAULT_CONFIG = (Path.home() / 'livox_ws/install/livox_ros_driver2/share'
                  / 'livox_ros_driver2/config/MID360s_config.json')


def endpoints(config):
    devices = config['lidar_configs']
    networks = [v for k, v in config.items() if k.lower().startswith('mid360')]
    if len(devices) != 1 or len(networks) != 1:
        raise ValueError('expected a single configured MID-360 series device')
    net = networks[0]
    hosts = net['host_net_info']
    if isinstance(hosts, list):
        if len(hosts) != 1:
            raise ValueError('expected one host interface')
        hosts = hosts[0]
    host = str(ipaddress.IPv4Address(hosts['host_ip']))
    lidar = str(ipaddress.IPv4Address(devices[0]['ip']))
    return host, (lidar, int(net['lidar_net_info']['cmd_data_port']))


def request(seq):
    # Only GetInternalInfo. Do not configure the device or stream destinations.
    body = struct.pack('<HH3H', len(KEYS), 0, *KEYS)
    head = struct.pack('<BBHIHBB6x', 0xaa, 0, 24 + len(body), seq, QUERY, 0, 0)
    return head + struct.pack('<HI', binascii.crc_hqx(head, 0xffff),
                              binascii.crc32(body)) + body


def decode(reply, seq):
    if len(reply) < 27:
        raise ValueError('truncated lidar response')
    head = struct.unpack_from('<BBHIHBB6xHI', reply)
    if head[:7] != (0xaa, 0, len(reply), seq, QUERY, 1, 1):
        raise ValueError('unexpected lidar reply header or sequence')
    if (head[7] != binascii.crc_hqx(reply[:18], 0xffff) or
            head[8] != binascii.crc32(reply[24:])):
        raise ValueError('invalid lidar response checksum')
    status, count = struct.unpack_from('<BH', reply, 24)
    if status:
        raise ValueError(f'GetInternalInfo failed with code {status}')
    offset, fields = 27, {}
    for _ in range(count):
        if offset + 4 > len(reply):
            raise ValueError('truncated lidar field header')
        key, size = struct.unpack_from('<HH', reply, offset)
        offset += 4
        if key in fields or offset + size > len(reply):
            raise ValueError('duplicate or truncated lidar field')
        fields[key] = reply[offset:offset + size]
        offset += size
    if offset != len(reply) or len(fields.get(CORE_TEMP, b'')) != 4:
        raise ValueError('missing or malformed core temperature')
    value, = struct.unpack('<i', fields[CORE_TEMP])
    output = {'core_temp_c': value / 100, 'raw': value}
    if DIAGNOSTICS in fields:
        output['diag_status'] = '0x%04X' % struct.unpack('<H', fields[DIAGNOSTICS])[0]
    if HMS in fields:
        output['hms'] = ['0x%08X' % code for code in struct.unpack('<8I', fields[HMS]) if code]
    return output


def query(config):
    host, peer = endpoints(config)
    # A missed UDP reply must not yield a stale reading. Each retry has its
    # own ephemeral port and sequence, and only timeouts are retried.
    for attempt in range(3):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.settimeout(1.0)
            sock.bind((host, 0))
            sock.connect(peer)
            seq = time.monotonic_ns() & 0xffff
            sock.send(request(seq))
            try:
                return {'lidar': peer[0], **decode(sock.recv(65535), seq)}
            except socket.timeout:
                if attempt == 2:
                    raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    parser.add_argument('--stream', action='store_true', help='write a JSON sample every two seconds')
    args = parser.parse_args()
    while True:
        start = time.monotonic()
        try:
            data = query(json.loads(args.config.read_text()))
        except (OSError, KeyError, TypeError, ValueError, struct.error) as exc:
            if not args.stream:
                raise SystemExit(f'Cannot read Livox temperature: {exc}') from exc
            data = {'error': str(exc)}
        print(json.dumps(data), flush=True)
        if not args.stream:
            return
        time.sleep(max(0.1, 2.0 - (time.monotonic() - start)))


if __name__ == '__main__':
    try:
        main()
    except (BrokenPipeError, KeyboardInterrupt):
        pass
