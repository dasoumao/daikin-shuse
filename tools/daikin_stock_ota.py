#!/usr/bin/env python3
"""Upload an ESP32 application through the Daikin SensorKit2 TCP OTA service.

Python 3 standard library only. Tested stock: SV.02.00.01.15, BRY88AB151K.
"""
import argparse
import hashlib
from pathlib import Path
import re
import socket
import struct
import time


def receive(sock, count):
    data = bytearray()
    while len(data) < count:
        part = sock.recv(count - len(data))
        if not part:
            raise RuntimeError('Device closed the connection before the full reply')
        data.extend(part)
    return bytes(data)


def exchange(sock, message, expected):
    sock.sendall(message)
    reply = receive(sock, len(expected))
    if reply != expected:
        raise RuntimeError(f'Unexpected response to {message!r}: {reply!r}')
    print(f'{message.decode()} -> {reply.decode()}', flush=True)


def open_ota_socket(host, port=8555, bind_ip=None, timeout=10):
    source_addr = (bind_ip, 0) if bind_ip else None
    sock = socket.create_connection((host, port), timeout=timeout, source_address=source_addr)
    sock.settimeout(20)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    return sock


def upload_stream(sock, image):
    acknowledged = 0
    last_percent = -10
    for offset in range(0, len(image), 1024):
        chunk = image[offset:offset + 1024]
        if chunk == b'End':
            raise RuntimeError('A three-byte End data block cannot be sent by this protocol')
        sock.sendall(chunk)
        block_ack = 0
        while block_ack < len(chunk):
            length, = struct.unpack('<I', receive(sock, 4))
            if not 0 < length <= len(chunk) - block_ack:
                raise RuntimeError(f'Invalid ACK {length} at offset {offset}')
            block_ack += length
        acknowledged += block_ack
        percent = acknowledged * 100 // len(image)
        if percent >= last_percent + 10 or acknowledged == len(image):
            print(f'ACK {acknowledged}/{len(image)} ({percent}%)', flush=True)
            last_percent = percent
    total = sum(image) & 0xffffffff
    while total > 255:
        total = (total & 255) + (total >> 8)
    checksum = (~total) & 255
    sock.sendall(b'End')
    # There is no End ACK. Keep the checksum out of the End TCP read.
    time.sleep(3)
    sock.sendall(bytes([checksum]))
    reply = receive(sock, 2)
    print(f'Final response: {reply!r}', flush=True)
    if reply != b'OK':
        raise RuntimeError('OTA was rejected; do not assume the new image booted')
    print('Transfer accepted. Verify the device version after reboot.', flush=True)


def upload(sock, image, version):
    exchange(sock, b'Kit2 Version Up', b'Okey')
    exchange(sock, version.encode('ascii'), b'ToDo')
    upload_stream(sock, image)


def version_range(first, last):
    pattern = r'SV\.\d{2}\.\d{2}\.\d{2}\.\d{2}'
    if not all(re.fullmatch(pattern, value) for value in (first, last)):
        raise ValueError('Version labels must have the form SV.02.00.01.16')
    prefix, start = first.rsplit('.', 1)
    other, end = last.rsplit('.', 1)
    if prefix != other or int(start) > int(end):
        raise ValueError('Use an ascending range with the same SV.xx.xx.xx prefix')
    return [f'{prefix}.{number:02}' for number in range(int(start), int(end) + 1)]


def probe(sock, version):
    """Only send the two handshake headers. Explicit No (+ EOF/RST/timeout) is rejection."""
    exchange(sock, b'Kit2 Version Up', b'Okey')
    sock.sendall(version.encode('ascii'))
    reply = bytearray()
    while len(reply) < 4:
        if reply == b'No':
            sock.settimeout(1.0)
        try:
            part = sock.recv(4 - len(reply))
        except ConnectionResetError:
            if reply == b'No':
                return False, bytes(reply), 'RST'
            raise
        except (TimeoutError, socket.timeout):
            if reply == b'No':
                return False, bytes(reply), 'timeout'
            raise
        if not part:
            if reply == b'No':
                return False, bytes(reply), 'EOF'
            raise RuntimeError(f'Incomplete version reply: {bytes(reply)!r} / EOF')
        reply.extend(part)
        if reply == b'ToDo':
            return True, bytes(reply), 'complete'
        if not any(value.startswith(reply) for value in (b'No', b'ToDo')):
            raise RuntimeError(f'Unexpected version reply: {bytes(reply)!r}')
    raise RuntimeError(f'Unexpected version reply: {bytes(reply)!r}')


def net_error_hint(error, host, port):
    msg = str(error).lower()
    if '10060' in msg or 'timed out' in msg or 'timeout' in msg:
        return (f'（连接 {host}:{port} 超时：请检查是否已连上 daikin! 热点、'
                '暂时断开网线/家庭 Wi-Fi，并关闭 Clash/VPN 的 TUN 虚拟网卡模式）')
    if '10061' in msg or 'refused' in msg:
        return (f'（目标 {host}:{port} 拒绝连接：设备未处于原厂 OTA 状态或已被占用，'
                '请按 RESET 孔 3次×3秒 重新进入后再试）')
    return ''


def probe_attempt(host, port, bind_ip, version, keep_on_accept):
    last_err = None
    for attempt in range(3):
        if attempt:
            delay = 0.5 if attempt == 1 else 1.5
            print(f'  重试第 {attempt} 次（等待 {delay}s）...', flush=True)
            time.sleep(delay)
        sock = None
        keep_open = False
        try:
            sock = open_ota_socket(host, port, bind_ip)
            ok, reply, ending = probe(sock, version)
            keep_open = ok and keep_on_accept
            return ok, reply, ending, (sock if keep_open else None)
        except (OSError, RuntimeError) as error:
            last_err = error
            print(f'  通信尝试失败：{error}{net_error_hint(error, host, port)}', flush=True)
        finally:
            if sock is not None and not keep_open:
                sock.close()
    raise last_err


def probe_versions(host, versions, port=8555, bind_ip=None, image=None):
    mode = '自动探测并在收到 ToDo 后立即同连接刷写' if image is not None else '只握手，不发送固件；不会切换 Wi-Fi'
    print(f'大金原厂版本标签探测（{mode}）。', flush=True)
    print(f'范围：{versions[0]}～{versions[-1]}；目标 {host}:{port}'
          + (f' (源地址 {bind_ip})' if bind_ip else '') + '。', flush=True)
    rejected, accepted, failure, accepted_sock = None, None, None, None
    try:
        for index, version in enumerate(versions):
            if index:
                time.sleep(0.5)
            print(f'测试 {version} ...', flush=True)
            try:
                ok, reply, ending, accepted_sock = probe_attempt(
                    host, port, bind_ip, version, image is not None)
            except (OSError, RuntimeError) as error:
                failure = error
                print(f'  通信异常，已停止：{error}{net_error_hint(error, host, port)}', flush=True)
                break
            print(f'  {"accepted" if ok else "rejected"}：{reply!r} / {ending}', flush=True)
            if ok:
                accepted = version
                break
            rejected = version
    finally:
        print('观察结果：', flush=True)
        print(f'  最高明确拒绝标签：{rejected or "未观察到"}', flush=True)
        print(f'  首个接受标签：{accepted or "未观察到"}', flush=True)
        if image is None:
            print('固件数据发送量：0 字节；不会据此自动执行刷写。', flush=True)
    if failure:
        hint = net_error_hint(failure, host, port)
        raise RuntimeError(f'Version probe stopped on a communication error: {failure}{hint}') from failure
    if image is not None:
        if accepted_sock is None:
            raise RuntimeError('No version label was accepted by the device in the given range')
        try:
            print(f'已在 {accepted} 同一连接收到 ToDo，开始传输固件（切勿断电）...', flush=True)
            upload_stream(accepted_sock, image)
        finally:
            accepted_sock.close()


def validate_image(parser, image_path, expected_sha256, version=None):
    image = image_path.read_bytes()
    digest = hashlib.sha256(image).hexdigest()
    if not re.fullmatch(r'[0-9a-fA-F]{64}', expected_sha256) or digest != expected_sha256.lower():
        parser.error(f'SHA256 mismatch: actual {digest}')
    if not 24 <= len(image) <= 0x180000 or image[0] != 0xe9 or image[12:14] != b'\0\0':
        parser.error('Expected an ESP32 application image no larger than 1.5 MiB, not factory.bin')
    if version and not re.fullmatch(r'SV\.\d{2}\.\d{2}\.\d{2}\.\d{2}', version):
        parser.error('Version label must have the form SV.02.00.01.16')
    if image[-3:] == b'End' and len(image) % 1024 == 3:
        parser.error('Unsupported final three-byte End data block')
    print(f'Image: {len(image)} bytes; SHA256 {digest}', flush=True)
    return image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('image', type=Path, nargs='?')
    parser.add_argument('--sha256', help='Expected SHA256 from the publisher; required with image')
    parser.add_argument('--host', default='192.168.4.1')
    parser.add_argument('--port', type=int, default=8555)
    parser.add_argument('--bind', help='Optional local source IPv4 address (e.g. 192.168.4.2)')
    parser.add_argument('--version', help='Explicit stock protocol label higher than the installed version')
    parser.add_argument('--probe-versions', nargs=2, metavar=('FIRST', 'LAST'),
                        help='Probe an inclusive same-prefix range, handshake only; never uploads firmware')
    parser.add_argument('--auto-version', nargs=2, metavar=('FIRST', 'LAST'),
                        help='Probe versions and upload immediately on the accepted ToDo socket')
    parser.add_argument('--check-only', action='store_true', help='Validate file without network access')
    args = parser.parse_args()
    if args.probe_versions:
        if args.image or args.sha256 or args.version or args.check_only or args.auto_version:
            parser.error('--probe-versions cannot be combined with image, --sha256, --version, --auto-version or --check-only')
        try:
            versions = version_range(*args.probe_versions)
        except ValueError as error:
            parser.error(str(error))
        probe_versions(args.host, versions, port=args.port, bind_ip=args.bind)
        return
    if args.auto_version:
        if not args.image or not args.sha256 or args.version or args.check_only:
            parser.error('--auto-version requires image and --sha256, and cannot be combined with --version or --check-only')
        try:
            versions = version_range(*args.auto_version)
        except ValueError as error:
            parser.error(str(error))
        image = validate_image(parser, args.image, args.sha256)
        probe_versions(args.host, versions, port=args.port, bind_ip=args.bind, image=image)
        return
    if not args.image or not args.sha256:
        parser.error('Upload/check requires image and --sha256; use --probe-versions FIRST LAST for a handshake-only probe')
    if not args.check_only and not args.version:
        parser.error('Upload requires --version or --auto-version FIRST LAST')
    image = validate_image(parser, args.image, args.sha256, args.version)
    if args.check_only:
        return
    print(f'Target: {args.host}:{args.port}. Keep power connected throughout.', flush=True)
    try:
        with open_ota_socket(args.host, args.port, args.bind) as sock:
            upload(sock, image, args.version)
    except OSError as error:
        raise RuntimeError(f'{error}{net_error_hint(error, args.host, args.port)}') from error


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError) as error:
        raise SystemExit(f'ERROR: {error}')
