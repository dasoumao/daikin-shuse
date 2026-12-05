#!/usr/bin/env python3
"""Upload an ESP32 application through the Daikin SensorKit2 TCP OTA service.

Python 3 standard library only. Tested stock: SV.02.00.01.15, BRY88AB151K.
"""
import argparse
import errno
import hashlib
from pathlib import Path
import re
import socket
import struct
import time

DEFAULT_SCAN_RANGE = ('SV.02.00.01.00', 'SV.02.00.09.99')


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
    try:
        sock = socket.create_connection((host, port), timeout=timeout, source_address=source_addr)
    except OSError as error:
        if bind_ip and error.errno == errno.EADDRNOTAVAIL:
            sock = socket.create_connection((host, port), timeout=timeout)
        else:
            raise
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
    print('Transfer accepted (OK). Keep power connected!', flush=True)
    print('注意：原厂校验写盘与重启切换约需 1~3 分钟，请耐心等待至 daikin!XXXX 热点自动消失。', flush=True)


def upload(sock, image, version):
    exchange(sock, b'Kit2 Version Up', b'Okey')
    exchange(sock, version.encode('ascii'), b'ToDo')
    upload_stream(sock, image)


def version_range(first, last):
    pattern = r'SV\.(\d{2})\.(\d{2})\.(\d{2})\.(\d{2})'
    m1 = re.fullmatch(pattern, first)
    m2 = re.fullmatch(pattern, last)
    if not m1 or not m2:
        raise ValueError('Version labels must have the form SV.02.00.01.16')
    def to_num(m):
        a, b, c, d = (int(x) for x in m.groups())
        return ((a * 100 + b) * 100 + c) * 100 + d
    start, end = to_num(m1), to_num(m2)
    if start > end:
        raise ValueError('Use an ascending version range')
    if end - start + 1 > 10000:
        raise ValueError('Version range exceeds 10000 labels')
    out = []
    for val in range(start, end + 1):
        v, d = divmod(val, 100)
        v, c = divmod(v, 100)
        a, b = divmod(v, 100)
        out.append(f'SV.{a:02d}.{b:02d}.{c:02d}.{d:02d}')
    return out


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


def wait_ota_port(host, port, bind_ip, max_wait_s):
    print(f'正在等待 {host}:{port} 原厂 OTA 服务就绪（最长 {max_wait_s} 秒）...', flush=True)
    print('提示：未刷机前 daikin!XXXX 热点始终可见；请先按计时做 3 次 RESET 按压（按 2~5 秒、松 ~1 秒），就绪后自动开刷：', flush=True)
    start = time.monotonic()
    deadline = start + max_wait_s
    next_log = 0
    last_err = None
    while True:
        try:
            sock = open_ota_socket(host, port, bind_ip, timeout=2)
            elapsed = int(time.monotonic() - start)
            print(f'  [{elapsed // 60:02d}:{elapsed % 60:02d}] 已连上 {host}:{port}！原厂 OTA 已就绪，立即握手...', flush=True)
            return sock
        except OSError as error:
            last_err = error
            now = time.monotonic()
            if now >= deadline:
                break
            elapsed = int(now - start)
            if elapsed >= next_log:
                print(f'  [{elapsed // 60:02d}:{elapsed % 60:02d} / {max_wait_s}s] {host}:{port} 暂未开启，继续等待（可重按 3 次×3 秒）...', flush=True)
                next_log = elapsed + 3
            time.sleep(min(1.5, max(0.1, deadline - now)))
    raise RuntimeError(f'Timed out waiting {max_wait_s}s for {host}:{port}: {last_err}{net_error_hint(last_err, host, port)}')


def probe_attempt(host, port, bind_ip, version, keep_on_accept, initial_sock=None):
    last_err = None
    for attempt in range(3):
        if attempt:
            delay = 0.5 if attempt == 1 else 1.5
            print(f'  重试第 {attempt} 次（等待 {delay}s）...', flush=True)
            time.sleep(delay)
        sock = initial_sock if (attempt == 0 and initial_sock is not None) else None
        initial_sock = None
        keep_open = False
        try:
            if sock is None:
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


def probe_versions(host, versions, port=8555, bind_ip=None, image=None, wait_ota=0, interval=0.2):
    pending_sock = wait_ota_port(host, port, bind_ip, wait_ota) if wait_ota > 0 else None
    mode = '自动探测并在收到 ToDo 后立即同连接刷写' if image is not None else '只握手，不发送固件；不会切换 Wi-Fi'
    print(f'大金原厂版本标签探测（{mode}）。', flush=True)
    print(f'顺序范围：{versions[0]} .. {versions[-1]}（共 {len(versions)} 个，间隔 {interval}s）；目标 {host}:{port}'
          + (f' (源地址 {bind_ip})' if bind_ip else '') + '。', flush=True)
    rejected, accepted, failure, accepted_sock = None, None, None, None
    try:
        for index, version in enumerate(versions):
            if index and interval > 0:
                time.sleep(interval)
            print(f'测试 {version} ...', flush=True)
            try:
                sock_in, pending_sock = pending_sock, None
                ok, reply, ending, accepted_sock = probe_attempt(
                    host, port, bind_ip, version, image is not None, initial_sock=sock_in)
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
        if pending_sock is not None:
            pending_sock.close()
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
                        help='Probe versions sequentially and upload immediately on the accepted ToDo socket')
    parser.add_argument('--smart-version', action='store_true',
                        help='Alias: sequentially scan SV.02.00.01.00..SV.02.00.09.99 (00..99) and upload on ToDo')
    parser.add_argument('--interval', type=float, default=0.2, metavar='SECONDS',
                        help='Delay between sequential version probes (default: 0.2s)')
    parser.add_argument('--wait-ota', type=int, default=0, metavar='SECONDS',
                        help='Wait up to SECONDS for port 8555 to open while pressing RESET 3x')
    parser.add_argument('--check-only', action='store_true', help='Validate file without network access')
    args = parser.parse_args()
    if args.interval < 0:
        parser.error('--interval must be >= 0')
    if args.probe_versions:
        if args.image or args.sha256 or args.version or args.check_only or args.auto_version or args.smart_version:
            parser.error('--probe-versions cannot be combined with image, --sha256, --version, --auto-version, --smart-version or --check-only')
        try:
            versions = version_range(*args.probe_versions)
        except ValueError as error:
            parser.error(str(error))
        probe_versions(args.host, versions, port=args.port, bind_ip=args.bind,
                       wait_ota=args.wait_ota, interval=args.interval)
        return
    if args.auto_version or args.smart_version:
        if not args.image or not args.sha256 or args.version or args.check_only or (args.auto_version and args.smart_version):
            parser.error('--auto-version / --smart-version requires image and --sha256, and is exclusive with --version / --check-only')
        try:
            scan_bounds = DEFAULT_SCAN_RANGE if args.smart_version else args.auto_version
            versions = version_range(*scan_bounds)
        except ValueError as error:
            parser.error(str(error))
        image = validate_image(parser, args.image, args.sha256)
        probe_versions(args.host, versions, port=args.port, bind_ip=args.bind,
                       image=image, wait_ota=args.wait_ota, interval=args.interval)
        return
    if not args.image or not args.sha256:
        parser.error('Upload/check requires image and --sha256; use --probe-versions FIRST LAST for a handshake-only probe')
    if not args.check_only and not args.version:
        parser.error('Upload requires --version, --auto-version FIRST LAST, or --smart-version')
    image = validate_image(parser, args.image, args.sha256, args.version)
    if args.check_only:
        return
    print(f'Target: {args.host}:{args.port}. Keep power connected throughout.', flush=True)
    try:
        sock = wait_ota_port(args.host, args.port, args.bind, args.wait_ota) if args.wait_ota > 0 else open_ota_socket(args.host, args.port, args.bind)
        with sock:
            upload(sock, image, args.version)
    except OSError as error:
        raise RuntimeError(f'{error}{net_error_hint(error, args.host, args.port)}') from error


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError) as error:
        raise SystemExit(f'ERROR: {error}')
