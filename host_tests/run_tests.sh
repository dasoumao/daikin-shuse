#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
TMP_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_DIR"' EXIT

echo "[1/2] 编译并运行 C11 核心逻辑与 MiBeacon/Spec 单元测试..."
/usr/bin/clang -std=c11 -Wall -Wextra -Werror \
  -I"$ROOT/components/miot_ble/include" \
  -I"$ROOT/main" \
  "$ROOT/components/miot_ble/src/"*.c \
  "$ROOT/main/airm_logic.c" \
  "$ROOT/host_tests/test_airm_all.c" \
  -lm -o "$TMP_DIR/test_airm_all"

"$TMP_DIR/test_airm_all"

echo "[2/2] 验证 daikin_stock_ota.py --check-only 镜像安检逻辑..."
python3 - << 'PY' "$ROOT/tools/daikin_stock_ota.py" "$TMP_DIR"
import hashlib, pathlib, subprocess, sys

ota_py = sys.argv[1]
tmp = pathlib.Path(sys.argv[2])

valid = bytearray(b"\x00" * 65536)
valid[0] = 0xE9
valid[12:14] = b"\x00\x00"
vp = tmp / "valid_app.bin"
vp.write_bytes(valid)
vsha = hashlib.sha256(valid).hexdigest()

r1 = subprocess.run([sys.executable, ota_py, str(vp), "--sha256", vsha, "--check-only"],
                    capture_output=True, text=True)
assert r1.returncode == 0, f"valid image failed: {r1.stderr}"

oversize = bytearray(b"\x00" * (0x180000 + 16))
oversize[0] = 0xE9
op = tmp / "too_big.bin"
op.write_bytes(oversize)
osha = hashlib.sha256(oversize).hexdigest()
r2 = subprocess.run([sys.executable, ota_py, str(op), "--sha256", osha, "--check-only"],
                    capture_output=True, text=True)
assert r2.returncode != 0, "oversize image should be rejected"

r3 = subprocess.run([sys.executable, ota_py, str(vp), "--sha256", "0" * 64, "--check-only"],
                    capture_output=True, text=True)
assert r3.returncode != 0, "bad sha256 should be rejected"
print("PASS: daikin_stock_ota.py --check-only checks passed.")

import socket, struct, threading
received = bytearray()
srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
srv.bind(("127.0.0.1", 0))
srv.listen(8)
port = srv.getsockname()[1]

def mock_server():
    for expect_ver, mode in [(b"SV.02.00.01.16", "rst"), (b"SV.02.00.01.17", "eof"), (b"SV.02.00.01.18", "todo")]:
        c, _ = srv.accept()
        with c:
            assert c.recv(15) == b"Kit2 Version Up"
            c.sendall(b"Okey")
            assert c.recv(14) == expect_ver
            if mode == "rst":
                c.sendall(b"No")
                c.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0))
            elif mode == "eof":
                c.sendall(b"No")
            else:
                c.sendall(b"ToDo")
                while len(received) < len(valid):
                    blk = c.recv(1024)
                    assert blk, "unexpected EOF"
                    received.extend(blk)
                    c.sendall(struct.pack("<I", len(blk)))
                assert c.recv(3) == b"End"
                t = sum(received) & 0xffffffff
                while t > 255:
                    t = (t & 255) + (t >> 8)
                chk = c.recv(1)
                assert chk == bytes([(~t) & 255]), f"bad chk {chk!r}"
                c.sendall(b"OK")
    srv.close()

th = threading.Thread(target=mock_server, daemon=True)
th.start()
r4 = subprocess.run([sys.executable, ota_py, str(vp), "--host", "127.0.0.1", "--port", str(port),
                     "--bind", "127.0.0.1", "--sha256", vsha, "--auto-version", "SV.02.00.01.16", "SV.02.00.01.20"],
                    capture_output=True, text=True)
th.join(timeout=15)
assert r4.returncode == 0, f"--auto-version failed:\n{r4.stdout}\n{r4.stderr}"
assert received == valid, "uploaded payload mismatch"
print("PASS: daikin_stock_ota.py loopback RST/EOF/ToDo upload passed.")
PY

echo "ALL HOST TESTS PASSED."
