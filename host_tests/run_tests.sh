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

import importlib.util, socket, struct, threading, time
spec = importlib.util.spec_from_file_location("ota_mod", ota_py)
ota_mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(ota_mod)
assert ota_mod.version_range("SV.02.00.01.99", "SV.02.00.02.02") == [
    "SV.02.00.01.99", "SV.02.00.02.00", "SV.02.00.02.01", "SV.02.00.02.02"]
assert len(ota_mod.version_range("SV.02.00.01.00", "SV.02.00.09.99")) == 900

def run_ota_mock(seq, delay_listen=0.0):
    received = bytearray()
    tmp = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    tmp.bind(("127.0.0.1", 0))
    port = tmp.getsockname()[1]
    if delay_listen > 0:
        tmp.close()
    else:
        tmp.listen(8)
    def srv_fn():
        s = tmp
        if delay_listen > 0:
            time.sleep(delay_listen)
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.bind(("127.0.0.1", port))
            s.listen(8)
        for expect_ver, mode in seq:
            c, _ = s.accept()
            with c:
                assert c.recv(15) == b"Kit2 Version Up"; c.sendall(b"Okey")
                got = c.recv(14); assert got == expect_ver, f"{got!r} != {expect_ver!r}"
                if mode == "rst":
                    c.sendall(b"No")
                    c.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0))
                elif mode == "eof":
                    c.sendall(b"No")
                else:
                    c.sendall(b"ToDo")
                    while len(received) < len(valid):
                        blk = c.recv(1024); assert blk; received.extend(blk)
                        c.sendall(struct.pack("<I", len(blk)))
                    assert c.recv(3) == b"End"
                    t = sum(received) & 0xffffffff
                    while t > 255: t = (t & 255) + (t >> 8)
                    assert c.recv(1) == bytes([(~t) & 255]); c.sendall(b"OK")
        s.close()
    th = threading.Thread(target=srv_fn, daemon=True); th.start()
    return port, th, received

p1, th1, rec1 = run_ota_mock([(b"SV.02.00.01.99", "rst"), (b"SV.02.00.02.00", "eof"), (b"SV.02.00.02.01", "todo")], delay_listen=1.2)
r4 = subprocess.run([sys.executable, ota_py, str(vp), "--host", "127.0.0.1", "--port", str(p1),
                     "--bind", "127.0.0.1", "--wait-ota", "10", "--interval", "0", "--sha256", vsha,
                     "--auto-version", "SV.02.00.01.99", "SV.02.00.02.02"],
                    capture_output=True, text=True)
th1.join(timeout=15); assert r4.returncode == 0 and rec1 == valid, f"r4 err:\n{r4.stdout}\n{r4.stderr}"

p2, th2, rec2 = run_ota_mock([(b"SV.02.00.01.00", "eof"), (b"SV.02.00.01.01", "rst"), (b"SV.02.00.01.02", "todo")])
r5 = subprocess.run([sys.executable, ota_py, str(vp), "--host", "127.0.0.1", "--port", str(p2),
                     "--interval", "0", "--sha256", vsha, "--smart-version"], capture_output=True, text=True)
th2.join(timeout=15); assert r5.returncode == 0 and rec2 == valid, f"r5 err:\n{r5.stdout}\n{r5.stderr}"
print("PASS: daikin_stock_ota.py 00..99 scan, --wait-ota & --smart-version alias passed.")
PY

echo "ALL HOST TESTS PASSED."
