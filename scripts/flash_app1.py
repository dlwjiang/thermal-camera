#!/usr/bin/env python3
"""Safe dual-boot flasher for RT-Thermal / Q3 (ESP32-S3).

Writes ONLY:
  - 0x150000 : app1 (ota_1) custom firmware binary
  - 0x00f000 : otadata sector 1 (selects ota_1)

NEVER touches:
  - 0x000000 : stock bootloader
  - 0x008000 : partition table
  - 0x009000 : NVS (contains factory blackbody calibration namespace "KT"!)
  - 0x00e000 : otadata sector 0 (stock ota_0 entry)
  - 0x010000 : stock firmware (app0)
"""

import argparse
import glob
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import zlib
from pathlib import Path

APP1_OFFSET = "0x150000"
APP1_MAX_SIZE = 0x140000  # 1,310,720 bytes (1280 KB)
OTADATA_SEC1_OFFSET = "0xf000"


def find_esptool():
    for candidate in ("esptool.py", "esptool"):
        path = shutil.which(candidate)
        if path:
            return [path]
    return [sys.executable, "-m", "esptool"]


def build_otadata_sector1(out_path: Path, seq: int) -> None:
    """Build a 4 KB ESP-IDF esp_ota_select_entry_t sector pointing to ota_1.

    In ESP-IDF, active slot = (ota_seq - 1) % 2, so any even seq >= 2 selects ota_1.
    """
    if seq < 2 or (seq % 2) != 0:
        raise ValueError(f"--seq must be an even integer >= 2 so it selects ota_1 (got {seq})")
    label = b"\xff" * 20
    state = 0x00000002  # ESP_OTA_IMG_VALID
    crc = zlib.crc32(struct.pack("<I", seq), 0xFFFFFFFF) & 0xFFFFFFFF
    entry = struct.pack("<I20sII", seq, label, state, crc)
    sector = entry + b"\xff" * (4096 - len(entry))
    out_path.write_bytes(sector)
    print(f"Prepared otadata sector 1 (seq={seq}, slot=ota_1, state=0x{state:x}, crc=0x{crc:08x})", flush=True)


def find_port(explicit_port: str | None) -> str | None:
    if explicit_port:
        return explicit_port if os.path.exists(explicit_port) else None
    for pattern in ("/dev/cu.usbmodem*", "/dev/ttyACM*"):
        ports = sorted(glob.glob(pattern))
        if ports:
            return ports[0]
    return None


def main() -> None:
    repo_root = Path(__file__).resolve().parent.parent
    default_bin = repo_root / "firmware" / "build" / "thermal_cam_mini.bin"

    parser = argparse.ArgumentParser(
        description="Safely flash custom firmware to app1 (0x150000) without touching stock app0 or factory NVS."
    )
    parser.add_argument(
        "--bin",
        type=Path,
        default=default_bin,
        help=f"Path to compiled firmware .bin (default: {default_bin})",
    )
    parser.add_argument(
        "--port",
        type=str,
        default=None,
        help="Explicit serial port (auto-detects /dev/cu.usbmodem* or /dev/ttyACM* if omitted)",
    )
    parser.add_argument(
        "--baud",
        type=int,
        default=921600,
        help="Flash baud rate (default: 921600)",
    )
    parser.add_argument(
        "--seq",
        type=int,
        default=4,
        help="Even otadata sequence number >= 2 (default: 4; bump to e.g. 6/8 if you used BOOT STOCK FW)",
    )
    parser.add_argument(
        "--timeout",
        type=int,
        default=180,
        help="Seconds to wait for the camera USB port to appear (default: 180)",
    )
    args = parser.parse_args()

    app_bin = args.bin.resolve()
    if not app_bin.exists():
        print(f"ERROR: Firmware binary not found at {app_bin}", file=sys.stderr)
        print("Build first with: cd firmware && idf.py build", file=sys.stderr)
        sys.exit(1)

    size = app_bin.stat().st_size
    if size > APP1_MAX_SIZE:
        print(f"ERROR: {app_bin} ({size} bytes) exceeds app1 partition size ({APP1_MAX_SIZE} bytes)!", file=sys.stderr)
        sys.exit(1)

    esptool_cmd = find_esptool()

    with tempfile.TemporaryDirectory(prefix="thermal_ota_") as tmpdir:
        ota_sec1 = Path(tmpdir) / "otadata_ota1_sector.bin"
        build_otadata_sector1(ota_sec1, args.seq)

        print(
            f"Ready to flash {app_bin.name} ({size:,} bytes, {size * 100 / APP1_MAX_SIZE:.1f}% of app1)\n"
            f"  app1    -> {APP1_OFFSET}\n"
            f"  otadata -> {OTADATA_SEC1_OFFSET} (seq={args.seq})\n"
            f"Waiting for camera USB port (plug in USB-C, then press and HOLD the top button)...",
            flush=True,
        )

        deadline = time.time() + args.timeout
        attempt = 0
        while time.time() < deadline:
            port = find_port(args.port)
            if not port:
                time.sleep(0.15)
                continue

            attempt += 1
            print(f"[attempt {attempt}] Detected {port} — flashing in 0.35s...", flush=True)
            time.sleep(0.35)

            cmd = [
                *esptool_cmd,
                "--chip", "esp32s3",
                "--port", port,
                "--baud", str(args.baud),
                "--before", "default-reset",
                "--after", "hard-reset",
                "write-flash",
                "--flash-mode", "dio",
                "--flash-freq", "80m",
                "--flash-size", "4MB",
                APP1_OFFSET, str(app_bin),
                OTADATA_SEC1_OFFSET, str(ota_sec1),
            ]
            print("Running:", " ".join(cmd), flush=True)
            rc = subprocess.call(cmd)
            if rc == 0:
                print(
                    "\nSUCCESS! Dual-boot app1 flashed & verified.\n"
                    "Stock app0 (0x10000) and factory NVS KT calibration (0x9000) were NOT touched.",
                    flush=True,
                )
                return

            print(
                f"Attempt {attempt} exited with {rc} (make sure the button is held); retrying...",
                flush=True,
            )
            time.sleep(1.5)

        print(f"TIMEOUT: Could not flash within {args.timeout}s.", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
