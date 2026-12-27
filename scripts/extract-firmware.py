#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""
Extract or verify the local mt8991 CCU0 firmware binary (n1x_ccu.bin) from the
factory OS partition or an nvCCU.img container on NVIDIA N1X laptops.

Intended strictly for local hardware interoperability on the user's own
licensed device (EU Directive 2009/24/EC Art. 5-6). Do not redistribute the
extracted vendor firmware binary.

Usage:
    sudo ./scripts/extract-firmware.py --auto
    sudo ./scripts/extract-firmware.py --check
    sudo ./scripts/extract-firmware.py /path/to/os-mount-or-nvCCU.img
"""

import glob
import hashlib
import json
import os
import struct
import subprocess
import sys
import tempfile

OUT_PATH = "/usr/lib/firmware/n1x_ccu.bin" if os.path.isdir("/usr/lib/firmware") else "/lib/firmware/n1x_ccu.bin"
VERIFIED_SIZE = 87612
VERIFIED_MD5 = "465d8ce24566b34e8506f66c9f577437"
VERIFIED_SHA256 = "f55abf8c2861d1b1ebb4f2c4a14a690619fa6600af79e89aee3a790c00ca045e"


def report_firmware(fw: bytes, fw_path: str, source: str | None = None) -> bool:
    md5 = hashlib.md5(fw).hexdigest()
    sha256 = hashlib.sha256(fw).hexdigest()
    if source:
        print(f"Source : {source}")
    print(f"Firmware: {fw_path} ({len(fw)} bytes)")
    print(f"MD5    : {md5}")
    print(f"SHA256 : {sha256}")
    if len(fw) == VERIFIED_SIZE and sha256 == VERIFIED_SHA256:
        print("Status : OK (matches verified mt8991 ISP8 Pass-1/Pass-2 firmware)")
        return True
    print(
        "Status : WARNING — checksum differs from verified mt8991 ISP8 firmware!\n"
        f"         Expected: {VERIFIED_SIZE} bytes, md5={VERIFIED_MD5}, sha256={VERIFIED_SHA256}\n"
        "         If HW ISP8 (hw_isp=Y) hits GCE0/TRAW timeouts, update Windows drivers\n"
        "         on your factory partition and re-run 'sudo n1x-extract-camera-firmware --auto'."
    )
    return False


def check_installed() -> None:
    for cand in ("/usr/lib/firmware/n1x_ccu.bin", "/lib/firmware/n1x_ccu.bin"):
        if os.path.isfile(cand):
            with open(cand, "rb") as f:
                fw = f.read()
            report_firmware(fw, cand)
            return
    sys.exit(
        "ERROR: /usr/lib/firmware/n1x_ccu.bin not found.\n"
        "Run 'sudo n1x-extract-camera-firmware --auto' to extract it locally."
    )


def find_nvccu_in_dir(src: str) -> str | None:
    if os.path.isfile(src):
        return src
    pattern = os.path.join(
        src,
        "Windows",
        "System32",
        "DriverStore",
        "FileRepository",
        "nvccu.inf_arm64_*",
        "nvCCU.img",
    )
    matches = sorted(glob.glob(pattern))
    return matches[-1] if matches else None


def extract_from_img(img_path: str) -> None:
    with open(img_path, "rb") as f:
        raw = f.read()

    if len(raw) < 24:
        sys.exit(f"ERROR: {img_path} is too small ({len(raw)} bytes).")

    cnt = struct.unpack_from("<I", raw, 0)[0]
    name0 = raw[4:10].decode("ascii", errors="replace").rstrip("\x00")
    sz0 = struct.unpack_from("<I", raw, 10)[0]

    if name0 != "mt8991" or sz0 == 0 or 24 + sz0 > len(raw):
        sys.exit(
            f"ERROR: Unexpected container header in {img_path} "
            f"(cnt={cnt}, entry0={name0!r}, sz0={sz0})."
        )

    fw = raw[24 : 24 + sz0]
    os.makedirs(os.path.dirname(OUT_PATH), exist_ok=True)
    with open(OUT_PATH, "wb") as out:
        out.write(fw)
    os.chmod(OUT_PATH, 0o644)

    report_firmware(fw, OUT_PATH, source=img_path)


def mount_ntfs_ro(dev: str, tmpdir: str) -> bool:
    for cmd in (
        ["mount", "-o", "ro", dev, tmpdir],
        ["mount", "-t", "ntfs3", "-o", "ro,force", dev, tmpdir],
    ):
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode == 0:
            return True
    return False


def auto_extract() -> None:
    # 1. Check already-mounted paths first
    for cand in ("/mnt/windows", "/media"):
        if os.path.isdir(cand):
            hit = find_nvccu_in_dir(cand)
            if hit:
                extract_from_img(hit)
                return

    # 2. Probe NTFS block devices read-only
    r = subprocess.run(
        ["lsblk", "-J", "-o", "PATH,FSTYPE,LABEL,MOUNTPOINT"],
        capture_output=True,
        text=True,
        check=True,
    )
    devs = []

    def walk(nodes):
        for n in nodes:
            if n.get("fstype") == "ntfs":
                devs.append(n)
            walk(n.get("children") or [])

    walk(json.loads(r.stdout).get("blockdevices", []))
    # Prefer main OS partition over recovery partition
    devs.sort(key=lambda d: (0 if "winre" not in (d.get("label") or "").lower() else 1))

    for d in devs:
        mp = d.get("mountpoint")
        if mp:
            hit = find_nvccu_in_dir(mp)
            if hit:
                extract_from_img(hit)
                return
            continue
        dev = d["path"]
        with tempfile.TemporaryDirectory(prefix="n1x-win-ro-") as tmpdir:
            if not mount_ntfs_ro(dev, tmpdir):
                continue
            try:
                hit = find_nvccu_in_dir(tmpdir)
                if hit:
                    extract_from_img(hit)
                    return
            finally:
                subprocess.run(["umount", tmpdir], check=False)

    sys.exit(
        "ERROR: Could not automatically locate nvCCU.img.\n"
        "Pass your mounted OS partition directory or nvCCU.img path explicitly."
    )


def main() -> None:
    if len(sys.argv) != 2 or sys.argv[1] in ("-h", "--help"):
        print(__doc__.strip())
        sys.exit(0 if len(sys.argv) == 2 else 1)

    if sys.argv[1] == "--check":
        check_installed()
        return

    if sys.argv[1] == "--auto":
        auto_extract()
        return

    hit = find_nvccu_in_dir(sys.argv[1])
    if not hit:
        sys.exit(
            f"ERROR: Could not find nvCCU.img under {sys.argv[1]}.\n"
            "Pass '--auto', '--check', a mounted OS partition root, or nvCCU.img."
        )
    extract_from_img(hit)


if __name__ == "__main__":
    main()
