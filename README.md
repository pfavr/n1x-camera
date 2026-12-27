# NVIDIA N1X / MediaTek ISP8 Linux Camera Driver (`n1x_cam`)

`GPL-2.0-only` Linux V4L2 camera driver for **NVIDIA N1X** laptops with the **MediaTek `mt8991` ISP8** subsystem and **OmniVision OV08X40** sensor (tested on **Lenovo Yoga Pro 9 15N1X11 / `83SR`** on Debian and Omarchy; see [pfavr/debian-n1x](https://github.com/pfavr/debian-n1x)).

Supports Pass-1 + Pass-2 ISP8 hardware acceleration, zero-copy `NV12`/`YUYV` (`640×360`–`3840×2400`, `15–60 fps`, `1×–4×` hardware zoom), 3A, V4L2 controls, hardware privacy switch, and full idle power-off (`Pass-1`, `Pass-2`, clocks, and `CCU0` shut down when not streaming). No proprietary CCU firmware is included; `n1x-extract-camera-firmware` reads and checksums it locally from your own licensed factory OS partition for hardware interoperability (do not redistribute extracted vendor binaries).

## Debian / Ubuntu (DKMS)

```bash
dpkg-buildpackage -us -uc -b
sudo apt install ../n1x-camera-dkms_1.1.1-1_all.deb
sudo n1x-extract-camera-firmware --auto
sudo modprobe n1x_cam
```

## Omarchy / Arch Linux (DKMS)

Install directly from the latest release package (automatically installs `dkms`, extracts/verifies `/usr/lib/firmware/n1x_ccu.bin`, and rebuilds `n1x_cam` across kernel upgrades):

```bash
sudo pacman -S --needed dkms linux-omarchy-headers
curl -LO https://github.com/pfavr/n1x-camera/releases/latest/download/n1x-camera-dkms-1.1.1-1-any.pkg.tar.zst
sudo pacman -U n1x-camera-dkms-1.1.1-1-any.pkg.tar.zst
sudo modprobe -r n1x_cam 2>/dev/null; sudo modprobe n1x_cam
```

Or build from a local git clone:

```bash
cd arch && makepkg -si
sudo modprobe -r n1x_cam 2>/dev/null; sudo modprobe n1x_cam
```

Verify your extracted firmware checksum at any time with:

```bash
n1x-extract-camera-firmware --check
```

## Generic Linux

```bash
sudo ./scripts/extract-firmware.py --auto
make && sudo make install
sudo modprobe n1x_cam
```

## License

`GPL-2.0-only` — see [LICENSE](LICENSE).
