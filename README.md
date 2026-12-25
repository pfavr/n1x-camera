# NVIDIA N1X / MediaTek ISP8 Linux Camera Driver (`n1x_cam`)

`GPL-2.0-only` Linux V4L2 camera driver for **NVIDIA N1X** laptops with the **MediaTek `mt8991` ISP8** subsystem and **OmniVision OV08X40** sensor (tested on **Lenovo Yoga Pro 9 15N1X11 / `83SR`**; see [pfavr/debian-n1x](https://github.com/pfavr/debian-n1x)).

Supports Pass-1 + Pass-2 ISP8 hardware acceleration, zero-copy `NV12`/`YUYV` (`640×360`–`3840×2400`, `15–60 fps`, `1×–4×` hardware zoom), 3A, V4L2 controls, hardware privacy switch, and full idle power-off (`Pass-1`, `Pass-2`, clocks, and `CCU0` shut down when not streaming). No proprietary CCU firmware is included; `n1x-extract-camera-firmware` reads it locally from your own licensed factory OS partition for hardware interoperability (do not redistribute extracted vendor binaries).

## Debian / Ubuntu (DKMS)

```bash
dpkg-buildpackage -us -uc -b
sudo apt install ../n1x-camera-dkms_1.1.0-3_all.deb
sudo n1x-extract-camera-firmware --auto
sudo modprobe n1x_cam
```

## Generic Linux

```bash
sudo ./scripts/extract-firmware.py --auto
make && sudo make install
sudo modprobe n1x_cam
```

## License

`GPL-2.0-only` — see [LICENSE](LICENSE).
