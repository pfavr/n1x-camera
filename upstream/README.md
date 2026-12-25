# Upstream RFC Skeleton (`n1x-isp`)

Mainline-structured split for future `linux-media` submission once NVIDIA N1X base SoC support lands:

- `drivers/media/platform/nvidia/n1x-isp/` — Modular `NVDA2801` / `NVDA2808` / `NVDA8600` CSI-2, CCU, and Pass-1 ISP8 drivers.
- `patches/` — ACPI `NVDA2810` match for `ov08x40.c` and Lenovo `WMIU` `SW_CAMERA_LENS_COVER` patch.
- `linux-firmware/` & `RFC-COVER-LETTER.txt` — `WHENCE` snippet and RFC templates.
