# OV9281 native driver for Jetson Orin Nano

A native NVIDIA Tegra (tegracam) V4L2 driver for the **Arducam UC-788 Rev B**
(OmniVision **OV9281**, Raspberry-Pi form factor) on the **Jetson Orin Nano**.

The internet says this camera can't run natively on a Jetson — that you *need*
the Arducam Jetvariety driver and its MCU. The Pi-format UC-788 Rev B has **no
Jetvariety MCU**, so the stock driver silently fails and the camera gets
shelved. This driver talks to the OV9281 directly at I²C `0x60` and brings it up
as a first-class citizen on the Jetson camera stack — `nvarguscamerasrc` and raw
V4L2 both work.

![First light](samples/first_light.png)

*1280×800 RAW10, global shutter, 57 fps — captured natively through `/dev/video0`.*

## Status

- ✅ Probes on every boot, `/dev/video0` at **1280×800 RAW10, 57 fps**
- ✅ Works with both `nvarguscamerasrc` and direct V4L2 (`v4l2-ctl --stream-mmap`)
- ✅ Exposure / gain / frame-rate controls functional
- ✅ No Jetvariety MCU, no proprietary kernel, no out-of-tree Arducam blobs

## Hardware / software

| | |
|---|---|
| Carrier | Jetson Orin Nano, P3768-0000 |
| SoM | P3767-0003 |
| Camera | Arducam UC-788 Rev B (OV9281, Pi format), CSI **CAM0** |
| L4T | R36.4.7, kernel `5.15.148-tegra` |
| Sensor | OV9281, mono global shutter, I²C `0x60`, chip id `0x9281` |
| MIPI | 2-lane D-PHY, 400 MHz link, RAW10, 160 MHz pixel clock |

## Build & install

```bash
# 1. Kernel module (out-of-tree, against the installed L4T headers + nvidia-oot)
make
sudo cp ov9281_tegra.ko \
   /lib/modules/$(uname -r)/updates/drivers/media/i2c/ov9281_tegra.ko
sudo depmod -a

# 2. Device-tree overlay (compile with the kernel's dtc, which emits __fixups__)
dtc -@ -I dts -O dtb -o tegra234-p3768-ov9281-cam0.dtbo \
    dts/tegra234-p3768-ov9281-cam0.dts
sudo cp tegra234-p3768-ov9281-cam0.dtbo /boot/

# 3. Enable the overlay in /boot/extlinux/extlinux.conf:
#      OVERLAYS .../tegra234-p3768-ov9281-cam0.dtbo
# then reboot.
```

After reboot:

```bash
dmesg | grep ov9281      # -> "OV9281 detected: chip_id=0x9281" / "probe success"
scripts/grab.sh shot.jpg # capture one frame to shot.jpg
```

## The two bugs that mattered

This was a bring-up from scratch; most of the fight was in two non-obvious places.

### 1. Exposure pinned at the sensor minimum

The image came out near-black and **did not respond to gain or exposure** — the
tell-tale sign that the exposure register never moved off its power-on default
of 32 lines. Two causes:

- The init/mode register tables never wrote `0x3500/0x3501/0x3502`, so exposure
  kept its 32-line reset value.
- `ov9281_set_exposure()` treated the V4L2 control value as `µs × 1e6` and
  divided by a million in **integer** math, so every realistic exposure floored
  to 0 → clamped to 1 line. The control value is already in microseconds.

Fix: program a sane default exposure in the table and compute
`lines = val_us × pix_clk / HTS / 1e6` with kernel-safe `do_div`.

### 2. PLL2 set for RAW8 → every line sheared (the "diagonal grid")

Captured frames showed faint, almost-horizontal stripes tilted slightly down to
the right — like a grid of tiles. The decisive diagnostic was the sensor's
**internal test pattern** (generated digitally, no optics): it came out sheared
too, proving the distortion was in the capture pipeline, not the scene.

![Before / after](docs/before_after.png)

Measuring the stream showed the true line length was **1324.8 px = exactly
1.035× the configured 1280** — a *fractional* ratio, i.e. a pixel-clock
mismatch, not a pixel-count error. The cause: `0x030d` (PLL2 divider) was set to
`0x60`, which is the **RAW8** value. Capturing RAW10 with the RAW8 PLL made the
pixel array read out faster than the declared 160 MHz, so every line drifted
sideways.

```c
/* mainline ov9282.c: OV9282_PLL_CTRL_0D_RAW10 = 0x50, _RAW8 = 0x60 */
{0x030d, 0x50},   /* RAW10 — was 0x60 (RAW8) */
{0x030e, 0x02},   /* RAW10 — was 0x06        */
```

After the fix the measured line length is exactly **1280.00** and the test
pattern is perfectly vertical.

## Files

```
ov9281_tegra.c                          # the driver (tegracam framework)
Makefile                                # out-of-tree module build
dts/tegra234-p3768-ov9281-cam0.dts      # device-tree overlay for CAM0
scripts/grab.sh                         # capture one frame -> JPEG
samples/first_light.png                 # first native capture
docs/before_after.png                   # the PLL2 shear, before vs after
```

## Credits & license

`MIT` (see `LICENSE`). Register sequences reference the OV9281 datasheet and
the mainline `drivers/media/i2c/ov9282.c` driver; platform glue follows the
NVIDIA `tegracam` framework conventions. The kernel module is tagged
`MODULE_LICENSE("Dual MIT/GPL")` so it loads untainted.

Brought up by Nextop with Claude Code.
