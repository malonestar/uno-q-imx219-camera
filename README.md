# UNO Q IMX219 camera fix

Proper colour from a Raspberry Pi Camera Module 2 (Sony IMX219) on the **Arduino UNO Q**.

Out of the box the UNO Q *can* talk to the Pi Camera Module 2, but the picture comes out dark, green and flat, and the exposure hunts. It's not a bad camera or a bad cable. The board has no hardware image processor for this sensor, and the stock software path (libcamera's software ISP) ships no calibration for it: the only tuning file it uses is literally named `uncalibrated`. No colour matrix, no lens correction, unstable auto exposure.

`wp_cam` skips the stock path. It reads the raw sensor data and does the processing itself, the way a Raspberry Pi's tuned pipeline does, using Raspberry Pi's published calibration for the same sensor.

![stock path, first pass, with the green correction](docs/images/three_stages.jpg)

*Left to right: the stock camera path, `wp_cam` first pass, and `wp_cam` with the green correction (below).*

## What it does

```
raw 10-bit Bayer, 1640x1232 (the sensor's full-view binned mode)
 -> black level -> 2x2 demosaic to 820x616 -> lens shading -> white balance
    (constrained to the sensor's colour-temperature curve) -> colour correction matrix
 -> tone curve -> crop / scale / rotate / mirror -> frames on stdout
```

- **Colour:** the colour matrices and colour-temperature curve are the IMX219 values from Raspberry Pi's camera tuning.
- **Auto exposure:** exposure times are whole multiples of the mains flicker period, so room lights don't flicker. Analogue gain fills the gaps, and changes are damped with a dead band so the picture doesn't hunt.
- **Output:** plain raw frames on stdout (`bgrx` or `rgb`), so it pipes into GStreamer, ffmpeg, Python or your own program.
- One C file, no dependencies beyond libc and `media-ctl`.

## Tested on

- Arduino UNO Q (4 GB), stock Debian image (libcamera 0.4)
- Waveshare **UNO-Q-DSI-TOUCH-10.1A** 10.1" touch display with the built-in media carrier ([product page](https://www.waveshare.com/uno-q-dsi-touch-10.1a.htm))
- Raspberry Pi Camera Module 2 (IMX219) on the carrier's **first** CSI camera port

It drives the sensor directly through V4L2, so it should work on any UNO Q setup where the IMX219 shows up on `/dev/media0` with the `msm_csiphy0 -> msm_csid0 -> msm_vfe0_rdi0` path. That has only been tested on the board above.

## Install (on the UNO Q)

```sh
sudo apt install build-essential v4l-utils
git clone https://github.com/malonestar/uno-q-imx219-camera
cd uno-q-imx219-camera
make                 # -> ./wp_cam
sudo make install    # optional: copies it to /usr/local/bin
```

Your user needs access to `/dev/video0`, `/dev/media0` and the sensor's `/dev/v4l-subdev*`. Being in the `video` group is usually enough (`sudo usermod -aG video $USER`, then log out and back in).

Only one program can use the camera at a time. Close anything using `libcamerasrc`, App Lab camera bricks or a viewer before you start `wp_cam`.

## Use

**One photo:**

```sh
tools/snapshot.sh photo.png               # 816x616, ~3 s so exposure and white balance settle
WP_CAM_ARGS="--rotate 180" tools/snapshot.sh photo.png
```

**Stock vs fixed, side by side** (writes `stock.png` and `wp_cam.png`):

```sh
tools/compare.sh
```

**Live view on the desktop** (GStreamer is already on the stock image):

```sh
wp_cam --size 816x616 --fps 15 --format rgb | \
  gst-launch-1.0 -q fdsrc fd=0 ! rawvideoparse use-sink-caps=false width=816 height=616 format=rgb framerate=15/1 \
  ! videoconvert ! autovideosink sync=false
```

**Record a clip** (needs `ffmpeg`):

```sh
wp_cam --size 816x616 --fps 15 --format rgb --frames 300 | \
  ffmpeg -f rawvideo -pix_fmt rgb24 -s 816x616 -r 15 -i - -c:v libx264 -pix_fmt yuv420p clip.mp4
```

**In your own code:** start `wp_cam` as a child process and read `W*H*4` bytes per frame (`bgrx`, the default) or `W*H*3` (`--format rgb`). Status messages go to stderr.

### Options

| Option | Default | |
|---|---|---|
| `--size WxH` | `820x616` | Output size, 16x16 up to 820x616. A different aspect ratio is centre-cropped. |
| `--fps N` | `15` | 1 to 30 |
| `--rotate 0` / `180` | `0` | Turn the picture upright if the camera is mounted upside down |
| `--mirror` | off | Mirror left-right (selfie view) |
| `--format bgrx` / `rgb` | `bgrx` | 4 bytes per pixel (B,G,R,x) or 3 bytes (R,G,B) |
| `--mains 50` / `60` | `60` | Your mains frequency (60 Hz in the Americas, 50 Hz in most other places). Wrong value = flicker under lights. |
| `--green F` | `1.245` | Green correction for your camera module, 0.7 to 1.6. See below. |
| `--frames N` | `0` | Stop after N frames (0 = run until killed) |
| `--verbose` | off | Print exposure, gain, colour temperature and white balance to stderr |

## The green correction (`--green`)

The first working version came out **pink**. This particular camera module sees less green than the one Raspberry Pi calibrated, so grey surfaces came out magenta. We measured it with a white tissue under warm light and again in daylight, and built the correction in as `--green` (default `1.245`, the value for the module tested here).

![pink first pass vs corrected](docs/images/green_correction.jpg)

IMX219 modules vary, and "IMX219" covers a lot of boards: the official Pi Camera Module 2, plus many generic and other-brand modules with different lenses and IR filters. If whites come out **pink or magenta**, raise `--green`. If they come out **green**, lower it. Point the camera at something white or grey, run `tools/snapshot.sh` with a few values (for example `WP_CAM_ARGS="--green 1.1"`) and keep the one where white looks white.

## Limitations

- **IMX219 only.** Other sensors need their own colour data and a different raw mode. Expanding to other modules is a maybe, not a promise.
- **Lens shading is a fitted approximation**, not a per-module calibration. Corners can be slightly off on lenses very different from the Pi Camera Module 2's.
- **First CSI port only**, as written (`msm_csiphy0`). The second port would need the `media-ctl` link changed in `src/wp_cam.c`.
- No denoise and no sharpening. It's tuned to look natural at small to medium sizes, not for full-resolution stills.
- It replaces the camera path for programs you point at it. It doesn't fix `libcamerasrc` or other apps that open the camera themselves.

### Why not just a libcamera tuning file?

We tried that first: a `/usr/share/libcamera/ipa/simple/imx219.yaml` with the right black level. On the UNO Q's libcamera (0.4), the software ISP has no colour matrix or lens-shading stage to put the rest of the calibration in, so the colour didn't get fixed. Doing the processing ourselves was the way through.

## Credits

- Colour matrices and the colour-temperature curve: Raspberry Pi's IMX219 camera tuning (libcamera, BSD-2-Clause, see [NOTICE](NOTICE))
- Built for the UNO Q wall pad in the Sentient Shed video on the Waveshare UNO Q 10.1" touch display, written with Claude

MIT licensed.
