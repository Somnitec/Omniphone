# LilyGO T7-S3 proximity range test

Use **t7-proximity** first. It scans S0 (GPIO3) only. **t7-proximity-6** scans GPIO 3, 5, 8, 14, 13 and 7.
The PCM5102A can stay wired to BCK 9, LCK 10 and DIN 11. I2S stays off for a quiet
baseline. Results with clocks running may differ.

**Disconnect or move all three DAC signal wires before using t7-proximity-13.**
That build adds GPIO 1, 4, 6, 9, 10, 11 and 12. All exclude GPIO2 (R5/R6
battery divider on the [V1.2 schematic](https://github.com/Xinyuan-LilyGO/T7-S3/blob/main/schematic/T7S3-V1.2.pdf)).
GPIO3 is a strapping pin. Avoid external pull resistors or active drivers there.
Leave GPIO14 as a sensing electrode, with the shield function disabled.

## Build and run

The environments pin [pioarduino 61.04.00](https://github.com/pioarduino/platform-espressif32/releases/tag/61.04.00)
with [Arduino-ESP32 4.0.0](https://github.com/espressif/arduino-esp32/releases/tag/4.0.0)
and ESP-IDF 6.1.1. Use the generic S3 target with USB CDC and no PSRAM dependency.
In VS Code, select **t7-proximity** in PlatformIO and press **Upload and Monitor**.
The repository default is the Pico, so check the selected environment first.
The equivalent command from the repository root on Linux is

```sh
~/.platformio/penv/bin/platformio run -e t7-proximity -t upload -t monitor
```

On Fedora with Python 3.15, the first build may need matching python3-devel
headers to compile littlefs-python. The VS Code extension uses its own PlatformIO
Python environment. Installing the dependency in a separate terminal virtual
environment leaves the extension unchanged.

## Six-pad live view (t7-proximity-6)

Select **t7-proximity-6** and upload. Open Serial Monitor at 115200 baud.
Keep hands away until READY (about eight seconds). No start command is needed.
All six rows refresh about every 100 ms. Raw count and raw level show the
unfiltered signal. Filtered level stays zero while the gate is closed.

Each pad runs the S0 detector described below on every scan, with its own
baseline and noise thresholds. The initial 1.0 point is 1500 counts above
idle, estimated from S0 contact. Hold your closest playing position over
a pad and send **n0** through **n5** to replace its span. Wait for Release.
Send **f** with hands away to relearn idle without losing those spans.
**?** prints settings. A reboot restores the estimated spans.

**g** starts the previous guided comparison. **m** switches to the manual
controls below. Restart to return to automatic six-pad live view.

## S0 range test (default)

Open Arduino Serial Monitor at 115200 baud. Keep hands away, send **go** and
follow the prompts. Hold at 5 cm and send **5**. After RELEASE withdraw fully
for two seconds. Repeat at 6 cm three times, sending **6** each time. Send
**done**, then follow the quick-pass and idle prompts. Copy BEGIN T7 REPORT
through END T7 REPORT. **report** repeats it. **live** shows S0 after a clean
idle test, **stop** ends live view and **reset** starts over.

S0 uses 1000 cycles at speed 7. Both filters use the same scans. Strong signals
need two scans above the fast threshold (alpha 0.50). Faint signals need three
above the slow threshold (alpha 0.12). Thresholds use the larger of the idle
peak plus one standard deviation and the idle mean plus 6 or 4.5 standard
deviations respectively. The baseline tracks quiet readings and freezes during
detection. Two low fast readings release the gate. The live level is scaled
to the strongest measured hold, so testing only 5 and 6 cm will saturate near
the pad. Check for repeatable holds, five distinct passes and zero idle starts.

## Manual calibration (send m to switch from the guide)

1. Open at 115200 baud. Keep hands away during startup or send **f** (also **c**)
   with hands away. Wait for “Far set”. This sets zero for every pad and clears
   previous near points. Calibration lives in RAM and resets on reboot.
2. Hold your hand at the closest distance you want to play over S0 (GPIO3).
   Send **n0** as a single message. Hold until “S0 near set”. Use contact only
   if you want contact to be 1.000. A near reading less than five idle standard
   deviations above the far reading is rejected. Retry closer or redo **f**.
3. Repeat with **n1**, **n2**, **n3**, **n4**, **n5** over GPIOs 5, 8, 14, 13, 7
   respectively. Repeat any near command to replace just that endpoint.
   The 13-pad build also accepts n6 through n9 and nA, nB, nC for S10–S12.
4. Each block shows the last single raw reading and two levels on the same
   scale. Dashes mean the near point is missing. Raw level uses that single
   reading. Filtered level uses a rolling scan average with exponential
   smoothing at each display update. Both use (reading − far) / (near − far), clipped to 0–1.
   A level of 0.5 means half the signal change, not half the physical distance.

## Find the useful range

1. Start with S0 alone. Leave the other electrodes connected. Start at 1000
   cycles, speed 7, eight scans and filter alpha 0.5. After setting f and n0,
   watch the highest idle filtered value for 30 seconds.
2. Approach in 1 cm steps using a ruler. At each step hold still for two seconds.
   Record the farthest point that consistently rises above the idle range on
   three attempts and falls back on release. Check neighboring channels too
   once calibrated. Keep hand angle, wiring and power constant.
3. Compare **1**, **2**, **3** (500, 1000, 2000 charge cycles). Each change
   automatically captures far again, so remove your hands before sending it.
   Repeat n0 at the same physical position every time. Keep the setting with
   the longest repeatable range and acceptable response time.
4. Compare **s** (speed 7 or 3) and **a** (eight scans or one) separately.
   Both also recapture far and clear near points. One scan is faster.
5. Send **t** to cycle alpha from 0.50 to 0.25 to 0.80 and back. Smaller
   values smooth more, larger ones respond faster. This preserves calibration.
   The display targets 100 ms between blocks (10 Hz). Slow scans can limit the rate.
6. Set all six near points after choosing the hardware settings. For better
   resolution in the hover range, set near at your closest hover position.
   Closer movements will saturate at 1.000.

The [ESP-IDF 6.1.1 driver guide](https://github.com/espressif/esp-idf/blob/v6.1.1/docs/en/api-reference/peripherals/cap_touch_sens.rst)
describes the S3 V2 peripheral. Its hardware proximity accumulator supports three
channels. We average raw one-shot scans across all pads instead. The voltage
limits are 0.5 and 2.7 V. Hardware filtering and denoise are left off so the
idle noise is measurable. For a second hardware trial, compare a larger closed
loop electrode with short leads. Larger electrodes can also pick up more noise.
See [Espressif’s proximity layout guidance](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32s3/pcb-layout-design.html#waterproof-and-proximity-sensing-design).
