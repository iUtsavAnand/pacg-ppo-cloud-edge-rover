# Rover PACG — BLE Filtered 60 s Shuttle Collection

Temporary experimental build based on the current ESP32 rover firmware.

## Purpose

Collect BLE RSSI while the **real rover moves back and forth between two fixed iBeacon transmitters** that are 3 m apart.

This is a dynamic BLE characterization run. It is **not yet a ground-truth X/Y localization dataset**.

## Physical arrangement

Use this exact orientation for the first run:

```text
ANDROID / Minor 1                         WINDOWS / Minor 2
       [A]--------------------------------------[B]
                     3.0 metres
                          ^
                          |
                   rover starts near
                     the midpoint
                          |
                 rover FRONT faces A
```

The rover first drives **forward toward Android**, then uses filtered BLE evidence to stop near the Android side and **reverse toward Windows**. It repeats this shuttle motion for the remainder of the 60 s collection period.

Keep the two beacon devices fixed throughout the run.

## BLE filtering and endpoint logic

Each received RSSI sample is processed in two stages:

1. **Median-of-5**: suppresses isolated RSSI spikes.
2. **EMA** with `alpha = 0.30`: smooths the median signal while retaining useful motion response.

Only RSSI values between `-110 dBm` and `-15 dBm` are accepted.

A beacon is considered usable only when it has a complete 5-sample filter history and its latest sample is no more than 2 s old.

The controller uses the relative signal:

```text
filtered_difference = filtered_Android - filtered_Windows
normalized_difference = filtered_difference - midpoint_bias
```

During the first 5 s of the 60 s run, the rover remains stationary near the midpoint and estimates `midpoint_bias`. This compensates for the fact that the Android phone and Windows laptop are different BLE transmitters.

Endpoint detection requires **2 new 1-second BLE windows** beyond the threshold, rather than counting the same filtered reading repeatedly.

```text
Android endpoint: normalized_difference >= +10 dB
Windows endpoint: normalized_difference <= -10 dB

Release hysteresis:
Android side is re-armed only after difference <= +3 dB
Windows side is re-armed only after difference >= -3 dB

Endpoint dwell: 700 ms
```

The thresholds are intentionally configurable constants near the top of `main.cpp`. After the first run, they can be tuned from the actual data.

## Motion and safety behavior

The collection mode adds a reverse motor command using the opposite polarity of the existing forward command.

The existing PACG/safety system remains authoritative. In BLE collection mode:

- `EMERGENCY_STOP` or `REMOTE_HALT` -> STOP
- invalid/stale center ultrasonic -> STOP
- PACG requests a LEFT/RIGHT avoidance turn -> STOP rather than turning off the beacon line
- BLE not ready / either beacon stale -> STOP
- endpoint -> STOP for 700 ms, then reverse direction
- normal safe state -> shuttle continues in the current direction

The 5 ms fast safety watcher and existing center-sensor safety path are retained.

## Timing

```text
0–15 s       placement delay; motors stopped
15–20 s      BLE midpoint calibration; motors stopped
20–75 s      shuttle motion + BLE collection
~75 s        authoritative motor STOP and file close
```

The run consists of a 60-second DATA COLLECTION window, but is strictly bounded by a maximum of 10 seconds of cumulative ACTIVE MOTOR MOTION to prevent prolonged runaway behavior.

## Onboard storage

The rover does **not** need to stay connected to the laptop while collecting.

The CSV is stored in the ESP32's internal flash using LittleFS:

```text
/ble_run_001.csv
/ble_run_002.csv
...
```

One row is written per 1-second BLE scan window, so flash writes are kept low. The row contains both raw-window RSSI statistics and filtered BLE values plus rover state.

CSV columns include:

```text
elapsed_ms
scan_start_ms
android_samples
android_raw_mean
android_min
android_max
android_last
android_filtered
android_age_ms
windows_samples
windows_raw_mean
windows_min
windows_max
windows_last
windows_filtered
windows_age_ms
diff_filtered_db
bias_db
normalized_diff_db
left_cm
center_cm
right_cm
velocity_cm_s
current_mA
action
collection_motion
safety_latched
motor_state
```

## Important: first hardware test

Before putting the rover on the floor:

1. Build the firmware with PlatformIO.
2. Verify the build succeeds.
3. Keep a reliable manual battery disconnect available.
4. With the drive wheels lifted off the ground, perform the first powered test.
5. Confirm that `TO_ANDROID` drives the rover's expected forward direction. (Initial configured direction).
6. Confirm that `TO_WINDOWS` drives both motors in reverse.
7. Only then place the rover on the floor.

Do not assume the physical motor wiring matches the intended forward direction until you have checked it once.

## Upload

Back up the existing rover `src/main.cpp` first.

Replace it temporarily with the supplied `main.cpp`.

Keep the existing project files such as:

```text
include/edge_actor_interface.h
src/secrets.h
```

The supplied `platformio.ini` uses the same board/framework/BLE library configuration used by the existing rover BLE work:

```text
board = esp32doit-devkit-v1
framework = arduino
ESP32 BLE Arduino 2.0.0
```

Build before connecting the motor battery:

```powershell
pio run
```

Upload:

```powershell
pio run --target upload
```

Monitor:

```powershell
pio device monitor --baud 115200
```

## After the run

1. Disconnect the motor battery.
2. Connect the ESP32 to the laptop with USB.
3. Open the serial monitor at 115200.
4. Type:

```text
DUMP
```

The firmware prints:

```text
[BLE] DUMP_BEGIN,...
...
[BLE] DUMP_END
```

Copy the CSV rows into a `.csv` file and send it back for analysis.

Other commands:

```text
STATUS
ERASE
HELP
```

## What we analyze after this run

The first dynamic run will let us examine:

- filtered Android RSSI over time
- filtered Windows RSSI over time
- Android-minus-Windows differential
- midpoint bias
- endpoint detection behavior
- RSSI dropouts/stale periods
- raw-vs-filtered variance
- rover ultrasonic/current/motion state alongside BLE

Then the next experiment can add actual spatial labels and build the fingerprint map used for localization.
