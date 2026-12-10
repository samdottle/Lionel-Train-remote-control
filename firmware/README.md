# Firmware — FW v1.19 SC DRAFT

Matched PWA: **UI v1.10 SC DRAFT**

Authoritative sketch:

`firmware/fw_v1_19/fw_v1_19.ino`

## Board
Arduino Nano ESP32.

## Throttle actuator
HOOYIJ MG90D-270 positional servo on `D2`, driven with native ESP32 LEDC PWM at 50 Hz.

Bench calibration supplied by Sam:

- **HOME / STOP:** 1000 µs ≈ 3 VAC track
- **MAX:** 2350 µs ≈ 17 VAC track
- Firmware absolute MG90D envelope: 500–2500 µs

FW v1.19 removes the separate START point. Remote and Local throttle both map linearly:

`0% = HOME` through `100% = MAX`.

HOME and MAX remain calibratable over BLE and are stored under NVS namespace `o27d270`.

## Startup
At power-up, firmware commands HOME for 1200 ms and then detaches servo PWM so the servo is not left holding at HOME. PWM re-attaches automatically when movement is required.

## Local / Remote
- Remote→Local uses soft pickup.
- Local→Remote is bumpless.
- Local throttle pot remains on `A0`.
- Local/Remote switch remains on `D8`.

## Relays
- Reverse: `D6`, active HIGH through 2N2222 driver.
- Whistle: `D7`, active HIGH through 2N2222 driver.
- Reverse pulse: 150 ms.
- Whistle: press-and-hold with 5 s safety cutoff.

## BLE
Existing service and characteristic UUIDs are preserved. UI v1.10 writes throttle as one binary byte from 0–100.
