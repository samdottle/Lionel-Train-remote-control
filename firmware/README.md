# Firmware — FW v1.18

**Status: TESTED CURRENT RELEASE**

Matched PWA: **UI v1.11**

Authoritative sketch:

`firmware/fw_v1_18/fw_v1_18.ino`

## Board
Arduino Nano ESP32.

## Throttle actuator
HOOYIJ MG90D-270 positional servo on `D2`, driven with native ESP32 LEDC PWM at 50 Hz.

Observed hardware calibration reported during testing:

- **HOME / STOP:** 1000 µs ≈ 3 VAC track
- **MAX:** 2350 µs ≈ 17 VAC track
- Firmware absolute MG90D envelope: 500–2500 µs

FW v1.18 retains the tested three-point throttle architecture:

- `0% = HOME`
- `1–100% = START→MAX`
- firmware defaults: HOME 1000 µs, START 1876 µs, MAX 2200 µs
- working calibration is stored in NVS namespace `o27d270`

UI v1.11 uses the same BLE protocol and exposes HOME and MAX calibration controls.
The START point remains part of FW v1.18's internal mapping.

## Startup
At power-up, firmware commands HOME for 1200 ms and then detaches servo PWM.
PWM re-attaches automatically when movement is required.

## Local / Remote
- Remote→Local uses soft pickup.
- Local→Remote is bumpless.
- Local throttle pot: `A0`
- Local/Remote switch: `D8`

## Relays
- Reverse: `D6`, active HIGH through 2N2222 driver
- Whistle: `D7`, active HIGH through 2N2222 driver
- Reverse pulse: 150 ms
- Whistle: press-and-hold with 5 s safety cutoff

## BLE
Existing service and characteristic UUIDs are preserved.
UI v1.11 writes throttle as one binary byte from 0–100.

## Superseded development
`firmware/fw_v1_19/` is retained only as development history and is not the current tested release.
