# Changelog

## 2026-12-10 — UI v1.11 SC DRAFT · FW v1.19 SC DRAFT
- Fixed Android long-press browser context menu opening during Horn press-and-hold.
- Restored explicit context-menu suppression on Horn/Reverse/STOP controls.
- Added touch gesture suppression to Horn/Reverse controls.
- Firmware unchanged at FW v1.19.

## 2026-12-09 — UI v1.10 SC DRAFT · FW v1.19 SC DRAFT
- MG90D-270 throttle architecture.
- HOME / STOP = 1000 µs (~3 VAC bench).
- MAX = 2350 µs (~17 VAC bench).
- Removed separate START calibration and START→MAX compression.
- 0–100% throttle now maps linearly HOME→MAX.
- Restored the 0–100 speed slider.
- Slider sends one BLE throttle command on release.
- Calibration UI simplified to HOME / MAX.
- PWA cache advanced to `o27-v1.10`.

## 2026-12-04 to 2026-12-09 — FW v1.18 SC DRAFT
- Initial MG90D-270 adaptation from FW v1.17.
- Added separate MG90D NVS namespace `o27d270`.
- Limited servo envelope to 500–2500 µs.
- Retained the earlier HOME/START/MAX mapping for initial testing.

## UI v1.9 + FW v1.17
- Last pair verbally confirmed tested by Sam.
- UI v1.9 used STOP, SLOW 85%, MEDIUM 92%, FAST 100%, minus and plus controls.
- FW v1.17 used HOME/START/MAX calibration with the MG90S.

## Proto V1.0 — 2026-09-04
**UI v1.5 · FW v1.13**
- Full 0–100 UI dial.
- Startup HOME servo holding torque released after 1200 ms.
- First later throttle movement automatically restores servo PWM.

## FW v1.12
- Increased MG90S 100% endpoint from 1800 µs to 2200 µs.

## FW v1.11
- Replaced 28BYJ-48/ULN2003 throttle with MG90S on D2.
- Eliminated mechanical-stop stepper homing.
- Added Remote→Local soft pickup and bumpless Local→Remote handoff.

## FW v1.10
- Active-HIGH D6/D7 relay outputs for 2N2222 low-side relay drivers.

## UI v1.4
- Throttle BLE command sent only when slider is released.

## UI v1.3
- Serialized Web Bluetooth writes to prevent overlapping GATT operations.
- Added visible Reverse press state.
