# Changelog

## 2026-12-11 — Safety regression control
- Added `docs/REGRESSION_TESTS.md` as a formal release gate.
- BLE-loss STOP in REMOTE mode is mandatory from FW v1.20 onward.
- Recorded current full-load calibration reference: HOME 1003 µs, MAX 2440 µs.

## 2026-12-10 — TESTED CURRENT RELEASE
**UI v1.11 · FW v1.18**
- User confirmed UI v1.11 and FW v1.18 as the tested current release.
- MG90D-270 is the current throttle servo.
- Observed HOME: 1000 µs (~3 VAC).
- Observed MAX: 2350 µs (~17 VAC).
- UI v1.11 retains the 0–100 slider and Android Horn long-press fix.
- FW v1.18 retains HOME/START/MAX throttle mapping and NVS calibration.
- Restored FW v1.18 to the repository as the authoritative current-release sketch.
- Removed obsolete published web pages: `/v1_5/`, `/v1_6/`, `/v1_7/`, and `/preview/`.
- Repository-root GitHub Pages URL is the only published controller link.
- FW v1.19 is retained only as a superseded development draft.

## 2026-12-10 — UI v1.11 development
- Fixed Android long-press browser context menu opening during Horn press-and-hold.
- Restored explicit context-menu suppression on Horn/Reverse/STOP controls.
- Added touch gesture suppression to Horn/Reverse controls.

## 2026-12-09 — UI v1.10 / FW v1.19 development draft
- Added MG90D-270 direct HOME→MAX experimental mapping.
- Restored the 0–100 speed slider.
- Slider sends one BLE throttle command on release.
- This pairing was superseded as the current release by tested UI v1.11 + FW v1.18.

## 2026-12-04 — FW v1.18 initial MG90D draft
- Initial MG90D-270 adaptation from FW v1.17.
- Added separate MG90D NVS namespace `o27d270`.
- Limited servo envelope to 500–2500 µs.
- Retained HOME/START/MAX mapping.

## UI v1.9 + FW v1.17
- Previously tested pair.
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
