# Lionel O27 Controller — Proto V1.0

**TESTED CURRENT RELEASE: UI v1.11 · FW v1.18**

<!-- PROTO-HERO-START -->
<p align="center">
  <img src="docs/photos/Proto_V1.0_operational_front_web.jpg"
       alt="Lionel O27 Controller Proto V1.0 operational front view"
       width="720">
</p>

<h2 align="center">Operational Proto V1.0</h2>

<p align="center">
  <strong>Arduino Nano ESP32 · BLE Remote Control · MG90D-270 Throttle</strong>
</p>

This project is a remotely controllable **Lionel AC1803000 O27 train controller**.
The original controller housing and manual controls are retained while Bluetooth
remote operation is added through an Arduino Nano ESP32.

The front panel provides **Whistle**, **Reverse**, **Speed**, **Power On**, and
**Local / Remote** controls.

<p align="center">
  <img src="docs/photos/Proto_V1.0_operational_angle_web.jpg"
       alt="Lionel O27 Controller Proto V1.0 alternate operational view"
       width="520">
</p>
<!-- PROTO-HERO-END -->

## Current tested release

The current tested pair is:

- **UI v1.11**
- **FW v1.18**
- **Servo:** HOOYIJ MG90D-270
- **Observed HOME:** 1000 µs ≈ 3 VAC
- **Observed MAX:** 2350 µs ≈ 17 VAC

FW v1.18 retains the tested HOME / START / MAX throttle architecture:

- 0% = HOME
- 1–100% = linear START→MAX
- HOME / START / MAX are retained in firmware and NVS namespace `o27d270`
- UI v1.11 exposes HOME and MAX calibration controls

The firmware absolute MG90D pulse envelope is 500–2500 µs.

## UI v1.11

The root Web Bluetooth PWA provides the current tested phone interface.

- 0–100 speed slider
- Slider display updates continuously while dragging
- One throttle BLE command is sent when the slider is released
- STOP sends 0% immediately
- Horn is press-and-hold
- Android long-press browser menus are suppressed on train-control buttons
- Reverse is a momentary tap
- Calibration UI exposes HOME / MAX
- Service-worker cache: `o27-v1.11-release`

The **only published controller URL** is:

https://samdottle.github.io/Lionel-Train-remote-control/

Older published page directories (`/v1_5/`, `/v1_6/`, `/v1_7/`, and `/preview/`)
have been removed.

## FW v1.18

Authoritative current-release sketch:

`firmware/fw_v1_18/fw_v1_18.ino`

Preserved architecture:

- Arduino Nano ESP32
- MG90D signal on `D2`
- native ESP32 LEDC PWM, 50 Hz
- startup HOME command then PWM release
- Remote→Local soft pickup
- Local→Remote bumpless transfer
- Reverse relay `D6`, active-HIGH through 2N2222
- Whistle relay `D7`, active-HIGH through 2N2222
- Local/Remote switch `D8`
- Local pot `A0`
- Reverse 150 ms pulse
- Whistle 5 s safety cutoff
- existing BLE UUIDs and transport protocol

## Development history

FW v1.19 remains in the repository as a **superseded development draft**. It is
not the current tested release.

Earlier firmware folders are retained as source history. Older published web
page directories have been removed so only the repository-root PWA is served.

## BLE API

| Characteristic | Payload |
|---|---|
| Throttle | one binary byte, 0–100 |
| Horn | one byte: nonzero = held, 0 = released |
| Direction | write requests one Reverse pulse |
| Status | JSON with throttle, mode, cal, home, start, max, calTarget |
| Calibration | select, nudge, save, reset |

## Repository layout

- `index.html` — current tested root PWA, UI v1.11
- `sw.js` — service worker
- `manifest.json` — PWA manifest
- `firmware/fw_v1_18/fw_v1_18.ino` — current tested firmware
- `firmware/fw_v1_19/fw_v1_19.ino` — superseded development draft
- `docs/photos/` — operational prototype photos
- `docs/WIRING_PROTO_V1.0.md` — wiring reference

## Release regression testing

Mandatory release-gating tests are defined in `docs/REGRESSION_TESTS.md`. Beginning with FW v1.20, BLE-loss STOP in REMOTE mode is a required regression test and must pass before a firmware/UI pair can be promoted to TESTED CURRENT RELEASE.

Current installed-hardware calibration reference from full-load testing: **HOME 1003 µs · MAX 2440 µs**.

## Safety

The Nano GPIO pins do **not** power the relay coils. D6 and D7 drive 2N2222
transistor stages; the relay coils use the 5 V rail with flyback protection.

The hardware track-power cutoff remains the independent emergency stop.
