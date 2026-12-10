# Lionel O27 Controller — Proto V1.0

**Current development pair: UI v1.11 SC DRAFT · FW v1.19 SC DRAFT**

**Last verbally confirmed tested pair:** UI v1.9 + FW v1.17.

<!-- PROTO-HERO-START -->
<p align="center">
  <img src="docs/photos/Proto_V1.0_operational_front_web.jpg"
       alt="Lionel O27 Controller Proto V1.0 operational front view"
       width="720">
</p>

<h2 align="center">Operational Proto V1.0</h2>

<p align="center">
  <strong>Arduino Nano ESP32 · BLE Remote Control · Servo-Driven Throttle</strong>
</p>

The project is a remotely controllable **Lionel AC1803000 O27 train controller**.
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

## Current MG90D development

The throttle actuator is being changed from the MG90S to a **HOOYIJ MG90D-270**
positional servo to gain more usable speed-control resolution.

Current bench calibration supplied by Sam:

- **HOME / STOP:** 1000 µs ≈ 3 VAC track
- **MAX:** 2350 µs ≈ 17 VAC track

FW v1.19 removes the separate START point. Throttle is now a direct linear map:

- 0% → HOME
- 100% → MAX
- every intermediate slider percentage maps proportionally between them

The firmware absolute servo envelope is 500–2500 µs.

## UI v1.11 SC DRAFT

The root Web Bluetooth PWA restores the **0–100 speed slider**.

- Slider display updates continuously while dragging.
- One BLE throttle command is sent when the slider is released.
- STOP sends 0% immediately.
- Horn remains press-and-hold; Android long-press browser menus are suppressed on train-control buttons.
- Reverse remains a momentary tap.
- Calibration is simplified to **HOME / MAX**.
- Service-worker cache: `o27-v1.11`.

The published app is:

https://samdottle.github.io/Lionel-Train-remote-control/

## FW v1.19 SC DRAFT

Authoritative sketch:

`firmware/fw_v1_19/fw_v1_19.ino`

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

MG90D HOME/MAX calibration is stored in NVS namespace `o27d270`.

## BLE API

| Characteristic | Payload |
|---|---|
| Throttle | one binary byte, 0–100 |
| Horn | one byte: nonzero = held, 0 = released |
| Direction | write requests one Reverse pulse |
| Status | JSON with throttle, mode, cal, home, max, calTarget |
| Calibration | HOME/MAX select, nudge, save, reset |

## Repository layout

- `index.html` — live root PWA, UI v1.11 SC DRAFT
- `sw.js` — service worker
- `manifest.json` — PWA manifest
- `firmware/fw_v1_19/fw_v1_19.ino` — current MG90D firmware draft
- `firmware/fw_v1_17/` — previous tested MG90S lineage
- `docs/photos/` — operational prototype photos
- `docs/WIRING_PROTO_V1.0.md` — wiring reference

## Safety

The Nano GPIO pins do **not** power the relay coils. D6 and D7 drive 2N2222
transistor stages; the relay coils use the 5 V rail with flyback protection.

The hardware track-power cutoff remains the independent emergency stop.
