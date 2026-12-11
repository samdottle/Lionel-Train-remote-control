# Lionel O27 Controller — Mandatory Regression Tests

This document defines release-gating regression tests for the Lionel O27 remote-control project.

A firmware/UI pair must not be promoted to **TESTED CURRENT RELEASE** until all applicable mandatory tests pass on the assembled controller and train system.

## RGT-001 — BLE-loss STOP in REMOTE mode

**Purpose:** Ensure loss of the Bluetooth control link cannot leave a remotely operated train running unattended.

**Requirement:** If the controller is in **REMOTE** mode and the active BLE connection is lost, firmware shall immediately command **0% throttle**. The servo shall then return toward HOME using the normal firmware slew behavior.

**Test setup:**
- Controller assembled in normal operating configuration.
- Local/Remote switch set to **REMOTE**.
- Phone connected through the current approved UI.
- Train running at a clearly nonzero throttle setting.

**Procedure:**
1. Establish BLE connection and verify normal remote throttle control.
2. Set a nonzero throttle and allow the train to run.
3. Force loss of the BLE link by disabling Bluetooth on the phone, closing the controlling connection, or moving the phone out of BLE range.
4. Observe controller response.

**Pass criteria:**
- Nano detects BLE disconnect.
- Horn output is forced OFF.
- Pending Reverse request is cleared.
- Remote throttle target is set to 0%.
- Servo begins normal-slew return toward HOME without requiring any phone command.
- Train loses motive power and comes to a stop.
- Controller resumes BLE advertising for reconnection.

**Fail criteria:**
- Train continues indefinitely at the prior remote throttle after BLE disconnect.
- Throttle requires a new phone command before returning toward HOME.
- Horn remains energized after disconnect.

**LOCAL-mode exception:** Loss of BLE while the Local/Remote switch is in **LOCAL** shall not force the physical local throttle to HOME. The operator has intentionally transferred control to the panel.

**Release gate:** Mandatory for every firmware release from FW v1.20 onward.

## RGT-002 — Hardware E-stop independence

Verify the hardware track-power cutoff immediately removes track power independently of BLE, UI, Nano state, or servo position.

## RGT-003 — Horn release safety

Verify Horn turns OFF on button release, BLE disconnect, and the firmware's 5-second safety cutoff.

## RGT-004 — Remote-to-Local soft pickup

While running remotely, switch to LOCAL with the local pot at a mismatched position. Verify throttle does not jump and local control is acquired only after the pot reaches/crosses the held throttle position.

## RGT-005 — Local-to-Remote bumpless transfer

While operating locally, switch to REMOTE. Verify the current throttle is held until the next intentional remote throttle command.

## RGT-006 — Startup HOME behavior

Power-cycle the controller. Verify the servo commands HOME, holds for the configured startup interval, and then releases PWM as designed.

## RGT-007 — Reverse pulse

Verify each Reverse command produces one approximately 150 ms relay pulse and does not latch.

## RGT-008 — Calibration persistence

After saving calibration values, power-cycle the controller and verify the saved values are restored from NVS.

## Current calibration reference

Full-load testing reported by Sam on 2026-12-11 established:

- HOME: **1003 µs**
- MAX: **2440 µs**

These are current known-good installed-hardware calibration values. Firmware calibration remains authoritative at runtime; release defaults may be updated separately for recovery/reset behavior.
