<!-- Copyright (c) Meta Platforms, Inc. and affiliates.
     SPDX-License-Identifier: Apache-2.0 -->

# M5Stack Stack-Chan

A desktop robot: a CoreS3 touch display, microphone and speaker on a motorized base. The personal avatar is the default; pixel art is opt-in.

## Controls

- In a call, Mic starts ON and can be tapped to mute/unmute. Mic and End show over the call screen, its video and the avatar; a card over the call screen or avatar hides them, one behind drawing video doesn't.
- Hold the on-screen mic, or PWR, to talk. PWR never confirms pairing or an update: tap Confirm on the screen. RST resets the device; it is not talk.
- A swipe, stale press, injected touch, or covered or sleeping screen cannot trigger a call control.

## Audio and display

In video builds, call video uses the SDK decoder, preferably 160×120 at 15 fps; the phone picks the format. The stored avatar is the fallback. Call audio/video are experimental.

In owner calls, head animation stops and both servos are asked to release torque; only the request leaving on the servo bus is checked, not that the head is still. Limits and stall protection are unchanged.

## Power and recovery

External USB power keeps the screen on. On battery, the screen sleeps after five idle minutes. Confirmed readings below 5% power it off; external power, a reading of 6% or more, or an unreadable gauge calls that off. Default volume is 90%; a saved volume is kept.

To restart into SAFE, press PWR within 3 s of a start and hold it 10 s. PWR has to be seen up first, so a key held across start-up doesn't count, and a long hold the robot didn't see can power it off instead. An unrecoverable display or DMA fault restarts the robot. Updates keep pairing and the stored avatar.
