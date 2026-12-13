<!-- Copyright (c) Meta Platforms, Inc. and affiliates.
     SPDX-License-Identifier: Apache-2.0 -->

# M5Stack Stack-Chan

A desktop robot: a CoreS3 touch display, mic and speaker on a motorized base. The personal avatar is the default; pixel art is opt-in.

## Controls

- HOME Mic: a real touch turns speech-gated listening on (app push-to-talk on); it starts OFF at every boot. Covering or hiding HOME, sleep, lost proof, a PWR press or tap, a call (it stays off after) or 30 s with no reply turns it off; if the assistant goes idle first, it listens again.
- Call starts a BLE live call.
- A live, unheld owner call (phone-started too) listens by itself while its Mic and app push-to-talk are on and the screen awake, whatever HOME Mic says. Its Mic starts ON; tap to mute/unmute. End shows over every call view; a card over the call screen or avatar hides Mic and End and pauses that listening until it goes.
- Hold PWR for push-to-talk; it never confirms pairing or an update: tap Confirm on screen. RST resets the device; it isn't talk.
- HOME and call buttons ignore swipes, stale or injected touches, and covered or sleeping screens.

## Audio and display

Listening sends finite utterances, each staged whole; speaker playback and its tail hold it back (HOME also waits while the face shows Speaking). Listening off or paused, mute, a call's end or lost proof discards unsent audio; sent audio can't be recalled.

In video builds, call video (preferably 160×120 at 15 fps) falls back to the stored avatar. Calls, video and listening are experimental.

With HOME listening on and in owner calls, the head stops and its servos are asked to release torque; stillness isn't checked.

## Power and recovery

USB keeps the screen on; on battery it sleeps after 5 idle minutes. Confirmed readings below 5% power it off; USB, a reading of 6% or more or an unreadable gauge calls that off. Volume defaults to 90% until one is saved.

To restart into SAFE, press PWR within 3 s of a start and hold it 10 s; a key held across start-up doesn't count, and an unseen long hold can power it off instead. Updates keep pairing and the stored avatar.
