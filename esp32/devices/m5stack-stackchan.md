<!--
Copyright (c) Meta Platforms, Inc. and affiliates.

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
-->

# M5Stack Stack-Chan (CoreS3 Edition)

![M5Stack Stack-Chan running Muse Gadget](images/m5stack-stackchan.jpg)

This port supports the **M5Stack Stack-Chan** desktop robot: the **M5Stack CoreS3** display/audio controller on the
**Stack-Chan motorized pan/tilt base**.

## Implemented in the BLE profiles

- Physical `PWR` push-to-talk and SBC/LC3 audio. Only `stackchan-ble` carries the gadget's encrypted Muse session
  through the phone, with Wi-Fi off; `stackchan-gadget` keeps its Wi-Fi session alongside BLE audio.
- HOME Mic is a real-touch opt-in for finite speech-gated listening, with the app's push-to-talk on, and starts OFF at
  every boot. Covering or hiding HOME, sleep, losing proof, a `PWR` press (a tap included) or any call (it stays off
  afterwards) turns it off. HOME also turns off if it is still waiting for a reply 30 s after what it sent; when the
  assistant goes idle first, with or without a reply, HOME listens again.
- Every owner call starts with its own Mic ON, independently of HOME, and touch mutes and unmutes it. Once live and
  unheld, a call (one the phone starts included) captures automatically while that Mic and the app's push-to-talk are
  on (as HOME and a `PWR` press in a call need) and the screen is awake, with nothing pressed on the robot. Mic and End
  show over the native call screen, incoming video and the avatar fallback, except while a card is up over the native
  screen or the avatar, which also pauses automatic capture until the card goes; a card under drawing video leaves Mic
  and End on the video, and capture runs there once a picture of the call shows them.
- Incoming H.264/VP8 call video uses the SDK decoder. The suggested format is 160×120 at 15 fps and 300 kb/s; the
  maximum is 240×240 at 30 fps. The phone selects the actual format.
- The normal stored personal avatar remains the default. Both BLE profiles enable the SDK's conservative white matte at
  build time. A pixel-art version of the personal avatar requires `CONFIG_MUSE_PIXEL_AVATAR` and a matching pack; the
  standard profiles leave that build option off. The built-in Pixel Muse watch face remains selectable in Settings.
  The original JPEG is not rewritten.
- Checked touch, displayed-control and call-generation ownership prevent stale or failed contacts from acting on a
  replacement call or setup prompt. Pairing and update Confirm use the shared SDK's request-specific press order;
  `PWR` confirms neither prompt on these profiles.
- Piecewise, serialized I2S speaker writes count only PCM the driver accepted. A bounded speaker tail suppresses
  automatic capture to avoid echo, and HOME listening also waits while the face shows Speaking (stream data pending,
  silence included); this is finite half-duplex speech gating, not continuous AEC.
- Owner calls and enabled HOME listening quiet the motion worker. Existing pitch limits, stall protection and base LED
  support are retained; what is checked is local UART transmit completion, not a response from either servo or a
  measurement of mechanical torque-off.
- Updates through `board.sh flash` keep pairing, settings and the stored avatar, and so does the included signed BLE
  update service by design (not yet tried on this board): neither touches the NVS keys that hold them (the update
  service keeps its own records in NVS).

Reusable SDK fixes used by this integration include stored-avatar publication/recovery, preserving issued audio credit,
opt-in call buffering, coherent power/caption state, press-qualified close/abort handling and, on the Stack-Chan for
now, call/stream-qualified picture publication. The Stack-Chan adaptation selects those hooks and supplies its BSP
audio/display, controls, touch, motion and profile glue. It does not add a second protocol, decoder, setup validator
or phone Settings UI. How its key reads, captions, panel transfers and call credit work in detail is in
[`esp32/AGENTS.md`](../AGENTS.md#firmware-behavior-notes) (the Stack-Chan entries).

---

## Hardware Overview

| Component | Specification |
|---|---|
| **SoC** | ESP32-S3 (Dual-core Xtensa LX7 @ 240 MHz, 2.4 GHz Wi-Fi 4, BLE 5.0) |
| **Memory** | 512 KiB on-chip SRAM (including caches), 16 MiB flash, 8 MiB quad PSRAM |
| **Display** | 2.0-inch 320x240 ILI9342C IPS LCD (Capacitive Touch via FT6336U) |
| **Audio Input** | Dual microphones via the ES7210 ADC |
| **Audio Output** | AW88298 1W I2S Class-D Power Amplifier + Internal Cavity Speaker |
| **Power Management** | AXP2101 PMIC + AW9523B IO Expander |
| **Battery** | 550 mAh 3.7V Lithium Battery (integrated inside the robot base) |
| **Servos** | 2x Feetech SCS0009 Serial Bus Servos (UART1 @ 1 Mbps, GPIO 6 TX / GPIO 7 RX) |
| **RGB Lighting** | 12x WS2812C RGB LEDs (controlled via PY32L020 base coprocessor at I2C `0x6F`) |

---

## Features

### 1. Expressive Head Movements & Stall Protection
These patterns apply outside owner calls and enabled HOME listening. Those BLE modes quiet the motion worker as
described in [Listening and calls](#listening-and-calls).

The pan/tilt servos dynamically reflect Muse's conversational state while staying within M5Stack's recommended safe range (`5°–85°` vertical; `Yaw 460`, `Pitch 690`, pitch clamped to `[636, 880]`):
- **Idle (`MUSE_MODE_IDLE`):** Centers smoothly (`Yaw 460`, `Pitch 690`), settling into a natural neutral stance.
- **Listening (`MUSE_MODE_LISTENING`):** Tilts slightly upward toward the user (`Pitch +25`) with gentle nodding.
- **Thinking (`MUSE_MODE_THINKING`):** Curious tilted head posture (`Yaw ±25`, `Pitch +20 ± 12`) simulating active contemplation.
- **Speaking (`MUSE_MODE_SPEAKING`):** Conversational nodding and tilting modulated in real time by voice energy levels (`muse_state_level()`).
- **Pitch Stall Protection:** Polls SCS0009 feedback (position, load, and current) during pitch motion and dynamically tightens runtime limits if a mechanical stall is detected inside the fixed window. Every goal is clamped to that window (pitch 636–880, yaw 200–720) where it is sent.

### 2. Auto-Torque Battery Conservation
The motion worker requests torque-off when it is not needed:
- In `MUSE_MODE_IDLE`, it settles toward center for about 1.4 seconds, then sends `scs_set_torque(false)` while leaving servo power on.
- Active motion patterns request torque again when they resume.
- On low battery (≤ 20% or ≤ 3500 mV on battery power), it requests torque-off and turns the base LEDs off. A reading with no percentage (the fuel gauge off, or its control not read) keeps the last percentage's verdict until a reading with one, or USB.
- While the screen is asleep or the robot is powering off, it requests torque-off, turns LEDs off and stops normal servo/LED updates until wake.

These are software commands, not measured servo current or mechanical torque-off. Owner calls and enabled HOME listening
use the separate quiet acknowledgement described below.

### 3. Base RGB LED Ring (12x WS2812C)
- **Idle:** Off.
- **Listening:** Glowing soft cyan/blue pulsing ring.
- **Thinking:** Gentle purple/magenta shimmering glow.
- **Speaking:** Responsive turquoise glow modulated by voice amplitude.

### 4. Dual-Mode Input
- Touch-to-talk: hold the on-screen mic.
- Physical push-to-talk: press the lateral `PWR` button on the CoreS3.
- The BLE profiles replace the on-screen mic with HOME Mic and Call controls ([below](#muse-gadgets-ble-profiles));
  `PWR` stays push-to-talk but confirms no pairing or update there: tap the prompt's Confirm.

---

## Building from Source

With ESP-IDF v6.0.3 active, build one profile; each has its own build directory, and its alias names it for the flash too:

```bash
cd esp32
./tools/muse/board.sh build stackchan          # Wi-Fi
./tools/muse/board.sh build stackchan-gadget   # Wi-Fi plus Muse Gadgets BLE audio
./tools/muse/board.sh build stackchan-ble      # BLE only: the Muse session goes through the phone
```

Before the first Muse flash, back up all 16 MB of flash, then flash the alias you built:
```bash
./tools/flash_backup.py stackchan --chip esp32s3 -p /dev/cu.usbmodem2101 0 0x1000000 &&
./tools/muse/board.sh flash stackchan-ble /dev/cu.usbmodem2101   # the same alias as the build
```
The backup, `~/.local/share/muse-gadgets/backups/stackchan-MAC.bin` (MAC is the unit's, in hex), holds the unit's
identity and, once Muse has run, its tokens: only you can read it, so keep it out of repositories and shared storage.
If that unit's full 16 MiB backup is already there, `flash_backup.py` keeps it and stops with exit status 3 before
reading anything, so the chained flash doesn't run. Exit status 3 also comes back when another run created the file
during this one's read, and that file's size isn't checked: after exit 3, check that the kept file is this unit's (the
MAC in its name) and 16,777,216 bytes (`wc -c`) before you run the flash on its own; otherwise make a new full backup
under another name. Exit status 4 means a file of another size already has that name: it is kept, nothing was read,
and it isn't a full backup, so make a new full backup under another name first
(`./tools/flash_backup.py stackchan-full ...`, the same arguments), then flash.

Going back to the backup is untested: no full-flash restore of a Stack-Chan has been recorded with these steps. It
rewrites the whole flash as it was at the backup, the unit's identity and stored credentials included. Write a backup
only to the unit it came from, and only a whole one. Set `BACKUP` to the exact path `flash_backup.py` printed for this
unit (paste it between the quotes, in place of the placeholder), then check that the MAC the unit reports is the one
in that file's name (this step writes nothing):
```bash
BACKUP='<the path flash_backup.py printed>'
python -m esptool --chip esp32s3 -p /dev/cu.usbmodem2101 read-mac
```
If it is, write the backup; the write runs only if the file is 16 MiB (16,777,216 bytes):
```bash
[ "$(wc -c < "$BACKUP")" -eq 16777216 ] &&
python -m esptool --chip esp32s3 -p /dev/cu.usbmodem2101 write-flash 0 "$BACKUP"
```

Update later with the same `board.sh flash`, or on the BLE profiles with the signed BLE update service (not yet tried
on this board). `flash` writes the bootloader, the partition table, the OTA selection and the app, never NVS: pairing,
settings and the stored avatar survive it, and the app it wrote is the one that boots.

### Entering Download Mode (If Needed)
If the board does not restart into the bootloader automatically:
1. Connect via USB-C (the base USB-C port is recommended so cable tension does not interfere with motor movement).
2. Press and hold the **RST** button (next to the microSD card slot) for **3 seconds**.
3. Release when the green indicator LED lights up. The device is now in ROM Download Mode.

---

## Provisioning Your SDK Token (Zero-Recompile)

You do **not** need to recompile the firmware to add your private SDK token. The token is stored in NVS over serial:

### Step 1: Obtain Token
Generate your token from [gadgets.muse.ai/settings/sdk-tokens](https://gadgets.muse.ai/settings/sdk-tokens) (begins with `mgst_`).

### Step 2: Send Token Over Serial
Using a serial terminal (115200 baud) or Python:

```python
import serial, time

s = serial.Serial("/dev/cu.usbmodem2101", 115200, timeout=1)
time.sleep(1)
s.write(b">sdk_token=mgst_YOUR_TOKEN_HERE\n")
time.sleep(1)
print(s.read_all().decode(errors="replace"))
s.close()
```

The device will respond with `@sdk_token ok` and restart to use the token; then pair it with Muse.

---

## Hardware Pinout Reference

| Function | Pin / Interface | Notes |
|---|---|---|
| **Servos TX** | `GPIO 6` | UART1 TX @ 1 Mbps |
| **Servos RX** | `GPIO 7` | UART1 RX @ 1 Mbps (Feetech SCS0009 bus) |
| **Base I2C SDA** | `GPIO 12` | CoreS3 internal I2C bus |
| **Base I2C SCL** | `GPIO 11` | CoreS3 internal I2C bus |
| **Base Expander** | I2C `0x6F` | PY32L020 coprocessor (Pin 0 `VM_EN` servo power, Pin 13 12x WS2812C) |
| **PMIC** | I2C `0x34` | AXP2101 Power Management |
| **IO Expander** | I2C `0x58` | AW9523B |
| **Display SPI** | `GPIO 35, 36, 37` | 320x240 ILI9342C |
| **Touch I2C** | `GPIO 12, 11` | FT6336U Capacitive Touch (`0x38`) |
| **Audio codec control** | I2C: `GPIO 12` SDA, `GPIO 11` SCL | ES7210 microphone ADC + AW88298 amplifier |
| **Audio data/clocks** | I2S: MCLK `GPIO 0`, BCLK `GPIO 34`, WS `GPIO 33`, speaker TX `GPIO 13`, microphone RX `GPIO 14` | CoreS3 BSP pin assignments; separate from the I2C control bus |

---

## Power & Battery Best Practices

1. **Physical Power Switch:** The Stack-Chan base includes a physical slide switch on the rear/bottom. Ensure it is switched to **ON** to enable battery power and charging.
2. **Connector Seating:** Firmly press the CoreS3 screen unit evenly down into the Stack-Chan base to ensure complete contact across the 30-pin M-Bus connector.
3. **Charging Port:** Connect a 5V/2A USB-C charger directly to the CoreS3 side port (or base port) to charge the 550 mAh battery. Battery percentage and charging indicator are accessible via **Settings → Battery**.

### Screen, low battery and volume

These apply to every profile, Wi-Fi included. The power is read every 2 s, with the screen lit or dark.

- **USB keeps the screen on.** While the latest reading (the regular one, or a low-battery power-off's own recheck)
  shows USB (the AXP2101's VBUS), charging or charged, the screen stays on: a dark one lights within a moment, and
  Display > Sleep now is hidden (a click on it as USB comes does nothing: it's checked against the same reading as it
  goes to sleep). A bench nap (`>nap`, as if on battery) and a power read that failed (power unknown until the next
  good one) hold nothing. Display > Sleep when charged is hidden; Display > **Screen timeout on battery** (5 minutes
  until you pick another) counts on battery only, from the last touch or press, or from the reading that first shows
  the unplug, a pairing prompt on screen or not. The head stays still while idle (no idle glance). This board's 320×240
  screen takes the compact layout, which has no passcode lock.
- **Low battery.** On battery, five good gauge readings in a row strictly below 5 % (about 10 s) power the robot off
  cleanly: the goodbye, then the AXP2101's power-off. A good reading needs the AXP2101's status, its fuel gauge reading
  back on and its percentage; the battery voltage is read when it can be and plays no part. Exactly 5 %, a gauge
  that's off or whose control can't be read, an unknown percentage, a failed read or USB starts the count again. The
  battery is read again before the goodbye and after it (these rechecks only call the shutdown off or let it go on;
  they aren't among the five), and at the cut the AXP2101's fuel gauge is checked on, then its percentage read (it
  cuts only below 6 %), then its status (VBUS) read last, just before the power-off command. Once the shutdown has
  begun, USB plugged in on the way, a gauge that's off, a percentage of 6 % or more (the cutoff plus 1 %: a gauge back
  at exactly 5 % doesn't call it off) or a failed read calls the power-off off, as does a motion task that hasn't
  acknowledged its stop request within 0.5 s. That acknowledgement is the motion task's own, between its servo and LED
  writes: it says nothing of where the head is or whether the servos have stopped. The power-off goes by the last VBUS
  sample, which is a sample, not an interlock: USB plugged in between it and the AXP2101 acting on the command isn't
  seen.
- **A low-battery power-off called off.** The robot stays on, and a cut that failed shows "Couldn't power off" in
  place of its "Goodbye!". A call the goodbye ended stays ended, the display and audio are only taken down by the cut
  itself, and the next shutdown needs five low readings again. `PWR` presses latched while the power-off held the
  robot up (the call's end, the goodbye, the motion wait, the half-second after a cut that didn't happen) count for
  nothing, so on the Wi-Fi `stackchan` profile a press made during the goodbye can't confirm a prompt: let go and
  press again (on the BLE profiles `PWR` confirms no prompt).
- **The power key.** A `PWR` press read late (the robot busy), or right after a read that failed, a power-off that
  didn't happen or a restart's goodbye, counts for nothing until the key reads cleanly again: let go and press again. A
  release still ends a talk press. The AXP2101's 10 s hold-to-off is off while `PWR` is held, whatever the press does (a
  talk can outlast it), and back on at its release or after a click from a held press.
- **Not checked on hardware.** This cut-off has been host-tested only: it hasn't been run down to 5 % on a bench. The
  gauge's value right after a battery-only cold start (its register resets to 0 %) has not been checked on hardware,
  and with USB connected the low-battery cutoff never runs.
- **Volume.** The speaker starts at 90 % until a volume is saved, in Settings or from the phone; a saved one always
  wins.
- **Power off** in Settings works as before, on USB too; if it fails, PWR presses made meanwhile count for no press.
  Asked for together with a low-battery shutdown, Power off goes first: the low-battery run is ended and its marker for
  the next boot erased (best effort; a failed erase never holds the power-off up).

---

## Muse Gadgets BLE profiles

Both BLE profiles use the same hardware/model identity and support SBC/LC3 audio, BLE live calls, incoming SDK video
and the signed BLE update service. They advertise as `MuseGadget-StackChan-XXXXXX`; the Wi-Fi `stackchan` profile
keeps `MuseGadget-XXXXXX`. BLE-only does not start Wi-Fi. The original Wi-Fi profile remains available. HID,
wakeword recognition and additional codecs are not enabled by this port.

### Listening and calls

The compact HOME screen has 56-pixel Mic and Call controls:

- **HOME Mic:** real-touch opt-in for finite speech-gated listening; it needs the app's push-to-talk on. Starts OFF at
  every boot and is not saved. Covering or hiding HOME, sleeping, losing proof, a `PWR` press (a tap included) or any
  call (one the phone starts included) turns it off. It also turns off if it is still waiting for a reply 30 s after
  what it sent (it says so); when the assistant goes idle first, with or without a reply, HOME listens again. Turning
  it off revokes retained and unsent automatic audio. After a call it stays off until a new tap.
- **Call:** starts an owner-authorized BLE call. During a call, a separate Mic defaults ON and supports local
  mute/unmute. Mic and End show over native calling, video and the avatar fallback, except while a card is up over
  native calling or the avatar; a card under drawing video leaves them on the video. A live, unheld owner call, one the
  phone starts included, captures automatically while its Mic and the app's push-to-talk are on (as HOME and a `PWR`
  press in a call need) and the screen is awake, with nothing pressed on the robot; turning push-to-talk off ends a
  running capture. While a card hides Mic and End, that capture pauses as it does while the screen sleeps: a take under
  way or waiting to go is dropped unsent, even if the card goes again at once, and one being sent stops at its next
  piece (what already went can't be recalled). Under a card, the call's video lets capture run only while a whole
  picture of the call with its control overlay is on the screen: not before its first one, nor for a stream that isn't
  the call's. It listens again once the card goes, with no new tap, in a new take. Turning HOME listening off stops
  HOME only, not call capture.
- **PWR:** physical push-to-talk fallback. In an owner call, asked and connecting included, a press talks while the
  call's Mic is on (while the call connects, the phone takes the turn as the call's joining speech, and turning the
  call's Mic off ends that turn and drops what of it hasn't gone); with the call's Mic off, a press only shows "Call
  microphone is off". A checked press revokes queued automatic capture at the press, before its turn takes the
  microphone, except a press the update prompt takes: that one only shows the card, under which automatic call capture
  is paused. The AXP2101 latches `PWR`'s edges with no time of their own, so on these profiles `PWR` confirms no pairing
  or update prompt: tap the prompt's Confirm. A press read late is dropped (the power key, above); a release still ends
  a press.
- **SAFE:** press `PWR` within 3 s of a start and hold it 10 s to restart into SAFE (SAFE turns the base's servo power
  off and reads it back); `PWR` has to be seen up first. The AXP2101 is read only from its latched edges, and start-up
  clears them: a key held across start-up doesn't count until it's let go and pressed again. A long hold the firmware
  hasn't read down, such as that one, can power the robot off instead: the AXP2101's own 10 s hold-to-off is disabled
  only while the firmware has read the key down.

Built without `CONFIG_MUSE_HANDSFREE_VAD` (CI's gadget row without HOME listening), the profiles have no HOME controls
and no automatic capture: the face keeps its on-screen mic for touch-to-talk, owner calls keep their own Mic and End,
and `PWR` stays push-to-talk. Muse gets the guide `CONFIG_MUSE_DEVICE_GUIDE` names, not one chosen by the option: that
row's overlay (`sdkconfig.muse-m5stack-stackchan-no-listening`) sets it back to
`devices/guides/m5stack-stackchan-ble.md`, the guide without HOME listening, and a build that turns the option off
another way has to set it too, as the option's help says.

On-screen HOME and call controls require checked real touch and the same call generation from press to release. HOME
Mic turns listening on only under the capture lease its touch-down's look-up returned, and not at all if a lease ended
during that look-up (one that became ready during it counts). Swipes, injected touches, stale contacts, contacts that
span the video taking the screen or giving it back, and covered or sleeping screens cannot enable listening,
mute/unmute or end a replacement call. Physical PWR uses the checked key-read path described above.

Automatic HOME and call listening remain finite and half-duplex: up to 400 ms of pre-roll, a 15-second capture limit and
approximately 700 ms of trailing silence. A complete automatic utterance is staged before BLE output. After 15 s of
capture the take, plus up to 400 ms of pre-roll, becomes ready to send under the same consent, manual-preemption and
transport checks as a shorter one: it isn't sent at the 15 s mark, nor dropped for reaching it. Manual BLE push-to-talk
instead streams through the normal transport gates and ends on release with bounded post-roll. Speaker PCM activity and
a bounded output tail suppress automatic retention/transmission to prevent echo, and HOME listening also waits while the
face shows Speaking, which pending stream data sets, silence included; this is not AEC or reliable general speech
classification. A mic read that fails or comes over 250 ms late, or mic audio the DMA dropped because no read took it in
time, discards the take under way and its pre-roll. Proof, lease, mute and call-context checks continue through encoding
and output drain. Already-transmitted audio cannot be recalled.

Owner calls and HOME listening (while it's on) quiet the existing motion task: it sends both servos' torque-off commands
(or, with no servo writer, cuts the base's servo power and reads it back off) and no centering goal, so the head should
stop moving and go slack; the board doesn't measure that. The board tells the microphone the head is quiet only once
both torque-off frames have left the servo UART (local UART transmit completion, not a response from either servo),
sending them again each loop until they do, or, on a start with no motion task or no servo UART, once the base's servo
power is cut and read back off or no base answers its probe at all (taken as no base: an assumption, not a reading or an
interlock). Fixed/learned pitch limits, stall protection, low-battery guards and shutdown ownership remain intact. A
Power off that fails with a recoverable error (its cut, or a step before it, a timeout waiting for the codec lock
included) brings the display and backlight back through their owners and resumes motion, and reopens the codecs once it
has the audio lock, waiting at most 1 s for the lock (a later poll retries a lock timeout); a call it ended stays ended.
A transfer to the panel (LVGL's or video's) that never completed, or a renderer that refuses to resume, keeps its
buffers and restarts the robot instead. With the BSP's error check on (its default, as these profiles build it), a
backlight write the PMU refuses aborts in the BSP instead of returning that error.

### Audio and video adaptation

BLE audio uses board-owned 16 kHz stereo I2S with three 160-frame DMA descriptors (30 ms per direction). The TX callback
is attached before enable, and an initialization step that fails with an error releases what was set up before it (a
power-rail write the PMU refuses aborts in the BSP instead, with its error check on). Speaker writes go to the I2S
driver one DMA buffer at a time, under the audio lock and only while the codecs are open, and count only the frames the
driver took. Echo suppression uses energetic PCM the driver accepted and a bounded estimate of output depth and decay;
it does not measure acoustic playback.

The preferred video is **160×120 at 15 fps and 300 kb/s**, giving exact 2× landscape scaling. The phone chooses the
actual stream; capability maximum remains 240×240 / 30 fps. The existing H.264/VP8 decoder is used—no second board or
codec implementation.

Stop/stall returns to the normal avatar, and an unrecoverable display or DMA fault restarts the robot. The additional
LAN video listener is OFF. The call's reply shares the link with its video: the board opts in to the video-call start
(`call_audio_start_ms` = 60), and how the reply's prebuffer and credit follow the call's picture is in
`esp32/AGENTS.md` (the Stack-Chan entries). Gaps and flushes never re-buffer deeper.

### Avatar

Stored JPEGs reuse the existing conservative white matte before padding and compact status shading. Light regions
enclosed by the character remain intact; the original JPEG/NVS record is not rewritten. Failed allocations retain the
displayed image and retry locally.

### Limits and update safety

BLE listening, call audio and video remain experimental. Every Stack-Chan BLE-audio build, with or without
`CONFIG_MUSE_VIDEO`, starts the display through the board's panel bridge, whose touch reads are checked: a failed read
is neither a lift nor a tap. A pairing or update prompt's Confirm arms only once a frame showing it is on the panel, and
takes only a touch that began after that, on that prompt; the HOME and call controls take only checked contacts on a
drawing that reached the panel. More transport bandwidth does not remove software-decoder/LCD limits, and zero packet
rejects is not a smoothness guarantee. Depleted-battery cutoff and all hardware fault paths are not claimed qualified.
The gauge's value right after a battery-only cold start (its register resets to 0 %) has not been checked on hardware,
and with USB connected the low-battery cutoff never runs. In a call, the Mic listens for the next utterance once the
reply was heard on the speaker; a silent or muted reply keeps it waiting up to the existing 30 s backstop while the HUD
shows Mic on (the phone's assistant state carries no turn id to tie a reply to an utterance). An automatic utterance
takes the turn as a press does, even from a reply whose first piece is just reaching the speaker, so reply audio still
arriving then is dropped.

A picture transfer already admitted by the panel bridge can finish across a call boundary; it is not published as the
replacement call's current picture. This is a remaining transfer boundary, not a guarantee of zero old pixels after
every End.

Back up the flash before the first installation ([Building from Source](#building-from-source)). Updates through
`board.sh flash`, or by design the signed BLE update service (not yet tried on this board), leave the NVS keys that
hold pairing, settings and the stored avatar alone, so those stay; an erase (`erase-flash`) wipes them.

### Verification scope

The device owner tested a `stackchan-ble` build of this tree's code with the Muse app over BLE (the app turns
push-to-talk on itself at each connection; there is no user switch for it): HOME listening turned on and off by tapping
the Mic icon, with its turns answered; with the app closed or the phone's Bluetooth off, a tap on the HOME Mic left it
off and showed the app hint, and with the app back a tap turned listening on; physical push-to-talk; two BLE video calls
with the video on screen the whole call and automatic call listening sending utterances; the home face's avatar with its
white matte; USB keeping the screen on; and the 90 % default volume. On an earlier build of this series, a USB write of
only the app slot kept pairing and the stored avatar. This is functional evidence, not an exhaustive fault test or a
measured latency/audio-quality guarantee; the app turning push-to-talk off during a call and a card over a call were not
tried on the device.

The checks for this port are host regressions of the shared SDK and board code, firmware builds of the stock, gadget,
BLE-only, gadget-without-automatic-listening and BLE-without-video profiles, the strict UI simulator and GCC sanitizer
runs; which of them ran on which tree, and with what result, is each change's own record, not this page's.
Battery-depletion cutoff, physical torque-off, failed-controller/DMA paths and over-the-air updates remain unqualified
on hardware.

### Memory and storage

A `stackchan-ble` build of this tree, with ESP-IDF 6.0.3, uses 2,428,928 bytes of a 4 MiB application slot, leaving
**1,765,376 bytes (42.1%)**. The other 4 MiB app slot is reserved for updates, not general storage. The table also
reserves 6 MiB of LittleFS for apps and files (none of its optional consumers is enabled in this profile) and 1,856 KiB
for offline BLE clips.

The [memory map](../docs/stackchan-memory.md) separates the static budget from the heap measured on the device.
Statically the build uses 150,005 of 341,760 bytes of internal SRAM (IRAM 100,887, DRAM 49,118), 67,488 bytes of
external `.bss` and 27 code plus 9 read-only data pages of PSRAM (64 KiB each), which leaves a nominal 5.71 MiB PSRAM
heap ceiling **before runtime allocations**. On the device, with a build of this tree's code, the PSRAM heap pool is
5,822 KiB; at Muse ready 117,327 bytes of internal heap and 4,669,416 bytes of PSRAM heap were free, and the lowest
internal free seen through boot, HOME listening turns and two BLE video calls was 100 KiB, with a 62 KiB largest block.
These figures do not establish peak call memory.
