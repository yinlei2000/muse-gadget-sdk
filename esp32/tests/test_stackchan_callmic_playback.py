# Copyright (c) Meta Platforms, Inc. and affiliates.
# SPDX-License-Identifier: Apache-2.0
"""Native playback-to-microphone integration, without device or private media.

Runs actual idle_capture, HFs/core, BLE speaker/energy readers, voice readers
and the voice task's READY check.
Only codec-device/RTOS/call-state glue and the already-tested final sender are
faked. LC3 zero frames are encoded/decoded by real libraries, not mocked.
The harness is built once; each test runs one of its named cases.
"""
from __future__ import annotations

import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from host_sanitizers import sanitizer_flags
from test_mg_ble import MG, PROTOCOLS, ROOT, build_harness, codec_build
from test_stackchan_ble import function

MUSE = ROOT / "components/muse"


class CallMicPlayback(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        ble = (MG / "mg_ble.c").read_text()
        voice = (MUSE / "muse_voice.c").read_text()
        mg_voice = (MG / "mg_voice.c").read_text()
        hf = (MUSE / "muse_handsfree.c").read_text()
        hf = "\n".join(line for line in hf.splitlines() if not line.startswith("#include"))
        # Separate the two names that collide across the original translation
        # units (the static s_pre_fill, and call_on, a variable here); function
        # logic and all other production text remain unchanged.
        voice_functions = "\n\n".join(function(voice, name) for name in
                                       ("idle_capture", "pre_reset", "client_echo_playing", "ev_synthetic",
                                        "handsfree_send_ready"))
        voice_functions = re.sub(r"\bs_pre_fill\b", "voice_pre_fill", voice_functions)
        voice_functions = re.sub(r"\bcall_on\(\)", "voice_call_on()", voice_functions)
        voice_functions = re.search(r"^#define SETTLE_CHUNKS .*$", voice, re.M).group(0) + "\n" + voice_functions
        ble_functions = "\n\n".join(function(ble, name) for name in
                                     ("speaker_muted", "speaker_tail", "mg_ble_speaker_active",
                                      "mg_ble_speaker_played", "speaker"))
        wrappers = "\n\n".join(function(mg_voice, name) for name in
                              ("mg_voice_audible", "mg_voice_speaker_active"))
        template = Path(__file__).with_name("stackchan_callmic_playback_harness.c.in").read_text()
        driver = template.replace("@HF@", hf).replace("@BLE@", ble_functions) \
                         .replace("@WRAPPERS@", wrappers).replace("@VOICE@", voice_functions)
        left = re.search(r"@[A-Z_]+@", driver)
        if left:
            raise AssertionError(f"template placeholder left: {left.group(0)}")
        srcs, defs, incs = codec_build(True, lc3_24k=False, opus=False)
        defs += ["CONFIG_MUSE_HANDSFREE_VAD=1"]
        cls.tmp = tempfile.TemporaryDirectory(prefix="stackchan-callmic-playback-")
        cls.addClassCleanup(cls.tmp.cleanup)
        tmp = Path(cls.tmp.name)
        c = tmp / "playback.c"
        (tmp / "sdkconfig.h").write_text("#define CONFIG_MUSE_HANDSFREE_VAD 1\n")
        c.write_text(driver)
        cls.harness = build_harness(
            tmp, [c, MUSE / "muse_handsfree_core.c", MG / "mg_codec.c", MG / "mg_play.c", MG / "mg_resample.c"],
            defs, [tmp, MG, MG / "include", MUSE, PROTOCOLS, *incs],
            extra=[*sanitizer_flags("-fno-sanitize-recover=undefined"), "-g", "-Wno-unused-function"], vendor=srcs,
        )

    def run_case(self, case: str) -> str:
        r = subprocess.run([str(self.harness), case], text=True, capture_output=True, cwd=self.tmp.name)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        return r.stdout

    def test_real_idle_feed_with_silent_lc3_and_fractional_fifo(self):
        self.assertIn("PASS residue: real LC3 silence, immortal 159-sample FIFO, real idle feed sends speech",
                      self.run_case("residue"))

    def test_speaker_energy_blocks_and_releases_capture_after_tail(self):
        self.assertIn("PASS echo: energetic output discards capture, bounded tail then short calibrated call response",
                      self.run_case("echo"))

    def test_a_press_at_ready_stops_or_holds_the_take_and_a_release_does_not(self):
        self.assertIn("PASS ready press: a tap after the queue check stops the take; a queued release doesn't, "
                      "a new press holds it", self.run_case("ready_press"))

    def test_the_speaker_is_checked_once_as_a_staged_take_is_handed_over(self):
        self.assertIn("PASS reply at send: playing at the handover drops the take; a reply starting after it doesn't "
                      "stop it", self.run_case("reply_at_send"))


if __name__ == "__main__":
    unittest.main()
