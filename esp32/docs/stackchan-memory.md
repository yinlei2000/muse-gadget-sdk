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

# Stack-Chan BLE firmware: memory and storage footprint

This is the static footprint of a `stackchan-ble` build of this tree, with ESP-IDF 6.0.3, measured from its ELF and link map. It shows what the build reserves, not what is free at runtime. The runtime figures at the end were measured on the device with a `stackchan-ble` build that also has HOME listening (a later change in this series), which adds 8,528 B of flash code (a 27th PSRAM code page) and 308 B of internal static memory; they are kept apart from the static ones.

- **Image:** profile `muse-m5stack-stackchan-ble` (base + Muse + Stack-Chan + gadget + BLE-only overlays), built from this tree. ESP32-S3, 16 MB flash, 8 MB quad PSRAM.
- **Tools:** ESP-IDF v6.0.3, `esp_idf_size` 2.3.2 on the link map, and `xtensa-esp32s3-elf-objdump`/`nm` (binutils 2.45) on the ELF. The partition table was decoded from the built binary. The memory windows come from the ESP-IDF linker script, heap layout and PSRAM sources the build used.

Units: B = bytes, KiB = 1024 B, MiB = 1024 KiB.

## Flash (16 MiB)

**The app** is 2,428,928 B (2,372 KiB): the signed image, of which 4,096 B is the signature block.
- **Active slot:** 4 MiB (4,194,304 B). **1,765,376 B (1,724 KiB, 42.1 %) of the slot remains**; the app uses 57.9 %.
- **Content:** code 1,702,940 B and read-only data 565,228 B.

| Offset | Region | Size | What it is |
|---|---|---|---|
| 0x000000 | bootloader | 64 KiB | bootloader image is 21,360 B |
| 0x010000 | partition table | 4 KiB | |
| 0x011000 | `nvs` | 48 KiB | settings, BLE bonds, pairing and the stored avatar picture |
| 0x01D000 | `otadata` | 8 KiB | which OTA slot boots |
| 0x01F000 | `phy_init` | 4 KiB | radio calibration |
| 0x020000 | `ota_0` | 4 MiB | app slot |
| 0x420000 | `ota_1` | 4 MiB | app slot |
| 0x820000 | `prod_data`, `prod_bak` | 4 KiB + 4 KiB | product data and its backup |
| 0x822000 | (unpartitioned) | 56 KiB | |
| 0x830000 | `apps` | 2 MiB | LittleFS for installed WebAssembly apps |
| 0xA30000 | `files` | 4 MiB | LittleFS for the gadget's own files |
| 0xE30000 | `mg_queue` | 1,856 KiB | offline BLE audio clips |

What the reservations mean for this build:
- **App slots:** two 4 MiB slots, 8 MiB in all. One holds the running app; the other is reserved for the next over-the-air update. The inactive slot is not free storage.
- **`apps` and `files` (6 MiB):** reserved by the shared full-UI layout in `partitions_muse.csv`. `apps` stores WebAssembly apps; `files` stores app files and, when enabled, optional avatar caches and pixel-avatar packs. This image enables none of those file consumers, so the regions are reserved and unused here. They are wiped when the gadget changes hands.
- **`mg_queue` (1,856 KiB):** enabled and reserved for offline BLE clips (`CONFIG_MUSE_GADGET_BLE_QUEUE=y`). It holds up to 64 clips, about 4.2 minutes of SBC at 60 kb/s. The occupied/free clip bytes were not measured in this snapshot.
- **General storage:** this profile has no general-purpose user file storage. The free space inside the LittleFS and queue partitions is a runtime figure.

## Internal SRAM

**Physical capacity: 512 KiB**, configured as:
- 32 KiB instruction cache;
- 416 KiB shared data/instruction RAM. The same bytes appear at `0x3FC88000–0x3FCF0000` on the data bus and `0x40378000–0x403E0000` on the instruction bus, so they are counted once.
- 64 KiB data cache.

The caches are not available to software.

**Linker static window: 341,760 B (333.75 KiB).** The linker's IRAM and DRAM regions are two address views of the same SRAM. The DRAM view covers the IRAM code too, so the totals below count each byte once.

| Static use | Bytes |
|---|---|
| IRAM code (vectors 1,028 + `.iram0.text` 99,823 + 269 B end-of-code prefetch padding) | 101,120 |
| `.dram0.data` | 22,926 |
| `.noinit` | 2 |
| `.dram0.bss` | 25,920 |
| **Total** (static image ends at `0x3FCAC9D0`, where the heap starts) | **149,968 (43.9 %)** |
| **Remaining in the window** | **191,792 (187.3 KiB)** |

`esp_idf_size` reports 149,697 used and 192,063 remaining (IRAM 100,851 B, DRAM 48,846 B) because it leaves out the 269 B padding and the 2 B `.noinit`.

**Heap ceiling (address-range upper bound, not a free figure): 284,184 B.**
- The heap allocator gets the whole 416 KiB shared region minus the static image: 276,016 B. That includes:
  - the part past the linker window;
  - 26,864 B of ROM-reserved space that is recycled once the app starts.
- RTC FAST memory adds 8,168 B (`CONFIG_ESP_SYSTEM_ALLOW_RTC_FAST_MEM_AS_HEAP=y`).

Task stacks, Bluetooth/UI buffers and heap bookkeeping consume this pool at runtime. Wi-Fi is not started in this profile. The free figures measured on the device, rather than the static ceiling, describe the available heap.

## PSRAM (8 MiB, quad, 80 MHz)

The board has 8 MB of quad PSRAM; the profile selects quad mode and the size is detected at boot. The image runs in place from PSRAM (`CONFIG_SPIRAM_FETCH_INSTRUCTIONS`, `CONFIG_SPIRAM_RODATA`), so at boot the code and read-only data are copied from flash into PSRAM in whole 64 KiB pages. That page arithmetic is in ESP-IDF's `mmu_psram_flash.c`.

| PSRAM use | Bytes |
|---|---|
| Code copy: 26 pages (code is 1,702,940 B) | 1,703,936 |
| Read-only data copy: 9 pages (data is 565,228 B) | 589,824 |
| Read-only data page tail, given back to the heap | −24,564 |
| External static `.bss` (`CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY`) | 67,496 |
| **Static PSRAM use** | **2,336,692 (2.23 MiB)** |
| **Remaining of a nominal 8 MiB** (upper bound for the PSRAM heap) | **6,051,916 (5.77 MiB)** |

The 964 B tail of the code's last page is not given back on the ESP32-S3: ESP-IDF adds it to the heap only on chips whose data and instruction buses share one address space.

## RTC memory
- **RTC SLOW:** 1,248 of 8,192 B static.
- **RTC FAST:** 24 of 8,192 B static, plus the heap pool above.

## Runtime, measured on the device

Measured on the device with a `stackchan-ble` build that also has HOME listening (a later change in this series), BLE-only, connected to the Muse app:

| Runtime measure | Result |
|---|---|
| PSRAM heap pool | 5,822 KiB (the allocator's pool, a little under the static ceiling above) |
| Internal heap free at Muse ready | 117,327 B (114.6 KiB) |
| PSRAM heap free at Muse ready | 4,669,416 B (4,560 KiB) |
| Lowest internal heap free seen, through boot, HOME listening turns and two BLE video calls | 100 KiB |
| Largest internal free block seen then | 62 KiB |

Internal capability totals can include the configured RTC FAST heap, not only main SRAM. The lowest figures are what was seen in that session, not a worst case; capture, video, UI and task buffers consume part of both pools.

## Caveats
- **Static only.** The ELF/map figures above are link-time values. Peak use during a call, video or push-to-talk cannot be inferred from them.
- **Not free space.** "Remaining in the window" is unused static space. The heap ceilings are address-range bounds. Neither is a free-heap figure.
- **PSRAM page counts** follow the linked addresses and ESP-IDF's page rules. The 8 MiB capacity is the board's nominal hardware configuration.
