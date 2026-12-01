# BandBox mode: engineering notes

Condensed from the development log (builds dev1 to dev16). Read this before
changing threading, RAM use or the display path.

## Amp link

- BLE central, never advertises in BandBox mode. The amp is found by the
  name "BandBox" in the scan response (active scan). Service
  `65786365-6c70-6f69-6e74-2e636f6d0000`, write `...0002` (Write Request),
  notify `...0001`.
- Frame: `00 DD | cmd:2 | count | index | len:2 | feature:2 | vlen:2 | value`.
  The amp notifies a heartbeat (`0x0002`) about every 5 s and expects a cmd 4
  reply, otherwise it leaves pages such as the tuner.
- Preset detail (`0x3443` query, `0x3444` reply) arrives fragmented
  (`count > 1`); it is parsed as a stream and accepted only with the exact
  length. It carries the preset name and the effect slots.
- Effect toggle (`0x3445`) resends the slot with its full parameter list, as
  the JBL app does (about 60 B, the client requests a larger MTU). If the
  payload does not fit, a compact frame with `count = 0` (bypass only) is
  sent: confirmed working on the amp.
- Effect slots: 0 GAT, 1 COM, 2 WAH, 3 AMP, 4 CAB, 5 MOD, 6 DLY, 7 RVB.
  FX 1 shows COM MOD DLY, FX 2 shows GAT WAH RVB.
- Looper recording state `0x3140` is notified by the amp: an overdub that
  ends by itself is seen without polling.
- Overdub pressed mid-phrase starts from the next loop pass (the amp
  quantizes it): expected behaviour.

## Threading: the main cause of reboots

Notifications and link up/down run in the BLE stack task; the timer tick and
the footswitches run in `app_core`. Both touch the tx queue, the detail
parser and the preset state. Unprotected, this corrupted the tx queue
(stale preset frames resent, odd PREV/NEXT numbers) and rebooted the pedal
after some preset changes.

Fix (dev12): `BB_LOCK()` / `BB_UNLOCK()` (`local_irq_disable`, which nests
in the JieLi system lib) around every entry point from either task and
around the state part of the tick. Rules:

- no BLE stack call and no `printf` inside the lock;
- the tx pump takes the frame under the lock, sends it outside, then
  dequeues it only if no flush happened meanwhile (`bb_tx_gen`).

## RAM: the second cause

The heap left for the BLE stack (`_MALLOC_SIZE` in `sdk.map`) is small:
16.3 KB in the stock-plus-BandBox build. Losing about 830 B to an
8 x 128 B notification ring (dev11) was enough to stop the pedal booting
(runtime USB never returned). Never add static buffers without checking the
map; prefer the lock over copies.

`CONFIG_MD400_BANDBOX_ONLY` shrinks the PEDAL runtime value table from
2560 B to 4 B (that mode never runs): the heap is about 18.8 KB with the
canvas on (current default). With `BB_USE_CANVAS 0` the DAW op ring
(`MD400_DAW_RING_SIZE` in `md400_display.c`) can drop from 1536 B to 64 B,
for about 21 KB of heap (dev13/dev14).

Further RAM, if ever needed: `md400_store` (5.6 KB, MIDI presets) and the
pedal bank storage (1 KB) are unused in the BandBox-only build but have many
references in `ble_trans.c` and persistent flash formats: removing them is
invasive.

## Display

- Two views: DAW cards (4 cards, title, status) and the DAW canvas (free
  drawing through a 1536 B op ring drained in the display refresh tick).
- The canvas rebooted the pedal from dev3 to dev8. Moving draws later,
  splitting full-screen clears and a larger `app_core` stack did not help.
  It became stable once the threading lock (dev12) and the extra RAM
  (dev13) were in: the canvas was a victim, not the cause.
  `BB_USE_CANVAS` (in `md400_bandbox.c`) switches it off if needed; the
  cards view is the safe fallback.
- PRESET canvas: one line "N - Name", scale 3 when it fits 312 px, else
  scale 2 truncated to 26 characters. BandBox-only cards use value scale 5
  and a scale 3 title when the whole name fits.

## Controls (PRESET page)

C and D act on release (short) or after the long-press time: C short tuner,
C long LOOPER, D short FX 1, D long FX 2. On every other page D returns to
PRESET. EDIT cycles PRESET, FX 1, FX 2, LOOPER.

## Debugging without a serial adapter

There is no serial log on a closed pedal. What worked: one change per build,
flash, reproduce the exact sequence (link on the PRESET page, 15-20 preset
changes, page switches), and bisect by switching features off (`BB_USE_CANVAS`,
detail reads per page). Keep the last good package at hand to flash back.
Host tests catch logic errors but not timing, RAM or BLE stack problems.

## Updater on libusb hosts

Without the RAM loader, the UBOOT ROM answers `0xFC0A` with an endpoint
STALL. `tools/nexfoot_transport.py` now clears the halt and reads the CSW
(BOT 6.7.2/6.7.3); before this fix every upload failed with `Errno 5` on
macOS and Linux.

## Build reproducibility

Builds differ only in `__DATE__`/`__TIME__` (`apps/spp_and_le/app_main.c`
boot log line) and the header CRCs the packer recomputes. Remove that line
for byte-identical builds.
