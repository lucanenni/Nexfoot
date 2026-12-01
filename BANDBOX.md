# BandBox mode (unofficial)

This branch turns the Nexfoot into a Bluetooth foot controller for the
JBL BandBox (Trio/Solo) amplifier. The pedal connects to the amp as a BLE
central and drives it with the amp's own control frames. No phone, app or
MIDI bridge is needed.

> **Unofficial project.** It is not affiliated with or endorsed by LIVTRA,
> JBL or Harman. Nexfoot, LIVTRA, JBL and BandBox are trademarks of their
> respective owners. The amp protocol was observed for interoperability
> (see [bandbox-midi-bridge](https://github.com/lucanenni/bandbox-midi-bridge)).
>
> **Flash at your own risk.** The updater keeps a backup and the UBOOT
> recovery stays available (see [Recovery and updates](docs/recovery.md)), but
> this build has been tested on one pedal and one amp only.

## Build variant

`CONFIG_MD400_BANDBOX_ONLY` in
`apps/spp_and_le/board/bd19/board_ac632n_demo_cfg.h` (default `1` on this
branch) builds a BandBox-only firmware:

- the pedal enters BandBox mode at startup and stays there;
- Bluetooth is always on (the saved BT setting is not changed);
- DAW hosts and the PEDAL/MIDI controller pages are not used, which frees
  about 2.5 KB of RAM for the BLE stack.

With `0`, BandBox mode is an extra foot mode of the stock firmware (double
press EDIT in PERFORM + PEDAL to enter or leave it).

## Controls

Footswitches A B C D, left to right.

| Page | A | B | C | D |
|---|---|---|---|---|
| PRESET | previous preset | next preset | short: tuner on/off, long: LOOPER | short: FX 1, long: FX 2 |
| FX 1 | COMP on/off | MOD on/off | DELAY on/off | back to PRESET |
| FX 2 | GATE on/off | WAH on/off | REVERB on/off | back to PRESET |
| LOOPER | record / stop | play / pause | undo (twice: clear) | back to PRESET |

EDIT cycles PRESET, FX 1, FX 2, LOOPER. On PRESET, C and D act on release
when pressed briefly; held for 0.6 s they jump to LOOPER (C) or FX 2 (D)
without waiting for the release. The expression pedal sets the guitar
channel level.

LEDs (only while the amp is linked): on PRESET, C is lit while the tuner is
on; on FX 1 and FX 2, A..C are lit for each effect that is active; on
LOOPER, A is lit while recording and B while playing. The display shows the preset number and name, the
effect states and the amp tuner (note and cents).

Effect toggles resend the slot with its full parameter list, as the JBL app
does. The effect chain is read from the saved preset detail after every
preset change, so knob edits made on the amp and not reported are not seen.

The [bandbox-midi-bridge](https://github.com/lucanenni/bandbox-midi-bridge)
(ESP32 between a USB-MIDI pedal and the amp) has the same page layout plus
functions not ported here yet: drum machine and metronome, all eight effect
slots, music volume and pitch, an automatic expression target (wah-slot
effect) and favourite presets. Most of them are untested on hardware; it is
the quicker place to try a feature before porting it to this firmware.

## Build and flash

Build as described in the [README](README.md). On macOS the updater needs
libusb from Homebrew and root access to the USB device:

```sh
sudo env DYLD_FALLBACK_LIBRARY_PATH=/opt/homebrew/lib .venv/bin/python \
  tools/nexfoot.py update dist/<package>.nexfoot --yes
```

`tools/nexfoot_transport.py` also clears a stalled USB endpoint after a
rejected command, which libusb hosts (macOS, Linux) need during update.

## Files

- `apps/spp_and_le/examples/trans_data/md400_bandbox.c` / `.h`: the mode
  (protocol, pages, display).
- `ble_trans_search.c`: BLE central scan, GATT discovery and notifications
  for the amp.
- `ble_trans.c`: mode entry, footswitch, EDIT, LED and expression routing.
- `md400_display.c`: larger card text in the BandBox-only build.
- [bandbox/](bandbox/README.md): macOS build environment, host test and
  engineering notes for further work.
