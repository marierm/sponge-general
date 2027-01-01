# sponge-general

SuperCollider code, firmware, and session files for **the sponge**: a
wireless, hand-held gestural controller (accelerometers, pressure sensors,
buttons, all wrapped in a foam "sponge" with a fabric sleeve) used as a
musical instrument, solo or in a quintet.

This README is for me and collaborators working on the code. Performers who
want to learn to *play* the sponge should get a dedicated guide (not written
yet — see [Roadmap](#roadmap)).

> Status: this document currently covers **`main.scd` with a single sponge**.
> The quintet setup (up to 5 sponges) will be documented later.

---

## Contents

- [How it works](#how-it-works)
- [Repository layout](#repository-layout)
- [Requirements](#requirements)
- [Running `main.scd` with one sponge](#running-mainscd-with-one-sponge)
- [The FM voice](#the-fm-voice)
- [The sponges](#the-sponges)
- [Button modes (developer overview)](#button-modes-developer-overview)
- [OSC reference](#osc-reference)
- [Firmware](#firmware)
- [Roadmap](#roadmap)

---

## How it works

```
 ┌────────────┐  OSC /sponge  ┌───────────────────────┐   audio   ┌──────────┐
 │  sponge    │ ─────────────▶│ SuperCollider         │ ────────▶ │  REAPER  │ ─▶ outputs
 │ (Feather   │   UDP 50501   │  SpongeFeather        │ (BlackHole│  mixer,  │    / recording
 │  M0 WiFi)  │   every 20 ms │  → features → voices  │  on Mac)  │  reverb  │
 └────────────┘               └───────────┬───────────┘           └──────────┘
                                          │ OSC (port 56666)
                                          ▼
                                 Open Stage Control
                                 (stage display: octave, loop states)
```

1. The sponge streams its raw sensor data over WiFi as OSC.
2. In SuperCollider, `SpongeFeather` (from
   [mmExtensions](https://github.com/marierm/mmExtensions)) receives it and
   computes *features* (high-passed / band-passed accelerometer axes, bend, …)
   on control buses.
3. A `ButtonBank` turns the 10 buttons into a modal keyboard (modifiers,
   modes, multi-clicks).
4. *Voices* (FM synth, resonators, pops, sample players) are driven by those
   features. Timbre is controlled by a `PresetInterpolatorServer` that maps
   the 6 accelerometer axes into a preset space (stored in `*.pri` files).
5. Audio goes to REAPER, which acts as the mixer: it mixes the sponges, adds
   reverb and other effects, routes to the outputs, and records jams and
   shows.
6. Open Stage Control shows a stage display (current octave, looper state)
   for the performers.

## Repository layout

| Path | What it is |
|---|---|
| `main.scd` | **Main performance patch.** Boots everything and creates the sponges and their voices. |
| `prep/init.scd` | Work in progress: project-specific SuperCollider initialization (server options, audio device, REAPER launch, MIDI). Meant to replace each user's `startup.scd` and to work on all platforms. |
| `prep/cSponge.scd` | `~cSponge`: one sponge + its full button/mode system (FM, Rzn and Pop voices). |
| `prep/cSimpleSponge.scd` | `~cSimpleSponge`: simplified version for children/installations (pitch mode only). |
| `prep/cFm.scd` | `~cFmManager`: the FM voice (6 operators via `FM7`), damping, pitch, chords, looper. |
| `prep/cLooper.scd` | `~cLooper`: audio looper used by the voices. |
| `prep/cPopperRzn.scd`, `prep/cPopper.scd` | Resonator ("rzn") melody voice and "pop" voice. Not used recently. |
| `prep/cPlayer.scd` | Sample-playback voice (`samples/01-flm.wav`, `05-feu.wav`, …). |
| `prep/gui.scd` | `~quintetGui`: small SC window showing each sponge's octave and recording state. |
| `prep/*.scd` (others) | Older pieces, sketches and experiments (nullateur, Leap Motion, video triggers, formants, …). |
| `fm*_YYYY-MM-DD.pri`, `popMelo*.pri` | Saved preset-interpolator states. Code loads the **most recent** file matching the prefix (e.g. `fm0*`). |
| `stageDisplay.json` | Open Stage Control session (stage display). |
| `scRouting/scRouting.rpp` | REAPER project used with `main.scd` (tracks `sc_1+2` … `sc_9+10`, `micro`, `rvb`, `to-OBS`). |
| `mmExtensions/` | Git submodule: [mmExtensions](https://github.com/marierm/mmExtensions), the SuperCollider classes this project is built on. |
| `setup.scd` | One-time setup: installs mmExtensions and the quarks. |
| `sponges.scd` | The known sponges: name → end of MAC address. See [The sponges](#the-sponges). |
| `lineCheck.scd` | Quick audio test: plays a chord to check the outputs and routing. |
| `spongeCode/` | **Current firmware** (PlatformIO, Adafruit Feather M0). |
| `media/`, `samples/` | Audio files (WAVs stored in Git LFS). |
| `instructions.org` / `.pdf` | Old (2017) French user guide. Partly out of date. |
| `solo.scd`, `mainGras.scd`, `kidsVivier.scd`, `installation.scd`, `synths.scd` | Other/older setups. Not documented here yet. |
| `piano_stuff/`, `piReaStream/` | Unrelated / experimental. Ignore for now. |

## Requirements

- **SuperCollider** (recent 3.x) and **sc3-plugins** (for `FM7`).
- **mmExtensions**: <https://github.com/marierm/mmExtensions>, included as
  a git submodule in `mmExtensions/`. Provides `SpongeFeather`, `Feature`,
  `ButtonBank`, `Looper`, `PresetInterpolatorServer`, etc.
- **Quarks**: MathLib, wslib and ddwCommon (needed by mmExtensions, declared
  in `mmExtensions/mmExtensions.quark`), plus Ctk and wslib for this
  project. `setup.scd` installs them all. (`installation.scd` is an old,
  much longer list.)
- **REAPER** (7.61 or later): mixer / recorder. The `rvb` track of
  `scRouting/scRouting.rpp` uses the ValhallaRoom 2 plugin.
- **Open Stage Control**: stage display.
- **macOS**: [BlackHole 64ch](https://existential.audio/blackhole/) to route
  SuperCollider into REAPER (used by `prep/init.scd`).

### Setup

1. Clone with the submodule:
   ```sh
   git clone --recurse-submodules git@github.com:marierm/sponge-general.git
   ```
   (In an existing clone: `git submodule update --init`.) The WAVs are in Git
   LFS, so [git-lfs](https://git-lfs.com) must be installed.
2. If an older copy of mmExtensions is in the Extensions folder
   (`Platform.userExtensionDir`), remove it. Otherwise every class is
   defined twice and the class library won't compile.
3. Open `setup.scd` in SuperCollider and evaluate the block. It installs
   mmExtensions as a local quark, along with its dependencies and the quarks
   this project uses.
4. Recompile the class library (*Language > Recompile Class Library*).

To update mmExtensions: `git -C mmExtensions pull`, then commit the new
submodule commit in this repo.

Platforms: macOS is the main platform. The goal is for the project to run on
macOS, Windows, Linux and Raspberry Pi.

## Running `main.scd` with one sponge

1. **Power on the sponge** and make sure it is on the same network as the
   computer, and that it sends to this computer's IP (see [Firmware](#firmware)).
2. **Open `main.scd`** in SuperCollider.
3. **Say which sponge to use** in the main block, by its name in
   `sponges.scd`:
   ```supercollider
   ~spongeNames = ["rubik"];  // also used for OSC addresses and in ~sponges / ~voices
   ```
   SuperCollider finds the sponge on the network by its MAC address,
   whatever its IP. The name must also match the addresses in
   `stageDisplay.json` (currently `/rubik` and `/zebra`) for the stage
   display to work.
4. **Evaluate the main `{ ... }.fork` block.** It:
   - launches Open Stage Control with `stageDisplay.json` (OSC port 56666,
     web UI on port 8000) and REAPER with `scRouting/scRouting.rpp`;
   - sets the default tempo from MIDI note 64;
   - boots the server and loads the `prep/c*.scd` files;
   - for each sponge: creates a `~cSponge`, then adds a `~cFmManager` FM voice
     (voice 0) using the newest `fm0*` preset file, with its notes and its 16 chords;
   - posts `<name> ready.` when done.
5. Play. Useful handles after boot:
   ```supercollider
   ~sponges[\rubik].sponge.gui;          // sensor/feature monitor
   ~voices[\rubik][0].interpolator.gui;  // preset interpolator GUI (edit / save timbres)
   OSCFunc.trace(true);                  // check that /sponge messages arrive
   ```

Audio output: sponge *n* (0-based) plays on buses `n*2` and `n*2+1`, i.e.
sponge 0 → REAPER track `sc_1+2`.

## The sponges

Each sponge is named after the print on its sleeve, and identified by its
MAC address. `sponges.scd` maps names to the end of the MAC address, which
is also the end of the sponge's setup network name (`sponge-B7F6`).

| Name | MAC address | In `sponges.scd` | Notes |
|---|---|---|---|
| rubik | `F8:F0:05:F0:B7:F6` | `"B7F6"` | |
| zebra | `F8:F0:05:F0:B2:EC` | `"B2EC"` | |
| brown | `F8:F0:05:F0:BE:EA` | `"BEEA"` | |
| ana | ? | | Not working. Its firmware needs pin 13 instead of 21 for one button. |

To add a sponge: flash it, connect it to the network, run
`SpongeDiscovery.list;` in SuperCollider (with no other session subscribed
to it) and add its name and MAC address to `sponges.scd` and to this table.

## The FM voice

`~cFmManager` (in `prep/cFm.scd`) combines:

- **Amplitude**: energy of the 6 high-passed accelerometer axes (shaking).
- **Damping**: the 2 pressure sensors (FSR). Squeezing damps the sound;
  past `fsrMuteThreshold` it mutes.
- **Timbre**: the 6 accelerometer axes drive the preset interpolator (6
  dimensions), which outputs the FM parameters.
- **Pitch** = base notes + button offset (pitch mode) + bend + small detuning
  from the interpolator.
- **Chords**: in harmo mode, the buttons pick one of the `chords` arrays.
- **Octave** up/down, and a **looper** (record / stop / undo loops).

The octave and looper states are sent to Open Stage Control and to
`~quintetGui`.

## Button modes (developer overview)

> Derived from `prep/cSponge.scd`. This is a summary for working on the code;
> the performer guide will explain how to play.

Buttons 0–4 are under the **left hand**, buttons 5–9 under the **right hand**.
In mode 0, left-hand buttons are **modifiers** that make a binary "level"
(button 4 = bit 0 … button 0 = bit 4).

| Mode | Number | Purpose |
|---|---|---|
| Home | 0 | Right-hand buttons 9…5 select voice 0…4 (FM, melo/rzn, pop, flm, feu). With modifiers: start/stop the voice, or switch to that voice's pitch or harmo mode. |
| FM pitch | 1 | Left hand sets a pitch offset (bit-reversed so it is playable). Right hand: play/stop (button 9, double-click stops), octave ±, looper. Button 5 returns home. |
| FM harmo | 2 | Same, but the left hand selects a chord. |
| Rzn pitch / harmo | 3 / 4 | Same layout for the resonator voice (voice 1). Not used recently. |
| Pop pitch / harmo | 5 / 6 | Play/stop and looper for the pop voice (voice 2). Not used recently. |

## OSC reference

**Discovery** (firmware protocol version 1). No IP is configured anywhere:

| Message | From → to | Arguments |
|---|---|---|
| `/sponge/hello` | sponge → broadcast, port 50501, every second while no computer is subscribed | MAC address (string), protocol version (int) |
| `/sponge/subscribe` | computer → sponge, port 50502, every second | port to send the data to (int, normally 50501) |
| `/sponge/unsubscribe` | computer → sponge, port 50502 | — |

The sponge sends its data only to the last computer that subscribed. If no
subscribe arrives for 3 seconds, it stops and says hello again.
`SpongeFeather` (mmExtensions) does the computer's part.

**Sponge → computer** (`/sponge`, sent by unicast to the subscriber, from
port 50502, every 20 ms), nine integers:

| Arg | Meaning |
|---|---|
| `acc1x acc1y acc1z` | accelerometer 1, 16-bit signed |
| `acc2x acc2y acc2z` | accelerometer 2, 16-bit signed |
| `fsr1 fsr2` | pressure sensors, 12-bit unsigned |
| `buttons` | 10 buttons in the 10 least significant bits |

**SuperCollider → Open Stage Control** (`localhost:56666`) and to sclang itself:

| Address | Value |
|---|---|
| `/<name>` | current octave |
| `/<name>/recording` | 1 / 0 (sclang only, for `~quintetGui`) |
| `/<name>/looper/<id>` | loop colour: Red = recording, DarkGreen = playing, Purple = fading out, Black = stopped |

## Firmware

`spongeCode/` is a PlatformIO project for the **Adafruit Feather M0 with
ATWINC1500 (WiFi101)**, with two **LSM6DS3** IMUs on SPI (pins 18 / 19),
10 buttons, 2 FSRs and an LED strip (pin 17).

```sh
cd spongeCode
pio run -t upload
```

### Connecting a sponge to a WiFi network

No WiFi credentials are in the code. The WiFi module keeps the last network
it joined in its own memory, which survives firmware uploads. It remembers
only one network.

To set or change the network:

1. Hold **button 9** (right hand, finger 1) while powering on the sponge.
   Setup mode also starts by itself if the stored network can't be joined
   within 15 seconds.
2. The sponge becomes an open WiFi network named `sponge-XXXX` (the last 4
   characters of its MAC address). Join it from a phone or a computer.
3. Open <http://192.168.1.1>, enter the network name and its password, and
   press *Connect*.
4. The sponge saves it and joins it. It will join it again at every power-on.

The serial monitor (115200 baud) shows what the sponge is doing.

Known issues / to clean up:

- Hardware differences between sponges (e.g. one sponge uses pin 13 instead of
  21 for a button) are handled by commenting/uncommenting lines.

## Roadmap

- [ ] Finish `prep/init.scd` as a cross-platform project init (macOS, Windows, Linux, Raspberry Pi).
- [x] Add mmExtensions as a git submodule; pin the quarks actually needed.
- [x] Move `media/` and `samples/` to Git LFS.
- [x] Ignore editor/REAPER backups (`*~`, `#*#`, `*.rpp-bak`, `*.RPP-bak`).
- [x] Firmware: credentials out of the repo (set on the sponge with button 9 at power-on).
- [x] Discovery: the sponge says hello, the computer subscribes (no hard-coded IP).
- [ ] Firmware: per-sponge config (PlatformIO environments), if a sponge ever needs different hardware settings (e.g. ana).
- [ ] Later: a Norns as access point for the sponges.
- [x] Make an inventory of the existing sponges (sleeve name, MAC, hardware quirks).
- [ ] Revive the Rzn and Pop voices.
- [ ] Check that stopping loop playback works in harmo modes (an old open question).
- [ ] Document the quintet (5 sponges) setup.
- [ ] Write a performer guide (how to play the sponge), separate from this README.
