# CLAUDE.md

Context for working on this repo. See README.md for the user-facing overview.

## What this is

SuperCollider code (written over many years by Martin Marier) for "the sponge",
a WiFi gestural controller (Feather M0 + WiFi101, 2× LSM6DS3, 2 FSRs, 10
buttons) played solo or in a quintet. Firmware lives in `spongeCode/`
(PlatformIO). Audio goes SC → REAPER (mixer/reverb/recording); a stage display
runs in Open Stage Control.

## Priorities and decisions (from the author)

- **macOS first, but cross-platform is a goal**: macOS, Windows, Linux,
  Raspberry Pi. Don't add Mac-only assumptions without a `Platform.case`
  branch; prefer `Platform.*Dir`, `resolveRelative`, `+/+` over hard-coded paths.
- `prep/init.scd` should become the project's own SC init (replacing the user's
  `startup.scd`): server options, audio device, REAPER launch, MIDI.
- Documentation scope right now: `main.scd` with **one** sponge. Quintet docs come later.
- README is in **English**, for the author and collaborators. Performer
  instructions (how to play) go in a **separate** document, not the README.
- `spongeCode/` (PlatformIO) is the only firmware. The old Arduino IDE copy
  (`spongeCode_arduino/`) was deleted; it's in git history if ever needed.
- The FM voice is the one in active use. Rzn and Pop voices should be revived soon.
- `piReaStream/` and `piano_stuff/` are experimental or unrelated: ignore them.
- Done: mmExtensions is a git submodule, WAVs are in Git LFS (history
  rewritten), editor/REAPER backups and `*.reapeaks` are ignored.
- WiFi: no credentials in the firmware. The WINC1500 stores one network
  (survives reflashing); button 9 held at power-on (or a failed connection)
  starts provisioning mode (`sponge-XXXX` access point, page at
  http://192.168.1.1). One stored network is enough for now: the author uses a
  dedicated router at venues and the home router at home.
- Discovery (protocol v1, done): the sponge broadcasts `/sponge/hello <mac>
  <version>` to port 50501 until someone sends `/sponge/subscribe <port>` to
  its port 50502; then it sends `/sponge` data by unicast to the last
  subscriber, until 3 s without a subscribe (or `/sponge/unsubscribe`).
  Broadcast/multicast is only for discovery: over WiFi they're sent at the
  lowest rate without retries, which is why multicast data was unreliable.
  `SpongeFeather(path, source)`: `source` is a NetAddr (fixed IP), a MAC
  string or its end (e.g. `"B7F6"`, from the `sponge-B7F6` setup network),
  or nil (first unclaimed sponge). `cSponge` passes strings without a dot
  as a MAC. `SpongeDiscovery.list` posts sponges that are saying hello.
- Later: port to a Norns acting as the access point the sponges join.
- The provisioning "domain name" is set to `192.168.1.1` on purpose: the
  WINC serves the page only when the Host header matches it, and a real name
  needs DNS, which fails on clients with manual DNS (the author's Mac has
  one), secure DNS or a VPN.
- Button numbering: "button n" means SuperCollider's numbering (bit n of the
  buttons value), which is `butPins[9 - n]` in the firmware.
- Sponges are named after their sleeve print and identified by MAC address.
  `sponges.scd` (name -> end of MAC, e.g. `rubik: "B7F6"`) is loaded by
  `main.scd`; `~spongeNames` picks sponges by name. Working sponges: rubik,
  zebra, brown (identical hardware). Ana (pin 13 instead of 21) isn't working,
  so no per-sponge PlatformIO environments for now.
- The fixes come later, as the author asks for them. Don't fix things you
  weren't asked to.

## Code conventions

- `main.scd` is indented with 4 spaces, no tabs. (Other files still use tabs.)
- "Classes" are **closures returning Events**, not real SC classes:
  `~cFoo = { arg ...; var state; var method = {...}; (method: {|self| method.value}, ...) }`.
  Files in `prep/` define them; `main.scd` loads them with `loadRelative`.
  Private state lives in closure `var`s; the returned Event exposes getters and methods.
- Each "class" has `prep` (async setup, must run inside a Routine because of
  `s.sync`/`wait`), plus `playMe`/`stopMe`/`freeMe`-style methods.
- Global state is in environment variables: `~sponges[name]` (cSponge), and
  `~voices[name]` is a List of voices (index 0 = FM, 1 = melo/rzn, 2 = pop,
  3 = flm player, 4 = feu player).
- Real classes (`SpongeFeather`, `Feature`, `ButtonBank`, `ButtonInput`,
  `Looper`, `PresetInterpolatorServer`) live in **mmExtensions**
  (https://github.com/marierm/mmExtensions), a git submodule in
  `mmExtensions/`. Look there when a class isn't defined here. It may need
  fixes too: commit and push in the submodule first (its push URL is SSH,
  its fetch URL is HTTPS), then commit the new submodule pointer here.
- SuperCollider finds mmExtensions because `setup.scd` installs it as a local
  quark (`Quarks.install(path)` adds it to the include paths in
  `sclang_conf.yaml`). Quark dependencies are declared in
  `mmExtensions/mmExtensions.quark` (MathLib, wslib, ddwCommon); this
  project's own quarks (Ctk, wslib) are in `setup.scd`. If you add code that
  uses a quark, add the quark to the right place.
- Classes are compiled when sclang starts, so a change to a `.sc` file only
  takes effect after a recompile of the class library.
- Preset files `*.pri` are loaded with
  `("fm0*").resolveRelative.pathMatch.sort.last`, so the newest date wins.
  Keep the `prefix_YYYY-MM-DD.pri` naming.

## Git

- Make small commits, one change each.
- Write a single-line commit message, with no body and no trailer (no
  `Co-Authored-By`).
- Start it with a gitmoji, a type and a scope:
  `✨feat(component): Add this thing`. The ones in use: `✨feat`, `🐛fix`,
  `📝doc`, `♻️refactor`, `🧪test`, `💄style`, `🔥remove`, `⬆️update`,
  `🙈ignore` (for `.gitignore`). Any other emoji is fine if it keeps to the
  spirit of gitmoji.

## Gotchas

- `main.scd` contains only the boot block `( { ... }.fork; )`. Test and
  logging snippets don't belong there: put them in a separate file
  (audio line checks go in `lineCheck.scd`). The other
  top-level `.scd` files are still **interactive documents** (scratch lines
  around a main block), not meant to be run top to bottom.
- `cSponge.scd` repeats almost the same block for each mode (pitch/harmo ×
  FM/Rzn/Pop). A change to one mode usually has to be made in the others too.
- Button numbering: 0–4 = left hand (modifiers in mode 0; button 4 = bit 0,
  button 0 = bit 4); 5–9 = right hand (9 = finger 1). Pitch/chord index =
  `conversionTable[level & 30]` (bit-reversed, LSB dropped).
- Ports: sponge → SC on 50501 (`/sponge`, 9 ints, 20 ms); sponge listens on
  50502; Open Stage Control receives on 56666, UI on 8000.
- SC output for sponge n is on buses `n*2, n*2+1` → REAPER tracks `sc_1+2`, `sc_3+4`, …
- `*.rpp` / `*.RPP` REAPER files change every time REAPER saves. Don't commit
  them unless asked.
- You can't run SuperCollider or test with real hardware from here. Say what
  should be tested by hand in SC.
