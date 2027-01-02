#!/bin/sh
# Copies the norns script and what it needs to a norns:
#   norns/sponge/            -> ~/dust/code/sponge/ (sponge.lua, lib/)
#   prep/cSponge.scd, cLooper.scd, cFm.scd
#   sponges.scd and the newest fm0*.pri
#   mmExtensions/**/*.sc     -> lib/mmExtensions/ (without its GUI classes)
# No audio files. The destination folder is replaced by this content.
#
# Before deploying, the class library is compiled on the norns by a separate
# sclang with a temporary config: if it doesn't compile, nothing is deployed.
# (A class that doesn't compile stops sclang, and with it all of norns.)
#
# Usage: norns/deploy.sh [--restart] [ssh host]   (default host: norns-wired)
#   --restart  restart norns' jack, sclang, crone and matron, so the new
#              classes are compiled. (Restarting without jack, as SYSTEM >
#              RESTART does, left crone unable to connect to jack, or
#              scsynth without its groups, when done from ssh.)
set -e
restart=no
if [ "$1" = "--restart" ]; then restart=yes; shift; fi
host="${1:-norns-wired}"
repo="$(cd "$(dirname "$0")/.." && pwd)"
stage="$(mktemp -d)"
trap 'rm -rf "$stage"' EXIT

# Norns' class library has no GUI classes (Window, ObjectGui...): these
# mmExtensions files can't compile there. The sponge code doesn't use them.
gui_files="
FeatureGui.sc
SpongeGui.sc
Trimmer.sc
interpolator/InterpolatorGui.sc
interpolator/InterpolatorServerGui.sc
interpolator/MidiConfigurationGui.sc
interpolator/OscConfigurationGui.sc
interpolator/ParameterGui.sc
interpolator/ParameterGui2.sc
interpolator/PresetGui.sc
interpolator/PresetGui2.sc
interpolator/PresetInterpolatorFullGui.sc
interpolator/PresetInterpolatorGui.sc
"

cp -R "$repo/norns/sponge/." "$stage/"
mkdir -p "$stage/prep" "$stage/lib/mmExtensions"
cp "$repo/prep/cSponge.scd" "$repo/prep/cLooper.scd" "$repo/prep/cFm.scd" "$stage/prep/"
cp "$repo/sponges.scd" "$stage/"
cp "$(ls "$repo"/fm0*.pri | sort | tail -1)" "$stage/"
(cd "$repo/mmExtensions" && find . -name '*.sc' | sed 's|^\./||' | while read -r f; do
  if ! echo "$gui_files" | grep -qx "$f"; then
    mkdir -p "$stage/lib/mmExtensions/$(dirname "$f")"
    cp "$f" "$stage/lib/mmExtensions/$f"
  fi
done)

echo "Checking that the class library compiles on $host..."
rsync -rt --delete "$stage/" "$host:/tmp/sponge-check/"
result="$(ssh "$host" 'cat > /tmp/sponge-check.yaml <<YAML
includePaths:
    -   /home/we/norns/sc/core
    -   /home/we/norns/sc/engines
    -   /tmp/sponge-check
excludePaths:
    []
postInlineWarnings: false
excludeDefaultPaths: false
YAML
echo "\"CHECK_COMPILED_OK\".postln; 0.exit;" > /tmp/sponge-check.scd
timeout 120 sclang -l /tmp/sponge-check.yaml /tmp/sponge-check.scd 2>&1
rm -rf /tmp/sponge-check /tmp/sponge-check.yaml /tmp/sponge-check.scd' 2>/dev/null)"
if ! echo "$result" | grep -q CHECK_COMPILED_OK; then
  echo "The class library doesn't compile on $host. Nothing was deployed:"
  echo "$result" | grep -A1 -E "ERROR" | head -40
  exit 1
fi

rsync -rt --delete "$stage/" "$host:dust/code/sponge/"
echo "Deployed to $host:dust/code/sponge/"

if [ "$restart" = yes ]; then
  echo "Restarting norns (jack, sclang, crone, matron)..."
  ssh "$host" 'sudo systemctl restart norns-jack.service && sleep 3 &&
    sudo systemctl restart norns-sclang.service &&
    sudo systemctl restart norns-crone.service &&
    sudo systemctl restart norns-matron.service' 2>/dev/null
fi
