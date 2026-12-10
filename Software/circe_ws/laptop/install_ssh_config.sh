#!/usr/bin/env bash
# Add the CIRCE SSH aliases (laptop/ssh_config) to ~/.ssh/config. Linux and macOS.
#
#   ./install_ssh_config.sh                  # install / update
#   ./install_ssh_config.sh 10.104.140.7     # same, with a new Wi-Fi address for circe-wifi
#
# Safe to re-run: it replaces its own block and leaves the rest of the file alone.

set -eu

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC="$HERE/ssh_config"
CFG="$HOME/.ssh/config"
BEGIN='# >>> CIRCE rover >>>'
END='# <<< CIRCE rover <<<'
WIFI_IP="${1:-}"

mkdir -p "$HOME/.ssh"
chmod 700 "$HOME/.ssh"
touch "$CFG"

BLOCK="$(cat "$SRC")"
if [ -n "$WIFI_IP" ]; then
    BLOCK="$(printf '%s\n' "$BLOCK" | sed "s/HostName 10\.[0-9.]*/HostName $WIFI_IP/")"
fi

# Drop the old block (if any), then append the new one.
TMP="$(mktemp)"
awk -v b="$BEGIN" -v e="$END" '
    $0==b {skip=1}
    !skip { if ($0 ~ /^[ \t]*$/) blank++; else { while (blank > 0) { print ""; blank-- } print } }
    $0==e {skip=0}' "$CFG" > "$TMP"
{ cat "$TMP"; [ -s "$TMP" ] && echo; printf '%s\n' "$BLOCK"; } > "$CFG"
rm -f "$TMP"
chmod 600 "$CFG"

# ssh uses the FIRST matching Host line, so an older hand-made entry above ours wins.
OLD="$(awk -v b="$BEGIN" -v e="$END" '$0==b{skip=1} !skip && /^[Hh]ost[ \t]+(circe|circe-wifi)([ \t]|$)/{print NR": "$0} $0==e{skip=0}' "$CFG")"
if [ -n "$OLD" ]; then
    echo "WARNING: $CFG already has these entries outside the CIRCE block; delete them:" >&2
    echo "$OLD" >&2
fi

echo "Installed into $CFG:"
grep -A1 -E '^Host circe' "$CFG" | grep -vE '^--$' | sed 's/^/  /'
echo "Test:  ssh circe        (cable)"
echo "       ssh circe-wifi   (Wi-Fi)"
