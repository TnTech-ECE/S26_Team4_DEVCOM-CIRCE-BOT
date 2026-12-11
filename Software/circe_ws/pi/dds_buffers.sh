#!/usr/bin/env bash
# Give Cyclone DDS 10 MB socket receive buffers (the Linux default is 208 KB).
#
#   sudo ./dds_buffers.sh             # apply
#   sudo ./dds_buffers.sh --dry-run   # print what would change
#   sudo ./dds_buffers.sh --undo      # put everything back
#
# A 424x240 depth image is ~203 KB, so with the default buffer one late read drops a
# whole frame. The buffer is a ceiling, not a reservation: memory is only used while
# packets are queued, so RAM use doesn't change in normal running.
#
# Order matters. Cyclone treats the 10 MB as a hard minimum: if the kernel limit
# (net.core.rmem_max) is lower, EVERY ROS node aborts at startup with "failed to
# increase socket receive buffer size". So the kernel limit goes up first and the XML
# block comes out first on --undo. Never copy the XML block to a machine without the
# sysctl.
#
# Restart the ROS stack afterwards; running nodes keep the buffers they opened with.
# Re-running setup_rover.sh rewrites rover.xml without the block (harmless: back to the
# default buffers); run this script again after it.

set -euo pipefail

CYCLONE_XML=/etc/cyclonedds/rover.xml
SYSCTL_FILE=/etc/sysctl.d/60-circe-dds.conf
RMEM_MAX=16777216         # 16 MiB: headroom over Cyclone's 10 MiB request
RMEM_DEFAULT_MAX=212992   # stock Ubuntu value, restored by --undo
MARKER='<!-- circe: dds_buffers.sh -->'

xml_has_block() { grep -qF "$MARKER" "$1"; }

# Inserted as the last child of <Domain>, after <General>.
xml_add_block() {
    local xml=$1 tmp
    grep -q '</General>' "$xml" || { echo "no </General> in $xml; not touching it" >&2; return 1; }
    tmp=$(mktemp)
    awk -v marker="$MARKER" '
        { print }
        /<\/General>/ {
            print "    " marker
            print "    <Internal>"
            print "      <SocketReceiveBufferSize min=\"10MB\"/>"
            print "    </Internal>"
        }' "$xml" > "$tmp"
    cat "$tmp" > "$xml"     # keep the original file's owner and mode
    rm -f "$tmp"
}

xml_remove_block() {
    local xml=$1 tmp
    tmp=$(mktemp)
    awk -v marker="$MARKER" '
        index($0, marker) { skip = 4 }
        skip > 0 { skip--; next }
        { print }' "$xml" > "$tmp"
    cat "$tmp" > "$xml"
    rm -f "$tmp"
}

main() {
    local mode=apply
    case "${1:-}" in
        --undo) mode=undo ;;
        --dry-run) mode=dry ;;
        '') ;;
        *) echo "usage: sudo $0 [--dry-run|--undo]" >&2; exit 2 ;;
    esac
    [[ $EUID -eq 0 ]] || { echo "run with sudo" >&2; exit 1; }
    [[ -f $CYCLONE_XML ]] || { echo "$CYCLONE_XML not found (run setup_rover.sh first)" >&2; exit 1; }

    local current
    current=$(sysctl -n net.core.rmem_max)

    case $mode in
    dry)
        echo "net.core.rmem_max: $current -> $RMEM_MAX (persisted in $SYSCTL_FILE)"
        if xml_has_block "$CYCLONE_XML"; then
            echo "$CYCLONE_XML: already has the 10MB block"
        else
            echo "$CYCLONE_XML: would add <Internal><SocketReceiveBufferSize min=\"10MB\"/>"
        fi
        echo "dry run: nothing changed"
        ;;
    apply)
        echo "net.core.rmem_max=$RMEM_MAX" > "$SYSCTL_FILE"
        sysctl -q -p "$SYSCTL_FILE"
        current=$(sysctl -n net.core.rmem_max)
        if (( current < 10485760 )); then
            echo "rmem_max is still $current; NOT adding the XML block (ROS would fail)" >&2
            exit 1
        fi
        echo "net.core.rmem_max = $current"
        if xml_has_block "$CYCLONE_XML"; then
            echo "$CYCLONE_XML already has the 10MB block"
        else
            cp -p "$CYCLONE_XML" "$CYCLONE_XML.bak"
            xml_add_block "$CYCLONE_XML"
            echo "added the 10MB block to $CYCLONE_XML (backup: $CYCLONE_XML.bak)"
        fi
        echo "done; restart the ROS stack (and any open ros2 daemon: ros2 daemon stop)"
        ;;
    undo)
        if xml_has_block "$CYCLONE_XML"; then
            xml_remove_block "$CYCLONE_XML"
            echo "removed the 10MB block from $CYCLONE_XML"
        fi
        rm -f "$SYSCTL_FILE"
        sysctl -q -w net.core.rmem_max=$RMEM_DEFAULT_MAX
        echo "net.core.rmem_max = $(sysctl -n net.core.rmem_max); restart the ROS stack"
        ;;
    esac
}

# Sourcing defines the functions without running anything.
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    main "$@"
fi
