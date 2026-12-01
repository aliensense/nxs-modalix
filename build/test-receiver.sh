#!/bin/sh
# The Modalix CSI-2 receiver's stream ops against a stand-in routing node:
# each capture's start and stop reaches the camera door of its own virtual
# channel, and the receiver counts its streams and starts itself as SiMa's
# does for the same captures. The ops are copied out of the patched kernel
# tree the builder made (-k), so the test runs what the Image runs. SiMa's
# ops as shipped are the same file with kernel/patches/ taken off again. The
# tree's files never enter this repository.
#
#   build/test-receiver.sh [TREE]   TREE: the patched kernel tree, by default
#                                   the builder's under /build (run in its container)
set -eu

HERE="$(cd "$(dirname "$0")" && pwd)"
HARNESS="$HERE/../tests/receiver/test-receiver.c"
PATCHES="$HERE/../kernel/patches"
TREE_COMMIT="$(sed -n 's/^TREE_COMMIT="\(.*\)"$/\1/p' "$HERE/builder.sh")"
SIMA_RELEASE="$(sed -n 's/^SIMA_RELEASE="\(.*\)"$/\1/p' "$HERE/builder.sh")"
TREE_DEFAULT="/build/work-sima-${SIMA_RELEASE}/simaai-linux-${TREE_COMMIT}"
RECEIVER_C="drivers/media/platform/simaai/dwc-mipi-csi2.c"
SUBDEV_C="drivers/media/v4l2-core/v4l2-subdev.c"
CC="${CC:-cc}"

case "${1:-}" in
-h|--help)
    sed -n '2,11p' "$0" | sed 's/^# \{0,1\}//'
    exit 0
    ;;
esac
TREE="${1:-$TREE_DEFAULT}"
for f in "$RECEIVER_C" "$SUBDEV_C"; do
    [ -f "$TREE/$f" ] || { echo "error: $TREE/$f: no such file" >&2; exit 1; }
done
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

# Function $1 of file $2, from the line that opens its definition to its closing brace.
function_of() {
    awk -v name="$1" '
        !on && $0 ~ ("^[A-Za-z_][A-Za-z_0-9 ]*[ *]" name "\\(") { on = 1 }
        on { print }
        on && $0 == "}" { exit }' "$2"
}

# SiMa's receiver as shipped: the tree's file with this repository's patches of it taken off.
mkdir -p "$WORK/vendor/$(dirname "$RECEIVER_C")"
cp "$TREE/$RECEIVER_C" "$WORK/vendor/$RECEIVER_C"
for patch in $(ls "$PATCHES"/*.patch | sort -r); do
    grep -q "^+++ b/$RECEIVER_C\$" "$patch" || continue
    [ "$(grep -c '^+++ b/' "$patch")" = 1 ] ||
        { echo "error: $(basename "$patch") patches more than $RECEIVER_C" >&2; exit 1; }
    patch -s -f -R -p1 -F 0 -d "$WORK/vendor" < "$patch" > /dev/null ||
        { echo "error: $TREE/$RECEIVER_C does not carry $(basename "$patch")" >&2; exit 1; }
done

{
    function_of v4l2_subdev_state_xlate_streams "$TREE/$SUBDEV_C"
    for fn in dwc_csi_source_streams dwc_csi_enable_streams dwc_csi_disable_streams; do
        echo
        function_of "$fn" "$TREE/$RECEIVER_C"
    done
} > "$WORK/receiver-ops.inc"
for fn in dwc_csi_enable_streams dwc_csi_disable_streams; do
    function_of "$fn" "$WORK/vendor/$RECEIVER_C"
    echo
done > "$WORK/vendor-ops.inc"
for inc in receiver-ops.inc vendor-ops.inc; do
    grep -q "^static int dwc_csi_enable_streams(" "$WORK/$inc" &&
        grep -q "^static int dwc_csi_disable_streams(" "$WORK/$inc" ||
        { echo "error: $TREE/$RECEIVER_C carries no dwc_csi_enable_streams() and dwc_csi_disable_streams()" >&2; exit 1; }
done

"$CC" -std=gnu11 -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=undefined \
    -Wall -Wno-unused-function -Wno-unused-parameter -I"$WORK" -o "$WORK/test-receiver" "$HARNESS"
ASAN_OPTIONS=detect_leaks=0 "$WORK/test-receiver"
