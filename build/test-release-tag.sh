#!/usr/bin/env bash
# release-tag.sh over the tags of this tree's package: the release, its
# candidates, and the forms it refuses. The SiMa release and the NXS version
# come from builder.sh and the map header, as the gate reads them.
#
#   build/test-release-tag.sh
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
GATE="${HERE}/release-tag.sh"
BUILDER="${HERE}/builder.sh"
MAP_HEADER="${HERE}/../nxs-csi2/drivers/media/i2c/nxs-csi2-map.h"
failures=0

case "${1:-}" in
    -h|--help) sed -n '2,6p' "$0"; exit 0 ;;
esac

release="$(sed -n 's/^SIMA_RELEASE="\(.*\)"$/\1/p' "${BUILDER}")"
nxs="$(sed -n 's/^#define[[:space:]]\{1,\}NXS_VERSION[[:space:]]\{1,\}"\([0-9.]\{1,\}\)"$/\1/p' "${MAP_HEADER}")"
minor="$(echo "${nxs}" | cut -d. -f2)"
# Another NXS version of the same MAJOR: the one before, or after a MINOR of 0.
other="$(echo "${nxs}" | cut -d. -f1).$(( minor > 0 ? minor - 1 : minor + 1 )).$(echo "${nxs}" | cut -d. -f3)"
version="${release}+nxs${nxs}"

fail() {
    echo "FAIL: $*"
    failures=$((failures + 1))
}

# A tag the gate takes, and the PRERELEASE line it prints.
takes() {
    local out
    if ! out="$("${GATE}" "$1" 2>/dev/null)"; then
        fail "$1 is refused"
        return
    fi
    [ "${out}" = "$(printf 'RELEASE=%s\nVERSION=%s\nPRERELEASE=%s' "${release}" "${version}" "$2")" ] \
        || fail "$1 prints '${out}'"
    echo "takes   $1 (PRERELEASE=$2)"
}

refuses() {
    if "${GATE}" "$1" >/dev/null 2>&1; then
        fail "$1 is taken"
        return
    fi
    echo "refuses $1"
}

takes "${version}" false
takes "${version}rc1" true
takes "${version}rc12" true
refuses "${release}"
refuses "${release}+nxs${other}"
refuses "${release}+nxs${other}rc1"
refuses "${version}-rc1"
refuses "${version}rc"
refuses "${version}rc0"
refuses "${version}rc1x"
refuses "${version}final"
refuses "${version}-1"
refuses "${release}.1+nxs${nxs}"
refuses "9${version}"
refuses "${release}+nxs${nxs}.1"
refuses "${release}xnxs${nxs}"
refuses "$(echo "${release}" | tr . x)+nxs${nxs}"
refuses "v${version}"

if [ "${failures}" -ne 0 ]; then
    echo "${failures} checks failed"
    exit 1
fi
echo "test-release-tag: every check passed"
