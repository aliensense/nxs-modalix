#!/usr/bin/env bash
# The gate of a release tag. A package's tag is <release>+nxs<M.N.P>, with
# rc<n> after it for a candidate: <release> is the SiMa release builder.sh
# builds for, and M.N.P the NXS version of the vendored map header. A
# candidate's package carries the same version as the release's,
# <release>+nxs<M.N.P>-<revision>. Any other tag exits 1.
#
# It prints the lines the workflows append to GITHUB_ENV:
#   RELEASE=<release>               the name of the package's files
#   VERSION=<release>+nxs<M.N.P>    the changelog section of the release body
#   PRERELEASE=true|false           true for a candidate
#
#   build/release-tag.sh TAG
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILDER="${REPO_DIR}/build/builder.sh"
MAP_HEADER="${REPO_DIR}/nxs-csi2/drivers/media/i2c/nxs-csi2-map.h"

usage() {
    echo "usage: $(basename "$0") TAG"
    echo "Exits 0 and prints RELEASE, VERSION and PRERELEASE for a tag <release>+nxs<M.N.P>[rc<n>] of this tree."
}

case "${1:-}" in
    -h|--help) usage; exit 0 ;;
esac
[ $# -eq 1 ] || { usage >&2; exit 2; }
tag="$1"

release="$(sed -n 's/^SIMA_RELEASE="\(.*\)"$/\1/p' "${BUILDER}")"
nxs="$(sed -n 's/^#define[[:space:]]\{1,\}NXS_VERSION[[:space:]]\{1,\}"\([0-9]\{1,\}\.[0-9]\{1,\}\.[0-9]\{1,\}\)"$/\1/p' "${MAP_HEADER}")"
[ -n "${release}" ] || { echo "::error::${BUILDER} names no SIMA_RELEASE" >&2; exit 1; }
[ -n "${nxs}" ] || { echo "::error::${MAP_HEADER} names no NXS_VERSION M.N.P" >&2; exit 1; }

version="${release}+nxs${nxs}"
# The quoted part matches as written: its dots and its plus are literal.
if [[ ! "${tag}" =~ ^"${version}"(rc[1-9][0-9]*)?$ ]]; then
    echo "::error::tag ${tag} is not ${version} or ${version}rc<n>, the package this tree builds" >&2
    exit 1
fi

echo "RELEASE=${release}"
echo "VERSION=${version}"
if [ -n "${BASH_REMATCH[1]}" ]; then
    echo "PRERELEASE=true"
else
    echo "PRERELEASE=false"
fi
