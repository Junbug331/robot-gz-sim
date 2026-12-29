#!/usr/bin/env bash
# Fast two-layer release builder and distributor for robot-gz-sim.
#
# Base images (built & pushed once per package_versions.env + transport-patch digest):
#   ${BASE_REPO}:base-runtime-<hash10>   (Ubuntu + ROS 2 Lyrical + Gazebo Jetty + iproute2 + jetty_demo assets)
#   ${BASE_REPO}:base-builder-<hash10>   (runtime_base + compilers + dev headers + patched libgz-transport)
#
# Release images (built in ~45 s on top of the frozen base images, delta-pushed & delta-pulled):
#   ${RELEASE_REPO}:<sha7>
#   ${RELEASE_REPO}:release-<YYYYMMDD>-<sha7>
#   ${RELEASE_REPO}:latest
#
# Usage:
#   ./scripts/release_image.sh --build-base [--push] [--jobs 8]
#   ./scripts/release_image.sh [--push] [--rollout "host1,host2"] [--jobs 8] [--allow-dirty]
#   ./scripts/release_image.sh --print-base-tags
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

BASE_REPO="${GAZEBO_SIM_BASE_REPO:-ghcr.io/junbug331/gazebo_sim}"
RELEASE_REPO="${GAZEBO_SIM_RELEASE_REPO:-ghcr.io/junbug331/gazebo_sim}"
BUILD_JOBS="${BUILD_JOBS:-8}"
BUILD_BASE=0
DO_PUSH=0
ALLOW_DIRTY=0
PRINT_ONLY=0
NO_LATEST=0
ROLLOUT_HOSTS=""
GIT_SHA_ARG=""

usage() {
    cat <<'EOF'
Usage: ./scripts/release_image.sh [options]

Options:
  --build-base          Build the frozen runtime_release_base and builder_base images
                        (only needed when docker/package_versions.env or transport patch changes).
  --push                Push built image(s) to the configured registry (default: ghcr.io/junbug331/gazebo_sim).
  --rollout <csv>       Comma-separated SSH hosts to pull the pushed release image onto
                        (also updates :latest unless --no-latest is set; leaves pinned gate tags untouched).
  --jobs <N>            Parallel build jobs passed to BUILD_JOBS (default: 8).
  --base-repo <repo>    Base image repository (default: ghcr.io/junbug331/gazebo_sim).
  --release-repo <repo> Release image repository (default: ghcr.io/junbug331/gazebo_sim).
  --no-latest           Do not move the :latest tag.
  --allow-dirty         Allow building with uncommitted working-tree edits.
  --print-base-tags     Print computed base image tags and exit 0.
  -h, --help            Show this help message.
EOF
}

while [ $# -gt 0 ]; do
    case "$1" in
        --build-base) BUILD_BASE=1; shift ;;
        --push) DO_PUSH=1; shift ;;
        --rollout) ROLLOUT_HOSTS="${2:?--rollout requires comma-separated host list}"; shift 2 ;;
        --jobs) BUILD_JOBS="${2:?--jobs requires integer}"; shift 2 ;;
        --base-repo) BASE_REPO="${2:?--base-repo requires repo}"; shift 2 ;;
        --release-repo) RELEASE_REPO="${2:?--release-repo requires repo}"; shift 2 ;;
        --no-latest) NO_LATEST=1; shift ;;
        --git-sha) GIT_SHA_ARG="${2:?--git-sha requires sha}"; shift 2 ;;
        --allow-dirty) ALLOW_DIRTY=1; shift ;;
        --print-base-tags) PRINT_ONLY=1; shift ;;
        -h|--help) usage; exit 0 ;;
        *) echo "[release_image] Unknown option: $1" >&2; usage >&2; exit 2 ;;
    esac
done

BASE_HASH="$(cat \
    "${SIM_DIR}/docker/package_versions.env" \
    "${SIM_DIR}/docker/patches/gz_transport_15_2_0_connect_routing_id.patch" \
    | sha256sum | cut -c1-10)"
RUNTIME_BASE_TAG="${BASE_REPO}:base-runtime-${BASE_HASH}"
BUILDER_BASE_TAG="${BASE_REPO}:base-builder-${BASE_HASH}"

if [ "${PRINT_ONLY}" -eq 1 ]; then
    echo "BASE_HASH=${BASE_HASH}"
    echo "RUNTIME_BASE_TAG=${RUNTIME_BASE_TAG}"
    echo "BUILDER_BASE_TAG=${BUILDER_BASE_TAG}"
    exit 0
fi

if [ "${ALLOW_DIRTY}" -eq 0 ] && [ -d "${SIM_DIR}/.git" ] && [ -n "$(git -C "${SIM_DIR}" status --porcelain)" ]; then
    echo "[release_image] REFUSED: working tree is dirty; commit changes first or pass --allow-dirty" >&2
    exit 2
fi

if [ -n "${GIT_SHA_ARG}" ]; then
    GIT_SHA_FULL="${GIT_SHA_ARG}"
    GIT_SHA7="${GIT_SHA_ARG:0:7}"
else
    GIT_SHA_FULL="$(git -C "${SIM_DIR}" rev-parse HEAD)"
    GIT_SHA7="$(git -C "${SIM_DIR}" rev-parse --short=7 HEAD)"
fi
DATE_STAMP="$(date +%Y%m%d)"
SHA_TAG="${RELEASE_REPO}:${GIT_SHA7}"
REL_TAG="${RELEASE_REPO}:release-${DATE_STAMP}-${GIT_SHA7}"
LATEST_TAG="${RELEASE_REPO}:latest"

export DOCKER_BUILDKIT=1

if [ "${BUILD_BASE}" -eq 1 ]; then
    echo "[release_image] Building base images for hash ${BASE_HASH}..."
    docker build --progress=plain \
        --target runtime_release_base \
        -f "${SIM_DIR}/docker/Dockerfile" \
        -t "${RUNTIME_BASE_TAG}" \
        "${SIM_DIR}"
    docker build --progress=plain \
        --target builder_base \
        -f "${SIM_DIR}/docker/Dockerfile" \
        --build-arg "BUILD_JOBS=${BUILD_JOBS}" \
        -t "${BUILDER_BASE_TAG}" \
        "${SIM_DIR}"
    if [ "${DO_PUSH}" -eq 1 ]; then
        echo "[release_image] Pushing base images to registry..."
        docker push "${RUNTIME_BASE_TAG}"
        docker push "${BUILDER_BASE_TAG}"
    fi
    echo "[release_image] Base images ready: ${RUNTIME_BASE_TAG} and ${BUILDER_BASE_TAG}"
    exit 0
fi

echo "[release_image] Building release ${SHA_TAG} (${REL_TAG}) on base ${BASE_HASH}..."
TAG_ARGS=(-t "${SHA_TAG}" -t "${REL_TAG}")
if [ "${NO_LATEST}" -eq 0 ]; then
    TAG_ARGS+=(-t "${LATEST_TAG}")
fi

MODEL_FP="$(cd "${SIM_DIR}" && find models -maxdepth 2 -type f \( -name 'model.yaml' -o -name '*.urdf.xacro' \) | LC_ALL=C sort | xargs sha256sum | awk '{printf "%s%s=%s", (NR>1?";":""), $2, $1}')"

docker build --progress=plain \
    -f "${SIM_DIR}/docker/Dockerfile" \
    --build-arg "BUILDER_BASE_IMAGE=${BUILDER_BASE_TAG}" \
    --build-arg "RUNTIME_BASE_IMAGE=${RUNTIME_BASE_TAG}" \
    --build-arg "BUILD_JOBS=${BUILD_JOBS}" \
    --build-arg "GAZEBO_SIM_GIT_SHA=${GIT_SHA_FULL}" \
    --build-arg "GAZEBO_SIM_MODEL_FP=${MODEL_FP}" \
    "${TAG_ARGS[@]}" \
    "${SIM_DIR}"

if [ "${DO_PUSH}" -eq 1 ]; then
    echo "[release_image] Pushing release tags to registry..."
    docker push "${SHA_TAG}"
    docker push "${REL_TAG}"
    if [ "${NO_LATEST}" -eq 0 ]; then
        docker push "${LATEST_TAG}"
    fi
fi

if [ -n "${ROLLOUT_HOSTS}" ]; then
    if [ "${DO_PUSH}" -ne 1 ]; then
        echo "[release_image] REFUSED: --rollout requires --push so remote hosts can docker pull ${SHA_TAG}" >&2
        exit 2
    fi
    IFS=',' read -r -a _hosts <<< "${ROLLOUT_HOSTS}"
    for _h in "${_hosts[@]}"; do
        _h="${_h// /}"
        [ -z "${_h}" ] && continue
        echo "[release_image] Pulling ${SHA_TAG} on ${_h}..."
        if [ "${_h}" = "localhost" ] || [ "${_h}" = "$(hostname)" ]; then
            docker pull "${SHA_TAG}"
            docker tag "${SHA_TAG}" "${REL_TAG}"
            [ "${NO_LATEST}" -eq 0 ] && docker tag "${SHA_TAG}" "${LATEST_TAG}"
        else
            if [ "${NO_LATEST}" -eq 0 ]; then
                ssh "${_h}" "docker pull '${SHA_TAG}' && docker tag '${SHA_TAG}' '${REL_TAG}' && docker tag '${SHA_TAG}' '${LATEST_TAG}'"
            else
                ssh "${_h}" "docker pull '${SHA_TAG}' && docker tag '${SHA_TAG}' '${REL_TAG}'"
            fi
        fi
    done
fi

echo "[release_image] DONE: ${SHA_TAG} (${REL_TAG})"
