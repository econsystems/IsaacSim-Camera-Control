#!/usr/bin/env bash
# Launch Isaac Sim with the ROS 2 libraries its bridge needs.
#
# The ROS 2 bridge needs ROS 2 libraries on LD_LIBRARY_PATH before Isaac Sim starts (it
# cannot be set from inside the process). This script uses the libraries Isaac Sim ships
# (exts/isaacsim.ros2.core/<distro>/lib), so nothing has to be installed. A sourced system
# ROS 2 works only if its Python matches Kit's (Humble's 3.10 does not match Kit 6.0.1's 3.12).
#
# USAGE
#     ./isaac-sim-with-ros.sh                       # bundled distro that fits this OS
#     ROS_DOMAIN_ID=7 ./isaac-sim-with-ros.sh        # publish on domain 7
#     ROS_DISTRO=humble ./isaac-sim-with-ros.sh      # match a Humble machine elsewhere
#     ISAACSIM_PATH=~/isaacsim_6.0.1 ./isaac-sim-with-ros.sh
# Anything after the script name is passed on to isaac-sim.sh.
#
# WATCHING FROM ANOTHER MACHINE. Three things must agree or you will see no topics:
#   * ROS_DOMAIN_ID -- set it here, and the same value in the window's Domain ID field
#     (the field defaults to this variable) and in the shell running `ros2`
#   * RMW_IMPLEMENTATION -- rmw_fastrtps_cpp on both ends
#   * the ROS distro -- pick the bundled one that matches the other machine
# The two machines also need plain network reach with DDS discovery (multicast) allowed
# between them.
set -euo pipefail

err() { printf '\n[ERROR] %s\n' "$*" >&2; }
info() { printf '[INFO] %s\n' "$*"; }

# ── which Isaac Sim ──────────────────────────────────────────────────────────
# Installs do not share extsUser, so with several the choice is asked for, not guessed.
EXT_NAME="econ.camera.control"
CANDIDATES=()
if [ -n "${ISAACSIM_PATH:-}" ]; then
    CANDIDATES+=("${ISAACSIM_PATH}")
else
    for cand in "${HOME}"/isaacsim* "${HOME}"/*/isaacsim* /opt/isaacsim*; do
        [ -x "${cand}/isaac-sim.sh" ] && CANDIDATES+=("$(cd "${cand}" && pwd -P)")
    done
fi
if [ ${#CANDIDATES[@]} -eq 0 ]; then
    err "No Isaac Sim found. Set ISAACSIM_PATH to the folder holding isaac-sim.sh."
    exit 1
fi

isaac_version() { { head -c 60 "$1/VERSION" 2>/dev/null || true; } | cut -d+ -f1 | tr -d '\n'; }

if [ ${#CANDIDATES[@]} -eq 1 ]; then
    ISAACSIM_PATH="${CANDIDATES[0]}"
else
    printf '\nSeveral Isaac Sim installs found:\n\n'
    with_ext=()
    for i in "${!CANDIDATES[@]}"; do
        mark=""
        if [ -d "${CANDIDATES[$i]}/extsUser/${EXT_NAME}" ]; then
            mark="   [${EXT_NAME} installed]"
            with_ext+=("${CANDIDATES[$i]}")
        fi
        printf '  %d) %-46s %s%s\n' "$((i + 1))" "${CANDIDATES[$i]}" \
            "$(isaac_version "${CANDIDATES[$i]}")" "${mark}"
    done
    printf '\n'
    if [ -t 0 ]; then
        printf 'Which one? [1-%d] ' "${#CANDIDATES[@]}"
        read -r choice
        case "${choice}" in
            ''|*[!0-9]*) err "Not a number."; exit 1 ;;
        esac
        [ "${choice}" -ge 1 ] && [ "${choice}" -le ${#CANDIDATES[@]} ] \
            || { err "Out of range."; exit 1; }
        ISAACSIM_PATH="${CANDIDATES[$((choice - 1))]}"
    elif [ ${#with_ext[@]} -eq 1 ]; then
        ISAACSIM_PATH="${with_ext[0]}"
        info "Nothing to ask with (no terminal); the only install carrying ${EXT_NAME} is"
        info "${ISAACSIM_PATH}. Set ISAACSIM_PATH to override."
    else
        err "Several installs and no way to ask. Set ISAACSIM_PATH to the one you want."
        exit 1
    fi
fi
if [ ! -x "${ISAACSIM_PATH}/isaac-sim.sh" ]; then
    err "No isaac-sim.sh in ${ISAACSIM_PATH}."
    exit 1
fi
if [ ! -d "${ISAACSIM_PATH}/extsUser/${EXT_NAME}" ]; then
    err "${EXT_NAME} is NOT installed in ${ISAACSIM_PATH}."
    err "Run ./build.sh with ISAACSIM_PATH=${ISAACSIM_PATH} first, or the window will not"
    err "appear and no camera will be namespaced."
    exit 1
fi

# ── which bundled ROS 2 ──────────────────────────────────────────────────────
# Ubuntu 24.04 (noble) pairs with Jazzy, 22.04 (jammy) with Humble. Isaac ships both; the
# one built for this OS is the one whose system libraries actually resolve.
CORE="${ISAACSIM_PATH}/exts/isaacsim.ros2.core"
if [ -z "${ROS_DISTRO:-}" ]; then
    codename="$( . /etc/os-release 2>/dev/null && echo "${VERSION_CODENAME:-}" )"
    case "${codename}" in
        noble)  ROS_DISTRO=jazzy  ;;
        jammy)  ROS_DISTRO=humble ;;
        *)      ROS_DISTRO=""     ;;
    esac
    if [ -z "${ROS_DISTRO}" ] || [ ! -d "${CORE}/${ROS_DISTRO}/lib" ]; then
        for d in jazzy humble; do
            [ -d "${CORE}/${d}/lib" ] && { ROS_DISTRO="${d}"; break; }
        done
    fi
fi
if [ ! -d "${CORE}/${ROS_DISTRO:-none}/lib" ]; then
    err "No bundled ROS 2 libraries under ${CORE}. Looked for jazzy and humble."
    exit 1
fi

# ── expose ONLY the libraries the system does not already provide ────────────
# Putting the whole bundled directory on LD_LIBRARY_PATH would replace system libraries
# (libcrypto, libssl, libtinyxml2) that the renderer and driver load, and crash Kit. So only
# the bundled libraries the system does not already provide are linked into a directory of
# symlinks.
CACHE="${XDG_CACHE_HOME:-${HOME}/.cache}/econ-camera-control/ros-libs/${ROS_DISTRO}"
SRC="${CORE}/${ROS_DISTRO}/lib"
LDCONFIG="$(command -v ldconfig || echo /sbin/ldconfig)"

rebuild=1
if [ -d "${CACHE}" ] && [ -f "${CACHE}/.stamp" ]; then
    [ "$(cat "${CACHE}/.stamp" 2>/dev/null)" = "$(stat -c %Y "${SRC}" 2>/dev/null)" ] && rebuild=0
fi
if [ "${rebuild}" = "1" ]; then
    rm -rf "${CACHE}"
    mkdir -p "${CACHE}"
    system_sonames="$("${LDCONFIG}" -p 2>/dev/null | awk '{print $1}' | sort -u)"
    skipped=0
    linked=0
    for so in "${SRC}"/*.so*; do
        [ -e "${so}" ] || continue
        base="$(basename "${so}")"
        if printf '%s\n' "${system_sonames}" | grep -qx "${base}"; then
            skipped=$((skipped + 1))          # the system has it: let the loader win
            continue
        fi
        ln -sf "${so}" "${CACHE}/${base}"
        linked=$((linked + 1))
    done
    stat -c %Y "${SRC}" > "${CACHE}/.stamp" 2>/dev/null || true
    info "ROS libraries: ${linked} linked, ${skipped} left to the system (${CACHE})"
fi

# ── never start on top of another Kit ────────────────────────────────────────
# Starting while another Kit process still holds the GPU crashes the new one in the driver,
# so wait for any running Kit to exit first.
if command -v pgrep >/dev/null 2>&1; then
    waited=0
    while pgrep -x kit >/dev/null 2>&1; do
        [ "${waited}" -eq 0 ] && info "Another Isaac Sim is still running; waiting for it to exit..."
        if [ "${waited}" -ge 60 ]; then
            err "An Isaac Sim (kit) process is still running after 60 s."
            err "Close it, or: pkill -x kit   -- then run this again."
            exit 1
        fi
        sleep 2
        waited=$((waited + 2))
    done
    # the driver needs some seconds after the process has exited
    if [ "${waited}" -gt 0 ]; then
        info "It exited; giving the GPU ${GPU_SETTLE:-20} s to settle."
        sleep "${GPU_SETTLE:-20}"
    fi
fi

export ROS_DISTRO
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}:${CACHE}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

info "Isaac Sim   : ${ISAACSIM_PATH}"
info "ROS 2       : bundled ${ROS_DISTRO} (${CORE}/${ROS_DISTRO}/lib)"
info "RMW / domain: ${RMW_IMPLEMENTATION} / ${ROS_DOMAIN_ID}"
info "To see the topics from another terminal you still need a ros2 CLI, and it must use"
info "the same RMW and ROS_DOMAIN_ID. Do NOT source that install into this one."

# ── start it, and forgive ONE driver crash on the way up ─────────────────────
# On some machines (seen on DGX Spark) the driver occasionally crashes Isaac Sim in its first
# seconds; one automatic retry covers it.
#
# So: if it dies within STARTUP_GRACE seconds, say what happened and try once more. A crash
# AFTER that is a real one and is left alone -- an app that keeps dying should not be
# restarted under you.
STARTUP_GRACE="${STARTUP_GRACE:-45}"
RETRIES="${ISAAC_STARTUP_RETRIES:-1}"
attempt=0
while : ; do
    started="$(date +%s)"
    set +e
    "${ISAACSIM_PATH}/isaac-sim.sh" "$@"
    rc=$?
    set -e
    ran=$(( $(date +%s) - started ))
    if [ "${rc}" -eq 0 ] || [ "${ran}" -ge "${STARTUP_GRACE}" ] || [ "${attempt}" -ge "${RETRIES}" ]; then
        exit "${rc}"
    fi
    attempt=$((attempt + 1))
    err "Isaac Sim died ${ran}s in (exit ${rc})."
    err "That is a known driver crash at startup on some machines, not your scene."
    info "Retrying (${attempt} of ${RETRIES})..."
    sleep 5
done
