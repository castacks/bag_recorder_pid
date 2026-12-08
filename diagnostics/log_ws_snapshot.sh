#!/usr/bin/env bash
set -uo pipefail

# Saves the state of the workspace's code (which commit every repo
# is on, plus every uncommitted change) by running scripts/ws_snapshot.sh.
# No matching stop_log needed.

LOG_PATH="${1:-tmp}"
mkdir -p "${LOG_PATH}"
LOG_PATH="$(cd "${LOG_PATH}" && pwd)"

# names the folder the snapshot goes in.
PREFIX="${2:-ws_snapshot}"

WS_DIR="${TARTANDRIVER_HOME:-${HOME}/tartandriver_ws}"

# Skip untracked files we don't care about
WS_SNAPSHOT_EXCLUDES="${WS_SNAPSHOT_EXCLUDES:-rviz .* *.tif *.tiff *.png *.jpg *.jpeg *.mp4 *.pt *.pth *.onnx *.engine *.npy *.npz *.pcd *.mcap *.db3 *.bag}"

SNAPSHOT_SCRIPT="${WS_DIR}/scripts/ws_snapshot.sh"
if [ ! -x "${SNAPSHOT_SCRIPT}" ]; then
    echo "[ws_snapshot] ${SNAPSHOT_SCRIPT} not found or not executable" >&2
    exit 0
fi

exclude_args=()
set -f  # keep the patterns as written rather than matching them to files here
for pattern in ${WS_SNAPSHOT_EXCLUDES}; do
    exclude_args+=( -x "${pattern}" )
done
set +f

# ws_snapshot.sh picks its own folder name (snapshot_tartandriver_ws_<time>),
# so let it write into a scratch folder, then move the result to <PREFIX>.
scratch_dir="${LOG_PATH}/.${PREFIX}_scratch"
rm -rf "${scratch_dir}"
mkdir -p "${scratch_dir}"

# ws_snapshot.sh snapshots whichever git repo it is run from
if (cd "${WS_DIR}" && "${SNAPSHOT_SCRIPT}" -y "${exclude_args[@]}" "${scratch_dir}") > "${LOG_PATH}/${PREFIX}.log" 2>&1; then
    rm -rf "${LOG_PATH:?}/${PREFIX}"
    mv "${scratch_dir}"/snapshot_tartandriver_ws_* "${LOG_PATH}/${PREFIX}"
    mv "${LOG_PATH}/${PREFIX}.log" "${LOG_PATH}/${PREFIX}/snapshot.log"
    echo "[ws_snapshot] saved ${WS_DIR} -> ${LOG_PATH}/${PREFIX}"
else
    echo "[ws_snapshot] WARNING: snapshot of ${WS_DIR} failed, see ${LOG_PATH}/${PREFIX}.log" >&2
fi
rm -rf "${scratch_dir}"
