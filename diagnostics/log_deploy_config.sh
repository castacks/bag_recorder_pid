#!/usr/bin/env bash
set -uo pipefail

# One-shot: copies the configs deploy.py saved for every deploy that is
# currently running into the bag's diagnostics dir, one subdir per deploy:
#
#   <prefix>/<deploy session>/tmuxp_config.yaml            actual commands/args/delays run
#                                                          (after merging in the registry
#                                                          and global params)
#   <prefix>/<deploy session>/deploy_config_raw.yaml       the deploy config as written
#   <prefix>/<deploy session>/deploy_config_expanded.yaml  ...with every yaml it points to
#                                                          (and every !include) expanded
#   <prefix>/<deploy session>/sub_configs/<key path>.yaml  each yaml the deploy config
#                                                          points to, expanded, on its own
#
# "Currently running" = has a live tmux session. deploy.py names its tmux
# session after its run directory, so each live session maps straight to the
# directory holding its configs. This matters because several deploys usually
# run at once (e.g. perception drivers + an autonomy stack), and the bag
# should carry all of them, not just whichever was launched last.
#
# If no live session matches (tmux not reachable from here, session renamed,
# ...), falls back to the most recently written run directory.
# No matching stop_log needed.

LOG_PATH="${1:-tmp}"

# Routine name from the config names the directory everything goes under.
PREFIX="${2:-deploy_config}"

# Where deploy.py writes each run's data (the "data_folder" field in
# whichever deploy config was used). Override if yours differs.
DEPLOY_DATA_ROOT="${DEPLOY_DATA_ROOT:-/home/tartandriver/workspace/debug}"

OUT_DIR="${LOG_PATH}/${PREFIX}"

# Copy one deploy run directory's configs (and only its configs -- the run
# directory can also hold bags from rosbag_record).
copy_run() {
    local run_dir="$1"
    local dst
    dst="${OUT_DIR}/$(basename "${run_dir}")"
    mkdir -p "${dst}"

    local copied=0
    local f
    for f in "${run_dir}"/*.yaml; do
        [ -f "${f}" ] || continue
        cp "${f}" "${dst}/" && copied=$((copied + 1))
    done
    if [ -d "${run_dir}/sub_configs" ]; then
        cp -r "${run_dir}/sub_configs" "${dst}/" && copied=$((copied + 1))
    fi
    echo "[deploy_config] copied ${run_dir} -> ${dst}"

    # Runs deployed by an older deploy.py only have tmuxp_config.yaml and an
    # expanded deploy_config.yaml -- say so rather than leaving a quiet gap.
    if [ ! -f "${dst}/deploy_config_raw.yaml" ] || [ ! -f "${dst}/deploy_config_expanded.yaml" ]; then
        echo "[deploy_config] WARNING: ${run_dir} has no deploy_config_raw.yaml/deploy_config_expanded.yaml (deployed with an older tartandriver_deploy?)" >&2
    fi
}

n_copied=0
while IFS= read -r session; do
    [ -n "${session}" ] || continue
    run_dir="${DEPLOY_DATA_ROOT}/${session}"
    if [ -f "${run_dir}/tmuxp_config.yaml" ]; then
        copy_run "${run_dir}"
        n_copied=$((n_copied + 1))
    fi
done < <(tmux list-sessions -F '#{session_name}' 2>/dev/null)

if [ "${n_copied}" -eq 0 ]; then
    latest=$(find "${DEPLOY_DATA_ROOT}" -maxdepth 2 -name tmuxp_config.yaml -printf '%T@ %p\n' 2>/dev/null | sort -rn | head -n1 | cut -d' ' -f2-)
    if [ -z "${latest}" ]; then
        echo "[deploy_config] no tmuxp_config.yaml found under ${DEPLOY_DATA_ROOT}" >&2
        exit 0
    fi
    echo "[deploy_config] WARNING: no live tmux session matches a deploy under ${DEPLOY_DATA_ROOT}; falling back to the most recent one" >&2
    copy_run "$(dirname "${latest}")"
fi
