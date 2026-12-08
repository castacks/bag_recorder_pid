#!/usr/bin/env bash
set -uo pipefail

# Copies the configs of every running deploy into the bag's run
# directory (next to diagnostics/).
#
# How it finds them: deploy.py saves a deploy's configs in
#   <DEPLOY_DATA_ROOT>/<name>/
# and launches it in a tmux session also called <name>. So for each tmux
# session, if a folder with the same name exists, that deploy is running and
# we copy its configs to
#   <LOG_PATH>/configs/<name>/
#
# See the README for what each copied file is.

LOG_PATH="${1:-tmp}"

# Folder everything goes under. Fixed, rather than the routine name ($2) that
# the other log scripts prefix their files with.
OUT_FOLDER="configs"

# Where deploy.py writes each run's data (the "data_folder" field in
# whichever deploy config was used). Override if yours differs.
DEPLOY_DATA_ROOT="${DEPLOY_DATA_ROOT:-/home/tartandriver/workspace/debug}"

# Copy the configs out of one deploy's folder. Only the configs: the folder
# can also hold bags if the deploy used rosbag_record.
copy_configs() {
    local deploy_dir="$1"
    local out_dir="${LOG_PATH}/${OUT_FOLDER}/$(basename "${deploy_dir}")"

    mkdir -p "${out_dir}"
    cp "${deploy_dir}"/*.yaml "${out_dir}/"
    for config_dir in deploy_configs ws_configs; do
        if [ -d "${deploy_dir}/${config_dir}" ]; then
            cp -r "${deploy_dir}/${config_dir}" "${out_dir}/"
        fi
    done
    echo "[deploy_config] copied ${deploy_dir} -> ${out_dir}"

    if [ ! -d "${out_dir}/deploy_configs" ]; then
        echo "[deploy_config] WARNING: ${deploy_dir} has no deploy_configs folder (launched with an older deploy.py?)" >&2
    fi
}

# 1. Copy the configs of every deploy that has a tmux session.
mapfile -t sessions < <(tmux list-sessions -F '#{session_name}' 2>/dev/null)

found_running_deploy=0
for session in "${sessions[@]}"; do
    deploy_dir="${DEPLOY_DATA_ROOT}/${session}"
    if [ -f "${deploy_dir}/tmuxp_config.yaml" ]; then
        copy_configs "${deploy_dir}"
        found_running_deploy=1
    fi
done

# 2. If none was found (e.g. tmux isn't reachable from here), copy the newest
#    deploy's configs instead, since that is most likely the one running.
if [ "${found_running_deploy}" -eq 0 ]; then
    newest_config=$(ls -t "${DEPLOY_DATA_ROOT}"/*/tmuxp_config.yaml 2>/dev/null | head -n1)
    if [ -z "${newest_config}" ]; then
        echo "[deploy_config] no deploy found under ${DEPLOY_DATA_ROOT}" >&2
        exit 0
    fi
    echo "[deploy_config] WARNING: no tmux session matches a deploy under ${DEPLOY_DATA_ROOT}; copying the newest deploy instead" >&2
    copy_configs "$(dirname "${newest_config}")"
fi
