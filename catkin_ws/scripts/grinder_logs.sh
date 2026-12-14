# Shared log directory for one stack launch.
configure_grinder_logs() {
  local workspace prefix="$2"
  workspace="$(cd "$1" && pwd)" || return
  mkdir -p "${workspace}/logs" || return
  LOG_DIR="$(mktemp -d "${workspace}/logs/${prefix}_$(date +%Y%m%d_%H%M%S)_XXXXXX")" || return
  export ROS_LOG_DIR="${LOG_DIR}"
  export GRINDER_RUN_LOG_DIR="${LOG_DIR}"
  GRINDER_LOG_WRITER="${workspace}/src/grinder_chassis_driver/src/grinder_chassis_driver/raw_log.py"
  # Keep the marker locked until the launcher and its inherited writers exit.
  exec 6>"${LOG_DIR}/.grinder-log-session"
  flock -x 6 || return
  python3 "${workspace}/scripts/maintain_grinder_logs.py" "${LOG_DIR}" 6>&- &
  disown "$!" || true
}
