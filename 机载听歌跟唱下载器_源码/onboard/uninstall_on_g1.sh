#!/usr/bin/env bash
set -euo pipefail

SUDO_PW="${SQ_SUDO_PW:-}"
if [ "${1:-}" = "--read-sudo-stdin" ] && [ -z "${SUDO_PW}" ]; then
  IFS= read -r SUDO_PW || true
fi

APP_DIR="$HOME/shiqian_singalong"
SERVICE_NAME="shiqian-singalong.service"
SERVICE_FILE="/etc/systemd/system/${SERVICE_NAME}"

echo "=== 停止并卸载 ${SERVICE_NAME} ==="
run_sudo() {
  if [ -n "${SUDO_PW}" ]; then
    printf '%s\n' "${SUDO_PW}" | sudo -S -p '' "$@"
  else
    sudo -S -p '' "$@"
  fi
}

if ! run_sudo -k true >/dev/null 2>&1; then
  echo "ERROR: sudo 密码验证失败，无法卸载 systemd 服务"
  exit 1
fi

run_sudo systemctl stop "${SERVICE_NAME}" 2>/dev/null || true
run_sudo systemctl disable "${SERVICE_NAME}" 2>/dev/null || true
run_sudo rm -f "${SERVICE_FILE}"
run_sudo systemctl daemon-reload
rm -rf "${APP_DIR}"
echo "UNINSTALL_OK"
