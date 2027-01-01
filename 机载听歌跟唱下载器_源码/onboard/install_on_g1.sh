#!/usr/bin/env bash
set -euo pipefail

SUDO_PW="${SQ_SUDO_PW:-}"
if [ "${1:-}" = "--read-sudo-stdin" ] && [ -z "${SUDO_PW}" ]; then
  IFS= read -r SUDO_PW || true
fi

run_sudo() {
  if [ -n "${SUDO_PW}" ]; then
    printf '%s\n' "${SUDO_PW}" | sudo -S -p '' "$@"
  else
    sudo -S -p '' "$@"
  fi
}

APP_DIR="$HOME/shiqian_singalong"
SERVICE_NAME="shiqian-singalong.service"
SERVICE_FILE="/etc/systemd/system/${SERVICE_NAME}"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

echo "=== [1/5] 安装路径: ${APP_DIR} ==="
mkdir -p "${APP_DIR}"
if [ "${SCRIPT_DIR}" != "${APP_DIR}" ]; then
  cp -a "${SCRIPT_DIR}/." "${APP_DIR}/"
fi
chmod +x "${APP_DIR}"/*.sh "${APP_DIR}"/*.py 2>/dev/null || true

echo "=== [2/5] 检测带 cyclonedds 的 Python 解释器 ==="
FOUND_PY=""
CHECKED=""
CANDIDATES=(
  "/usr/bin/python3"
  "/usr/local/bin/python3"
)
while IFS= read -r p; do
  [ -n "$p" ] && CANDIDATES+=("$p")
done < <(find "$HOME/miniconda3/envs" "$HOME/anaconda3/envs" "/opt/conda/envs" "$HOME" -maxdepth 4 -type f \( -name "python3" -o -name "python" \) 2>/dev/null | grep -E '/bin/python3?$' | sort -u || true)

for PY in "${CANDIDATES[@]}"; do
  [ -x "$PY" ] || continue
  CHECKED="${CHECKED}\n  - ${PY}"
  if PYTHONPATH="${APP_DIR}/vendor" "$PY" -c "import sys; assert sys.version_info >= (3, 8); import cyclonedds, unitree_sdk2py" >/dev/null 2>&1; then
    FOUND_PY="$PY"
    break
  fi
done

if [ -z "${FOUND_PY}" ]; then
  echo "ERROR: 未在机器人上找到已安装 cyclonedds 的 Python 3.8+ 解释器！"
  echo -e "已检查：${CHECKED}"
  echo "系统内 libddsc.so 位置（如有）："
  find /usr /opt "$HOME" -maxdepth 6 -name "libddsc.so*" 2>/dev/null || true
  exit 1
fi
echo "已选中 Python: ${FOUND_PY}"
"${FOUND_PY}" --version

echo "=== [3/5] 校验 ARM64 Vosk 动态库与中文模型 ==="
PYTHONPATH="${APP_DIR}/vendor:${APP_DIR}" "${FOUND_PY}" -c "
import sys
sys.path.insert(0, '${APP_DIR}')
import vosk_ctypes
vosk_ctypes.SetLogLevel(-1)
m = vosk_ctypes.Model('${APP_DIR}/models/vosk-model-small-cn-0.22')
r = vosk_ctypes.KaldiRecognizer(m, 16000.0)
print('VOSK_AARCH64_OK')
"

echo "=== [4/5] 写入并启用开机自启服务 ${SERVICE_NAME} ==="
if ! run_sudo -k true >/dev/null 2>&1; then
  echo "ERROR: sudo 密码验证失败，无法安装 systemd 服务"
  exit 1
fi

TMP_SVC="/tmp/${SERVICE_NAME}.$$"
cat > "${TMP_SVC}" <<EOF
[Unit]
Description=Shiqian G1 Onboard Sing-Along and Arm-Dance Service
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=${USER}
WorkingDirectory=${APP_DIR}
Environment=PYTHONPATH=${APP_DIR}/vendor
Environment=PYTHONUNBUFFERED=1
ExecStart=${FOUND_PY} -u ${APP_DIR}/singalong_daemon.py
Restart=always
RestartSec=3
StandardOutput=journal
StandardError=journal

[Install]
WantedBy=multi-user.target
EOF

run_sudo cp "${TMP_SVC}" "${SERVICE_FILE}"
rm -f "${TMP_SVC}"
run_sudo systemctl daemon-reload
run_sudo systemctl enable "${SERVICE_NAME}"
run_sudo systemctl restart "${SERVICE_NAME}"

echo "=== [5/5] 检查服务状态 ==="
sleep 2
systemctl is-active "${SERVICE_NAME}"
journalctl -u "${SERVICE_NAME}" -n 15 --no-pager || true
echo "INSTALL_OK"
