#!/bin/bash
# M1 SSH反向隧道 — 保持公网服务器能访问本地 control_server
REMOTE_HOST="admin@39.105.71.173"
REMOTE_PORT=8001
LOCAL_PORT=8001

export SSHPASS="YOUR_SSH_PASSWORD_HERE"  # 部署前请修改

while true; do
    echo "[$(date)] 建立隧道: $REMOTE_HOST:$REMOTE_PORT → localhost:$LOCAL_PORT"
    sshpass -e /usr/bin/autossh -M 0 -N \
        -o "ServerAliveInterval=30" \
        -o "ServerAliveCountMax=3" \
        -o "StrictHostKeyChecking=no" \
        -o "ExitOnForwardFailure=yes" \
        -R 0.0.0.0:8001:localhost:8001 \
        -R 0.0.0.0:9090:localhost:9090 \
        "$REMOTE_HOST"
    echo "[$(date)] 隧道断开，5秒后重连..."
    sleep 5
done
