#!/bin/bash

SERVICE_FILE="/etc/systemd/system/ptpd-eth0.service"
PTPD_BIN=$(which ptpd)

if [ -z "$PTPD_BIN" ]; then
    echo "ERROR: ptpd not found, install it first"
    exit 1
fi

cat > "$SERVICE_FILE" <<EOF
[Unit]
Description=PTPd eth0
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
ExecStart=$PTPD_BIN -M -i eth0 -C
Restart=on-failure
RestartSec=5

[Install]
WantedBy=multi-user.target
EOF

systemctl daemon-reload
systemctl enable ptpd-eth0.service
systemctl start ptpd-eth0.service

echo "=== Done ==="
systemctl status ptpd-eth0.service