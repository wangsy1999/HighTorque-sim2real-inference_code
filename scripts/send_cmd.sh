#!/usr/bin/env bash
# Send a control command to hightorque_rl_inference over loopback UDP (default 127.0.0.1:19871).
# Examples:
#   bash scripts/send_cmd.sh reset
#   bash scripts/send_cmd.sh run
#   bash scripts/send_cmd.sh enable
#   bash scripts/send_cmd.sh vel 0.2 0.0 0.0
#   bash scripts/send_cmd.sh stop
set -euo pipefail

if [[ $# -lt 1 || "$1" == "-h" || "$1" == "--help" ]]; then
    echo "Usage: $0 <enable|disable|reset|run|standby|toggle|stop|vel vx vy dyaw>"
    exit 0
fi

cmd="$*"
port="${CMD_UDP_PORT:-19871}"

python3 - "$port" "$cmd" << 'EOF'
import socket, sys
port = int(sys.argv[1])
cmd = sys.argv[2].encode("utf-8")
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.sendto(cmd, ("127.0.0.1", port))
s.close()
print(f"Sent UDP cmd to 127.0.0.1:{port}: {sys.argv[2]}")
EOF
