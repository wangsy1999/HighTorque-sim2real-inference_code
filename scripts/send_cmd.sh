#!/usr/bin/env bash
# Send a control command to pi_locomotion over loopback UDP (port read from pi_locomotion.json).
# Examples:
#   ./pi cmd reset
#   ./pi cmd run
#   ./pi cmd enable
#   ./pi cmd vel 0.2 0.0 0.0
#   ./pi cmd stop
set -euo pipefail

if [[ $# -lt 1 || "$1" == "-h" || "$1" == "--help" ]]; then
    echo "Usage: $0 <enable|disable|reset|run|standby|toggle|stop|vel vx vy dyaw>"
    exit 0
fi

root_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
config_file="${PI_CONFIG:-$root_dir/apps/locomotion/config/pi_locomotion.json}"
cmd="$*"

python3 - "$config_file" "${CMD_UDP_PORT:-}" "$cmd" << 'EOF'
import json, pathlib, socket, sys

cfg_path, port_override, cmd = sys.argv[1], sys.argv[2], sys.argv[3]
if port_override:
    port = int(port_override)
else:
    cfg = json.loads(pathlib.Path(cfg_path).read_text(encoding="utf-8"))
    port = int(cfg["runtime"]["cmd_port"])

s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.sendto(cmd.encode("utf-8"), ("127.0.0.1", port))
s.close()
print(f"Sent UDP cmd to 127.0.0.1:{port}: {cmd}")
EOF
