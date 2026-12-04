#!/usr/bin/env bash
set -euo pipefail

script_dir=$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")
ssh -N -o BatchMode=yes -o ExitOnForwardFailure=yes -o ServerAliveInterval=5 \
  -L 127.0.0.1:8765:127.0.0.1:8765 wall_street_pi_zero &
bridge_pid=$!
trap 'kill "$bridge_pid" 2>/dev/null || true; wait "$bridge_pid" 2>/dev/null || true' EXIT

ready=0
for _ in {1..30}; do
  if ! kill -0 "$bridge_pid" 2>/dev/null; then
    echo "SSH bridge exited before it was ready" >&2
    exit 1
  fi
  if python3 -c 'import socket; s=socket.create_connection(("127.0.0.1",8765),0.2); s.close()' 2>/dev/null; then
    ready=1
    break
  fi
  sleep 0.2
done
if [[ $ready != 1 ]]; then
  echo "SSH bridge did not become ready" >&2
  exit 1
fi

WALLSTREET_TRANSPORT=pi_ssh python3 "$script_dir/rig_control.py"
