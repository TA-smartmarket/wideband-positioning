#!/usr/bin/env bash
# Send the current server code to the online server and restart it.
# Run from the repo in Git Bash:
#   bash deploy/kirim.sh               code + web page
#   bash deploy/kirim.sh --firmware    also the newest server/firmware/*.bin
# The room (scene.json), OTA keys and recordings on the server are kept.
set -euo pipefail
cd "$(dirname "$0")/.."

KEY=${KEY:-$HOME/.ssh/id_ed25519_wideband}
DEST=${DEST:-wideband@103.155.224.184}
SSH=(ssh -i "$KEY" -o IdentitiesOnly=yes "$DEST")

FILES=(server/app.py server/calibration.py server/recorder.py server/scene.py server/tracker.py
       server/requirements.txt server/README.md server/static deploy)
if [ "${1:-}" = "--firmware" ]; then
	FW=$(ls server/firmware/*.bin | sort -V | tail -1)
	FILES+=("$FW")
	echo "firmware: $FW"
fi

tar -czf - "${FILES[@]}" | "${SSH[@]}" '
	set -e
	cd ~/wideband-positioning
	tar -xzf -
	venv/bin/python -m pip install -q -r server/requirements.txt
	pm2 startOrReload deploy/ecosystem.config.js --update-env >/dev/null
	pm2 save >/dev/null
	sleep 2
	curl -s -o /dev/null -w "server lokal: HTTP %{http_code}\n" http://127.0.0.1:8080/api/v1/meta
'
