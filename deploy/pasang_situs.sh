#!/usr/bin/env bash
# One-time setup that needs sudo, run on the online server:
#   sudo bash ~/wideband-positioning/deploy/pasang_situs.sh
#
# 1. Caddy site uwb.103-155-224-184.sslip.io -> 127.0.0.1:8080
#    - browser: HTTPS with a login (asked below);
#    - ESP32: plain HTTP, only the device routes (the firmware has no HTTPS).
# 2. pm2 starts again by itself after the server reboots.
set -euo pipefail

NAME=uwb
HOST="$NAME.103-155-224-184.sslip.io"
PORT=8080
SITE=/etc/caddy/sites/$NAME.caddy
CADDYFILE=/etc/caddy/Caddyfile
APP_USER=wideband

CEK=0                       # --cek: only check the generated site, change nothing
[ "${1:-}" = "--cek" ] && CEK=1

if [ "$CEK" = 1 ]; then
	WEB_USER=admin
	HASH=$(caddy hash-password --plaintext cek-saja)
else
	[ "$(id -u)" -eq 0 ] || { echo "Jalankan dengan sudo: sudo bash $0"; exit 1; }
	echo
	echo "Login untuk halaman web UWB (https://$HOST)"
	read -r -p "  Username [admin]: " WEB_USER
	WEB_USER=${WEB_USER:-admin}
	[[ "$WEB_USER" =~ ^[A-Za-z0-9._-]+$ ]] || { echo "Username hanya huruf, angka, titik, - dan _"; exit 1; }
	echo "  Password (ketik 2x, tidak terlihat saat diketik):"
	HASH=$(caddy hash-password | grep -oE '\$2[aby]\$[0-9]+\$[./A-Za-z0-9]{53}' || true)
	[ -n "$HASH" ] || { echo "Password gagal dibuat, coba lagi."; exit 1; }
fi

# Routes the ESP32 nodes call (no login, plain HTTP allowed); navigation is
# read-only for the Smart Market app. Everything else needs the login.
DEVICE='/api/v1/telemetry /api/v1/config/device /api/v1/ota/check /api/v1/ota/ack /api/v1/ota/firmware/* /api/v1/navigation/*'

NEW=$(cat <<EOF
# UWB positioning (wideband-positioning), dibuat oleh deploy/pasang_situs.sh
#   browser : https://$HOST  (pakai login)
#   ESP32   : http://$HOST   (HTTP biasa, hanya jalur device)
http://$HOST {
	@device path $DEVICE
	handle @device {
		reverse_proxy 127.0.0.1:$PORT
	}
	handle {
		redir https://{host}{uri} 308
	}
}

https://$HOST {
	encode gzip
	@device path $DEVICE
	handle @device {
		reverse_proxy 127.0.0.1:$PORT
	}
	handle {
		basic_auth {
			$WEB_USER HASH_PLACEHOLDER
		}
		reverse_proxy 127.0.0.1:$PORT
	}
}
EOF
)
NEW=${NEW/HASH_PLACEHOLDER/$HASH}

if [ "$CEK" = 1 ]; then
	f=$(mktemp --suffix=.caddy)
	printf '%s\n' "$NEW" > "$f"
	if caddy adapt --config "$f" --adapter caddyfile >/dev/null; then
		echo "OK  susunan Caddy benar"; rm -f "$f"; exit 0
	fi
	echo "Susunan Caddy salah"; rm -f "$f"; exit 1
fi

# write, validate the whole config, reload; put the old file back on failure
BACKUP=""
if [ -f "$SITE" ]; then BACKUP=$(mktemp); cp -p "$SITE" "$BACKUP"; fi
printf '%s\n' "$NEW" > "$SITE"
chmod 644 "$SITE"
if ! OUT=$(caddy validate --config "$CADDYFILE" --adapter caddyfile 2>&1); then
	if [ -n "$BACKUP" ]; then mv "$BACKUP" "$SITE"; else rm -f "$SITE"; fi
	printf '%s\n' "$OUT" | grep -iE "error|invalid" | tail -3
	echo "Konfigurasi Caddy tidak valid, dibatalkan."
	exit 1
fi
[ -n "$BACKUP" ] && rm -f "$BACKUP"
systemctl reload caddy
echo "OK  situs https://$HOST dipasang"

# pm2 at boot (resurrects the processes saved with `pm2 save`)
if [ ! -f /etc/systemd/system/pm2-$APP_USER.service ]; then
	env PATH="$PATH:/usr/bin" pm2 startup systemd -u "$APP_USER" --hp "/home/$APP_USER" >/dev/null
fi
systemctl is-enabled "pm2-$APP_USER" >/dev/null && echo "OK  pm2 menyala sendiri saat server restart"

printf 'menyiapkan sertifikat HTTPS'
for _ in $(seq 1 30); do
	code=$(curl -s -o /dev/null -w '%{http_code}' --max-time 4 --resolve "$HOST:443:127.0.0.1" "https://$HOST/" || true)
	[ "$code" != "000" ] && break
	printf '.'; sleep 2
done
echo
echo "SELESAI_PASANG_SITUS"
