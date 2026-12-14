# Server online (103.155.224.184)

Server UWB juga berjalan di server online tim, jadi bisa dibuka dari mana saja.

| Untuk | Alamat |
|---|---|
| Halaman web (pakai login) | https://uwb.103-155-224-184.sslip.io |
| Server URL di ESP32 | `http://uwb.103-155-224-184.sslip.io` |
| Node-RED di server yang sama | `http://127.0.0.1:8080` |

- **HTTPS untuk browser, HTTP untuk ESP32.** Firmware belum bisa HTTPS. Karena
  itu alamat `http://` hanya membuka jalur yang dipakai alat; jalur lainnya
  diarahkan ke `https://` yang memakai login.
  - Jalur alat (tanpa login): `/api/v1/telemetry`, `/api/v1/config/device`,
    `/api/v1/ota/check`, `/api/v1/ota/ack`, `/api/v1/ota/firmware/…`.
  - `/api/v1/navigation/…` juga tanpa login, supaya aplikasi Smart Market bisa
    membaca posisi troli. Isinya hanya posisi dan peta, tidak bisa mengubah apa pun.
- **MQTT lewat MQTTS** (TLS, port 8883) ke broker di server ini:
  `mqtts://103-155-224-184.sslip.io:8883`, base topic `uwb/home`. Login broker
  disimpan **hanya di server** (`~/.config/uwb/mqtt.env`, isi `MQTT_USER=` dan
  `MQTT_PASS=`), tidak di repo, karena repo ini publik.
  `ecosystem.config.js` membacanya saat pm2 menjalankan server.
- **Board pakai MQTTS** mulai firmware 1.0.38: isi MQTT host
  `103-155-224-184.sslip.io` (nama, bukan IP), port `8883`, user dan password
  broker seperti biasa (serial `mqtt` + `mqttuser`, atau setup portal), atau
  kirim dari server (lihat "Memindahkan board dari REST ke MQTT").

## Memindahkan board dari server lokal ke server online

Board mengambil alamat server dari config yang dikirim server tiap 15 detik.
Jalankan server lokal dengan:

```bash
python app.py --move-devices-to http://uwb.103-155-224-184.sslip.io
```

Setiap board yang masih tersambung ke server lokal menerima alamat baru,
menyimpannya, restart, lalu mengirim ke server online. Hanya alamat server
yang dikirim; Wi-Fi, mode UWB dan posisi di board tidak berubah. Setelah semua
board muncul di server online, server lokal boleh dimatikan.

## Memindahkan board dari REST ke MQTT

Board selalu mencoba MQTT dulu. Kalau MQTT putus atau gagal, data otomatis
dikirim lewat REST (`POST /api/v1/telemetry`). Board cukup diberi host dan
login broker, dan server bisa mengirimkannya lewat config, di server online:

```bash
cd ~/wideband-positioning
UWB_PUSH_MQTT=tag-1,anchor-2,anchor-3,anchor-4 pm2 startOrReload deploy/ecosystem.config.js --update-env
# tunggu 3 menit, lalu tutup lagi:
pm2 startOrReload deploy/ecosystem.config.js --update-env && pm2 save
```

- Selama 3 menit, config untuk board yang disebut berisi host, port dan login
  MQTT dari `~/.config/uwb/mqtt.env`. Board menyimpannya lalu restart sekali.
- Board yang sudah muncul di broker langsung dicoret dari daftar. Di log tertulis
  `[mqtt] tag-1 is on MQTT, login no longer sent to it`.
- Jalur config itu HTTP tanpa login. Karena itu login hanya dikirim sebentar, dan
  perintah kedua wajib dijalankan supaya restart berikutnya tidak membuka jendela itu lagi.
- Board yang sedang mati tidak ikut. Ulangi hanya untuk board itu saat sudah menyala.
- Layar OLED board menunjukkan jalurnya: `MQTT` atau `REST`.

## Isi folder ini

| File | Gunanya |
|---|---|
| `ecosystem.config.js` | cara pm2 menjalankan server (port 8080, hanya 127.0.0.1, MQTTS ke broker) |
| `pasang_situs.sh` | sekali saja, perlu sudo: membuat situs di Caddy dan menyalakan pm2 saat server restart |
| `kirim.sh` | mengirim versi kode terbaru ke server online lalu restart |

## Istilah

- **Caddy**: web server di depan semua aplikasi; mengurus HTTPS dan login.
- **pm2**: penjaga proses; menyalakan ulang server UWB bila mati atau server restart.
- **REST**: board mengirim data lewat permintaan HTTP biasa (`POST`) ke server, satu per satu. Dipakai sebagai cadangan kalau MQTT tidak tersambung.
- **MQTTS**: MQTT yang dienkripsi TLS (port 8883), jadi isi pesan dan password tidak bisa diintip di jaringan.
- **Root CA (sertifikat akar)**: sertifikat pihak tepercaya (di sini Let's Encrypt, ISRG Root X1/X2) yang dipakai board untuk memastikan broker benar-benar server kita. Disimpan di `src/mqtt_ca.h`.
- **NTP**: layanan jam internet. Board menyetel jamnya lewat NTP karena sertifikat hanya berlaku di antara dua tanggal; tanpa jam yang benar (1970) TLS ditolak.
- **venv**: folder Python khusus proyek (`~/wideband-positioning/venv`), berisi Flask dan paho-mqtt.
- **sslip.io**: nama domain gratis yang menunjuk ke IP server, supaya bisa dapat sertifikat HTTPS.

## Memperbarui server online

Dari folder repo, di Git Bash:

```bash
bash deploy/kirim.sh
```

Tambahkan `--firmware` untuk ikut mengirim firmware terbaru (`server/firmware/*.bin`)
supaya alat bisa update lewat OTA dari server online. Ruangan (`scene.json`),
kunci OTA dan rekaman di server tidak ditimpa.

## Perintah di server

```bash
ssh -i ~/.ssh/id_ed25519_wideband wideband@103.155.224.184
pm2 ls                     # status
pm2 logs uwb-server        # log
pm2 restart uwb-server     # restart
```
