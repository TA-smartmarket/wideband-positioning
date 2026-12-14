// pm2 process for the UWB server on the online server (103.155.224.184).
// Listens on 127.0.0.1 only; Caddy (deploy/pasang_situs.sh) puts it on the web.
//   pm2 start deploy/ecosystem.config.js && pm2 save
const fs = require("fs");
const os = require("os");
const path = require("path");
const root = path.join(__dirname, "..");

// MQTT login, kept on the server only because this repo is public:
// ~/.config/uwb/mqtt.env with the lines MQTT_USER=... and MQTT_PASS=...
function readEnv(file) {
  try {
    return Object.fromEntries(fs.readFileSync(file, "utf8").split(/\r?\n/)
      .map((line) => line.match(/^\s*([A-Z_]+)\s*=\s*(.*?)\s*$/))
      .filter(Boolean)
      .map((m) => [m[1], m[2]]));
  } catch (e) {
    return {};
  }
}

module.exports = {
  apps: [{
    name: "uwb-server",
    cwd: path.join(root, "server"),
    script: "app.py",
    interpreter: path.join(root, "venv", "bin", "python"),
    // MQTTS (TLS) to the broker on this server; the name must match its certificate
    args: "--host 127.0.0.1 --port 8080 --mqtt-host 103-155-224-184.sslip.io --mqtt-port 8883 --mqtt-tls 1",
    env: {
      PYTHONUNBUFFERED: "1",
      ...readEnv(path.join(os.homedir(), ".config", "uwb", "mqtt.env")),
      // Board ids that get the MQTT host + login for 3 minutes (app.py
      // --push-mqtt). Set only for one start; any other start clears it, so a
      // later restart never sends the login again.
      UWB_PUSH_MQTT: process.env.UWB_PUSH_MQTT || "",
    },
    max_memory_restart: "300M",
  }],
};
