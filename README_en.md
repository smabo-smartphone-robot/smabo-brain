# smabo-brain

*English / [日本語](./README.md)*

> [!IMPORTANT]
> **This repository is archived (no further updates).**
> The hub server has moved to [smabo-app](https://github.com/smabo-smartphone-robot/smabo-app) on the phone, which now also does image processing and speech recognition (protocol 2).
> For ROS 2 (Nav2, MoveIt 2), use [smabo-ros](https://github.com/smabo-smartphone-robot/smabo-ros).
> The last release that uses smabo-brain is the tag `v0.2.0`.

> **smabo** is a palm-sized smartphone robot: your phone becomes its face and sensors, and it snaps together like blocks without tools.
> This repository is the hub server (Python). How to use it: [build guide](https://smabo-smartphone-robot.github.io/en/guides/smabo-brain/). Other repositories: [smabo-smartphone-robot](https://github.com/smabo-smartphone-robot).

The hub and processing server of the smabo system (Python / aiohttp).

It is the only server: every component connects to it as a WebSocket client.
It relays sensor data and does the work a microcontroller cannot (odometry integration, image processing, speech recognition,
and terminating the camera's WebRTC stream).

```
smabo-app  ──►  smabo-brain  ◄──  smabo-web
                    ▲
                    └──  smabo-esp32
```

## Endpoint

The server listens on `0.0.0.0:9090` by default. There is one entry point, `ws://<host>:9090/`,
and clients connect to it the same way as to smabo-brain-ros (rosbridge). Clients work with either brain
without changing their settings.

1. Connect to `/` and, in the first frame, show the token (`{"op": "auth", "token": "…"}`) or
   pair with an invite code (`{"op": "pair", "code": "ABCD-EFGH", "name": "iPhone"}`).
   A brain without pairing (the default) answers at once with `{"op": "auth" | "pair", "auth": false, "reason": "no_auth"}`
   and accepts the client. A brain started with `--pairing` answers `{"op": "auth" | "pair", "ok": true, "role", "name", "id"}`
   (pairing also returns a `token`, and devices also get a `relay_key`). See "Pairing" below
2. `advertise` the topics you publish and `subscribe` to the topics you receive
3. `publish` with your source prefix (below)
4. Publish `/hello` once (`{"protocol": 1, "client": "smabo-web", "version": "0.1.0"}`)

The brain answers with `/brain/info` (`{"protocol", "brain", "version", "auth", "relay", "control"}`). If the protocol number
(`PROTOCOL_VERSION` in `brain/topics.py`) differs, a warning appears in the brain's log and on the smabo-web screen.
Clients also check `/brain/info` and warn on their side. When you rename or remove a topic, or change a message's
type or meaning, raise the number by one.

Without pairing (the default), whether a client is web, app or esp32 is told from its first frame (an advertise or
publish with a prefix, or a subscribe to a topic only that kind of client receives).
With `--pairing`, the role recorded with the token decides it, and topics with a prefix that does not match the role
are dropped (a browser cannot pose as the ESP32). The source of truth for who sends and receives what is `protocol.json`
in smabo-protocol, and the list of all topics is smabo-protocol's `TOPICS.md`. The brain reads the generated
`brain/protocol_gen.py` from `brain/topics.py`.

| Client | Main messages sent | Main messages received |
|--------|--------------------|------------------------|
| smabo-app | IMU/GPS, recorded speech (`/speech/audio`), WebRTC signaling | `/look_at`, `/speech/say`, `/expression` (expression name, String) |
| smabo-web | Control commands (relayed to esp32 / app) | `/odom`, sensors, image processing results |
| smabo-esp32 | `/wheel_vel`, `/joint_states`, `/scan`, `/config` | `/cmd_vel`, `/servo/command` |

Camera video reaches the brain from smabo-app over WebRTC, not WebSocket
(only the signaling uses WebSocket; `brain/webrtc_hub.py`).

Messages are rosbridge v2.0 compatible JSON.

## Versions and compatibility

Combine smabo repositories with the same minor number (`0.2.x`, etc.).
Whether they connect is decided by the protocol number exchanged in `/hello` and `/brain/info`.

| Protocol | smabo-brain / brain-ros | smabo-web | smabo-app | smabo-esp32 | smabo-sim | Changes |
|----------|------------------------|-----------|-----------|-------------|-----------|---------|
| 1 | 0.2.x | 0.2.x | 0.2.x | 0.2.x | 0.2.x | `/hello` and `/brain/info` check the protocol number. `GET /config` no longer returns the Wi-Fi password |
| (none) | 0.1.x | 0.1.x | 0.1.x | (no number) | 0.1.x | No protocol number check |

When you raise the number, add a row to this table. `tests/test_protocol.py` checks that the protocol number and version of
each repository checked out next to this one match the brain.

Settings (config / mode) are sent by smabo-web to the brain's `/devices/esp32/…` and `/devices/app/…`,
and the brain forwards them to the REST APIs of the ESP32 and the phone (`http://<esp32>/config`, `/mode`, etc.)
(`brain/gateway.py`; `relay: true` in `/brain/info` marks this). The destination is the peer address of that device's
WebSocket connection to the brain. If the device is not connected to the brain, it returns
`504 device_offline`. For odometry integration the brain needs the wheel geometry and similar values, so it uses the
config snapshot the ESP32 sends as `/esp32/config` (JSON in a std_msgs/String's data, without the Wi-Fi settings)
for internal syncing only.

## Source prefix

Each client adds a source prefix to the topics it publishes
(smabo-app → `/app`, smabo-web → `/web`, smabo-esp32 → `/esp32`).
The brain **strips** the prefix and re-broadcasts under the canonical topic name
(e.g. `/esp32/wheel_vel` from the esp32 → `/odom` after integration; `/web/cmd_vel` from the web → `/cmd_vel`).
Receivers always get the canonical name without a prefix.
smabo-brain-ros builds topic_tools relays from the same table (`brain/topics.py`) to strip the prefixes.

## Processing

- **Odometry integration**: receives `/wheel_vel` (left/right m/s, dt) from smabo-esp32,
  integrates x/y/θ in `brain/odometry.py`, and sends `/odom` as nav_msgs/Odometry to the web.
  Parameters such as the wheel diameter are synced automatically from the config snapshot
  (`/esp32/config`) the esp32 sends when it connects and when its settings change (reading and writing the config itself is REST between web and esp32).
  (Fusion with the IMU/GPS can be added here later.)
- **Image processing**: detects things in the camera video received over WebRTC (aruco / color / face / qr, `brain/vision.py`)
  and sends `/vision/detections` and `/vision/markers` to the web. Depending on `behaviors` in `/vision/config`,
  it outputs `/look_at` (app), `/servo/command` and `/cmd_vel` (esp32) (head and drive tracking use PID).
  When the web asks for a preview, the video is relayed to the web.
- **Speech recognition**: runs smabo-app's recordings (`/speech/audio`, base64 WAV) through STT (vosk / faster-whisper,
  `brain/stt.py`) and sends `/speech/recognized` to the web.

## Pairing

By default there is no pairing. Any browser, phone or ESP32 on the same network connects as is (it is meant for classroom and home LANs). Settings are forwarded without a relay key.

Started with `--pairing` (or `SMABO_PAIRING=1`), the brain accepts only paired clients (`brain/pairing.py`).

| What | How |
|------|-----|
| The first browser | Enter the code from the brain's log (the line with the first browser's pairing code, e.g. `ABCD-EFGH`) in smabo-web. A new code appears every 5 minutes |
| More browsers, phones, ESP32s | Create an invite code in "Devices" in a paired smabo-web and enter it on the device (valid for 5 minutes, once) |
| Remove one | Remove it in smabo-web's "Devices". Its connection is closed at once. The last browser cannot be removed |
| Start over | `python3 -m brain --pairing --reset-pairing` (only someone with access to the PC running the brain can do this) |

- The brain does not keep the tokens themselves, only their SHA-256 hashes, in `~/.smabo/brain/pairings.json`
  (change with `--pairings`). The file is written readable by its owner only.
- After 5 wrong codes in a row, every code shown so far is invalidated.
- Phones and ESP32s receive a **relay key** when they pair and save only its hash.
  smabo-web's settings go to the brain's `/devices/esp32/…` and `/devices/app/…`, and the brain forwards them to the device's REST API with this key
  in the `X-Smabo-Relay-Key` header. Paired devices refuse requests without the key and do not send CORS headers for browsers.
- A paired device connected to a brain without `--pairing` keeps its token and relay key but accepts REST from anyone (because the brain forwards without a key). Connected to a brain with `--pairing` again, it goes back to refusing everything but the brain.

HTTP API (for smabo-web; needs `Authorization: Bearer <the browser's token>`):

| Method and path | What it does |
|-----------------|--------------|
| `GET /pairings` | The paired clients (with `online`) and your own `id` |
| `POST /invites` `{"role": "web" \| "app" \| "esp32", "name"?}` | An invite code |
| `PATCH /pairings/{id}` `{"name"}` | Rename |
| `DELETE /pairings/{id}` | Remove the pairing |
| `* /devices/{esp32 \| app}/{path}` | Forward to the device's REST API (504 if the device is not connected, 502 if it refuses the key) |

## Control (only one browser drives)

Even with several smabo-web tabs open, only one tab can send driving (`/cmd_vel`) and arm (`/servo/command`) commands (`brain/control.py`).

- When no one has control, the first tab to send a driving or arm command takes it
- A stop command (`/cmd_vel` with zero speed) is accepted from any tab (it does not take control)
- Commands from other tabs are dropped. Those tabs show "○○ is driving" and "Take over" (`{"op": "control", "action": "claim"}`)
- The driving tab lets go with `{"op": "control", "action": "release"}`. Closing the tab or losing the connection also lets go
- When control moves to another tab or is released, the brain sends the ESP32 a stop command (`/cmd_vel` with zero speed)
- Who is driving is announced to every tab with `{"op": "notice", "event": "control", "holder": name or null, "you": bool}` (also once on connecting). Names are like `browser 1` (the paired name with `--pairing`)
- `control: true` in `/brain/info` tells the web this exists (smabo-brain-ros does not have it, so the web behaves as before)

## Running

```bash
./run.sh                 # the first run creates a venv and installs dependencies; later runs just start
./run.sh --port 9091     # arguments go to python -m brain (--host / --port)
```

By hand:

```bash
pip3 install -r requirements.txt
python3 -m brain                 # change with --host / --port
```

### Initial image processing settings

`--vision-config <path.json>` (or the environment variable `SMABO_VISION_CONFIG`) gives the initial image processing
settings. The JSON has the same shape as the `data` of `/vision/config` (partial is fine).

```bash
python3 -m brain --vision-config vision.json
# vision.json example: {"enabled": true, "mode": "color", "color": "green",
#                       "behaviors": {"look_at": true, "servo": false}}
```

Without it, the brain starts with detection off (`mode=off`); while running, `/vision/config` overrides
parts of it (deep-merged into the current values).

## Web UI

The web front end for control (`smabo-web`) is a separate repository.
Use it from a browser by connecting to `ws://<brain-host>:9090/`.

## Files

| File | Contents |
|------|----------|
| `brain/__main__.py` | Command-line options |
| `brain/server.py` | Receiving and routing WebSocket messages |
| `brain/clients.py` | Connected clients and telling their kinds apart |
| `brain/pairing.py` | Pairing records, invite codes, token checks |
| `brain/gateway.py` | HTTP API for smabo-web (managing pairings, forwarding settings to devices) |
| `brain/frames.py` | Building rosbridge JSON (publish, `/odom`, connection notices) |
| `brain/vision_pipeline.py` | Running image processing and its state (settings, PID) |
| `brain/speech.py` | Accepting recordings and speech recognition |
| `brain/topics.py`, `odometry.py`, `vision.py`, `stt.py`, `webrtc_hub.py` | Shared logic, also imported by smabo-brain-ros |

Tests: `python -m pytest tests`
