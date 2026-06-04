# Hayward Pool Controller — ESP32 AquaLogic Bridge

An ESP32-based bridge that connects to a Hayward/Goldline AquaLogic or ProLogic pool controller via RS-485, providing:

- **Web Panel** — Real-time emulation of the physical AquaLogic display and buttons, accessible from any browser/phone
- **Home Assistant Integration** — MQTT with auto-discovery for all switches, sensors, and binary sensors
- **OTA Updates** — Over-the-air firmware updates via HTTP (no USB cable needed after initial flash)
- **Network Logging** — Telnet-based serial monitor for remote debugging
- **Admin Settings** — Browser-based configuration for MQTT, network, and device labels (stored in NVS flash)

## Required Hardware

| Component | Model |
|-----------|-------|
| Controller Board | **Waveshare ESP32-S3-POE-ETH-8DI-8DO** |
| Ethernet | W5500 (on-board, PoE powered) |
| RS-485 | On-board isolated transceiver (MAX485) |
| Pool Controller | Hayward AquaLogic / ProLogic (RS-485 bus) |

**Important:** This firmware is specifically written for the Waveshare ESP32-S3-POE-ETH-8DI-8DO board. Pin mappings and RTS polarity are hardware-specific.

## Wiring

Connect the board's RS-485 terminals to the AquaLogic controller's RS-485 bus:

| ESP32 Board | Pool Controller |
|-------------|-----------------|
| A+ | A+ |
| B- | B- |

Power is provided via PoE through the Ethernet cable.

## Setup

### Initial Flash (USB required once)

1. Install [Arduino IDE](https://www.arduino.cc/en/software) or `arduino-cli`
2. Install the **ESP32** board package (v3.x)
3. Install libraries: **Ethernet**, **PubSubClient**
4. Select board: **ESP32S3 Dev Module**
5. Set partition scheme: **app3M_fat9M_16MB** (required for OTA)
6. Flash via USB-C

### Configuration

After flashing, the device gets an IP via DHCP. Navigate to:

- `http://<device-ip>:8080/` — Pool control panel
- `http://<device-ip>:8080/admin` — Settings page

Configure MQTT, network settings, and custom labels from the admin page. Changes are saved to flash and persist across reboots and OTA updates.

### Subsequent Updates (OTA)

```bash
curl -X POST --data-binary @build/AquaLogicBridge.ino.bin http://<device-ip>:8080/update
```

## Features

### Web Panel (`/panel`)
- LCD display showing real-time controller text (2x20 character emulation)
- LED status indicators for all equipment
- Clickable buttons for all controls (Filter, Lights, Aux 1-7, Pool/Spa, etc.)
- Temperature, salt, and pump sensor readings
- Auto-refreshes every 600ms

### MQTT / Home Assistant
- Auto-discovery — entities appear automatically in HA
- Switches: Filter, Lights, Spa Mode, Aux 1-7, Super Chlorinate
- Binary Sensors: Heater, Check System, System Off, Valves, Spillover
- Sensors: Pool/Spa/Air temp, Salt level, Chlorinator %, Pump speed/power, Display text
- Last Will & Testament for availability tracking

### Admin Page (`/admin`)
- Network: DHCP toggle, static IP/gateway/subnet
- MQTT: enable/disable, broker, port, credentials, base topic
- Device Labels: rename Aux 1-7 to meaningful names
- Reboot button

## API Endpoints

| Method | Path | Description |
|--------|------|-------------|
| GET | `/api/state` | Real-time device state (JSON) |
| GET | `/api/settings` | Current configuration |
| POST | `/api/settings` | Save configuration (JSON body) |
| POST | `/api/key` | Send key press (`key=filter`) |
| POST | `/api/reboot` | Reboot device |
| POST | `/update` | OTA firmware upload |
| GET | `/status` | Detailed status (JSON) |

## Protocol Notes

- RS-485: 19200 baud, 8N2
- AquaLogic uses DLE/STX framing with DLE byte-stuffing
- Key presses are sent as wireless remote frames (0x0083) immediately after keep-alive polls
- Based on protocol decoding by [draythomp](http://www.desert-home.com/p/swimming-pool.html) and [swilson/aqualogic](https://github.com/swilson/aqualogic)

## License

MIT
