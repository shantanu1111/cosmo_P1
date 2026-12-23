# Load Cell Monitor - Product Guide

This ESP32 project reads a 4-wire load cell through an HX711, displays live
weight in a browser dashboard, stores calibration and Wi-Fi settings, and can
send readings to an HTTP or MQTT cloud backend.

For tool installation, ESP-IDF setup, build dependencies, and flashing details,
see [DEPENDENCIES.md](DEPENDENCIES.md).

## System architecture

![Load Cell Monitor system architecture](load_cell_architecture.png)

The architecture diagram covers the physical sensing chain, ESP32 firmware,
local browser dashboard, Wi-Fi/STA and AP paths, HTTP/MQTT cloud publishing,
NVS persistence, boot sequence, REST API, and build/flash configuration.

## 1. Product behavior

At startup the ESP32:

1. Loads calibration, Wi-Fi, cloud, and item settings from NVS.
2. Starts an open Wi-Fi access point named `LoadCell-Monitor`.
3. Connects to a saved Wi-Fi network when one is configured.
4. Starts the dashboard web server.
5. Starts SNTP time synchronization when station Wi-Fi is available.
6. Starts a dedicated HX711 task on a separate core.
7. Runs a cloud task for automatic readings and operator Posts.
8. Blinks the onboard GPIO 2 LED.

The HX711 task is the only task that accesses the HX711. Dashboard and serial
requests are queued to that task.

## 2. Hardware connections

### Wiring diagram

![Load Cell Monitor wiring diagram](load_cell_wiring.png)

### HX711 to ESP32

| HX711 | ESP32 |
|---|---|
| VCC | 3V3 |
| GND | GND |
| DT/DOUT | D5 / GPIO 5 |
| SCK | D25 / GPIO 25 |

### 4-wire load cell to HX711

| Load-cell wire | HX711 |
|---|---|
| Red | E+ |
| Black | E- |
| Green | A- |
| White | A+ |

The load cell does not need a separate power supply. The HX711 supplies the
excitation voltage.

Use a stable 3.3 V supply for the HX711. The ESP32 and HX711 must share GND.

## 3. First power-on

1. Connect the hardware.
2. Power the ESP32 through USB or a suitable regulated supply.
3. Wait for the ESP32 to start.
4. The onboard GPIO 2 LED blinks every 500 ms.
5. Join the Wi-Fi network:

```text
SSID: LoadCell-Monitor
Password: none
```

6. Open:

```text
http://192.168.4.1
```

The setup AP is open by design. The dashboard is used to save a normal Wi-Fi
network and configure cloud sending.

## 4. Dashboard overview

The dashboard shows:

- HX711 healthy/not responding status
- Raw HX711 count
- Tare offset
- Calibration factor in counts per gram
- Stable/settling state
- Weight in grams
- DOUT and SCK levels
- Read error
- Recent logs
- Wi-Fi status and scan results
- Cloud status and settings
- Item list and operator Post result

The dashboard refreshes automatically.

## 5. Tare the platform

Tare with the platform empty and with any permanent fixture/screw already
attached. The permanent fixture is considered zero.

In the dashboard:

1. Remove every load from the platform.
2. Press **Tare (platform empty)**.
3. Wait for `Tare complete` in Logs.
4. Confirm the weight is close to zero.

The tare offset is saved only in RAM until the ESP32 is restarted. The current
firmware performs an automatic tare at startup.

## 6. Calibrate with a known mass

The known mass must be exact and stable.

In the dashboard:

1. Tare with the platform empty.
2. Place the known mass on the platform.
3. Enter the exact mass in grams.
4. Press **Calibrate**.
5. Wait for `Calibration complete` in Logs.

The calibration factor is stored in NVS and survives restart.

The dashboard's **Calibration** field shows counts per gram. The current
firmware uses whole-gram display precision.

### Serial calibration

Open the serial monitor:

```powershell
idf.py -p COM4 monitor
```

Commands:

```text
t
```

Tare the empty platform.

```text
c
```

Start calibration. Then enter the known mass in grams, for example:

```text
233
```

The firmware validates that the loaded reading changed enough relative to
noise. A too-small change is rejected.

## 7. Stable weight and zero tracking

The firmware applies:

- A zero band based on tare noise
- Slow auto-zero tracking while the platform reads empty
- A hold for stable readings
- Automatic zero correction after unloading
- A minimum load threshold for unload detection

The dashboard's `stable` field indicates whether the current reading is stable.

Do not calibrate while:

- The load cell is touching the bench
- The fixture is side-loaded
- The cable pulls or twists the load cell
- The platform is moving
- The known mass is not centered

## 8. Connect to a normal Wi-Fi network

The Wi-Fi card in the dashboard can:

- Scan nearby networks
- Save an SSID and password
- Connect the ESP32 to that network
- Forget the saved network

Steps:

1. Join `LoadCell-Monitor`.
2. Open `http://192.168.4.1`.
3. In **Wi-Fi**, press **Scan**.
4. Select the network.
5. Enter the password.
6. Press **Save & connect**.

The ESP32 keeps the open setup AP active while it connects to the station
network.

After connection, the dashboard shows the station IP. Open:

```text
http://<station-ip>
```

The station IP can change after DHCP renewal or reboot. The serial log prints
the current IP.

### Open networks

An empty password is valid for an open network.

### WPA2 passwords

Password rules:

- Empty for open networks
- 8-63 characters for a WPA2 passphrase
- 64 hexadecimal characters for a raw WPA2 key

## 9. Cloud sending

The Cloud card supports:

- Off
- HTTP POST
- MQTT

The default HTTP backend is:

```text
https://api.daftariseeds.in/api/device-weight/reading
```

The default machine ID is:

```text
MACHINE-001
```

The default HTTP header is:

```text
X-Device-Key
```

The device key is deliberately not built into the firmware. Enter it in the
Cloud card and save it.

### HTTP cloud workflow

The firmware sends JSON in this shape:

```json
{
  "machineId": "MACHINE-001",
  "weight": 0.233,
  "unit": "kg",
  "isStable": true,
  "sequenceNumber": 123,
  "readingTimestamp": "2026-12-23T10:30:00.000Z",
  "source": "ACTUAL_MACHINE"
}
```

The weight is sent in kilograms. The dashboard and serial monitor show grams.

The HTTP device key is sent in the configured header. The key is stored in NVS.

### MQTT cloud workflow

MQTT settings:

- Broker URI
- Topic
- Username
- Password

Supported URI prefixes:

- `mqtt://`
- `mqtts://`
- `ws://`
- `wss://`

The firmware publishes QoS 1. A sequence number is reserved in NVS so repeated
device restarts do not reuse sequence numbers.

### Cloud security

- Secrets are stored in NVS.
- The dashboard does not show saved secret values.
- A saved HTTP key is retained only if the HTTP URL and header remain the same.
- A saved MQTT password is retained only if the broker URL and username remain
  the same.
- Changing the server or broker requires entering the key/password again.
- Use **Clear saved key/password** to remove secrets.

## 10. Item list and Post

The dashboard supports a list of item names.

1. Enter a name in **New item**.
2. Press **Add**.
3. Select the item.
4. Put the item on the scale.
5. Wait for a stable reading.
6. Press **Post**.

The Post operation sends the currently shown stable weight and item name.

Post is blocked until:

- Cloud sending is enabled
- The required key/broker settings exist
- Wi-Fi is connected
- Internet time is synchronized
- The HX711 is healthy
- The scale is calibrated
- The weight is non-negative
- A load is present
- The reading is stable
- The platform was unloaded since the previous Post

The item list is stored in NVS and supports up to 20 items.

## 11. Serial commands

The serial monitor accepts:

| Command | Action |
|---|---|
| `t` | Tare the empty platform |
| `c` | Start calibration |
| `<grams>` | Finish calibration after `c` |

Example:

```text
c
233
```

The serial monitor is at 115200 baud.

## 12. Status fields

The `/api/status` endpoint returns:

- `healthy` - HX711 read health
- `dout` - DOUT GPIO level
- `sck` - SCK GPIO level
- `raw` - latest raw HX711 count
- `offset` - current tare offset
- `tared` - whether tare is valid
- `counts_per_g` - calibration factor
- `decimals` - display precision
- `pending` - tare/calibration request pending
- `stable` - stable reading
- `weight_g` - current grams or `null`
- `error` - ESP-IDF error name
- `post_block` - reason Post is unavailable
- `logs` - recent firmware log lines

## 13. API endpoints

The dashboard uses these endpoints:

| Method | Endpoint | Purpose |
|---|---|---|
| GET | `/` | Dashboard page |
| GET | `/api/status` | Scale status |
| POST | `/api/tare` | Queue a tare |
| POST | `/api/calibrate?grams=<g>` | Queue calibration |
| GET | `/api/wifi` | Wi-Fi status |
| POST | `/api/wifi` | Save/forget station Wi-Fi |
| GET | `/api/wifi/scan` | Scan nearby networks |
| GET | `/api/cloud` | Cloud status/settings |
| POST | `/api/cloud` | Save cloud settings |
| GET | `/api/items` | Item list and Post result |
| POST | `/api/items` | Add/remove item |
| POST | `/api/post` | Post selected item |

## 14. Troubleshooting

### HX711 health check fails

Check:

- VCC is approximately 3.3 V
- GND is shared
- DT is connected to D5
- SCK is connected to D25
- The HX711 module is powered
- The load cell is disconnected during the isolated health test

### Dashboard unavailable

- Confirm the laptop/phone is joined to `LoadCell-Monitor`.
- Open `http://192.168.4.1`.
- Check the AP IP in the serial log.
- If using a station network, open the station IP printed by the ESP32.
- Reconnect to the AP after the ESP32 resets.

### Weight is unstable

- Fix one end of the load cell rigidly.
- Leave the free end clear of the bench.
- Apply force vertically without side loading.
- Keep the HX711 cable from pulling or twisting the load cell.
- Wait for the fixture to settle.
- Tare again.
- Recalibrate with a known mass.

### Weight is negative

The load-cell signal polarity is reversed. Swap the Green and White wires at
the HX711 A+/A- terminals, then tare and calibrate again.

### Calibration is rejected

The firmware rejects calibration when the loaded reading change is too small
relative to noise. Ensure:

- The platform is empty before tare
- The known mass is stable
- The known mass is large enough
- The load cell is mechanically secure
- The load is not touching another surface

### Wi-Fi does not connect

- Confirm the SSID and password
- Use 2.4 GHz Wi-Fi
- Keep the hotspot screen active if using a phone hotspot
- Use `Save & connect` from the dashboard
- Press **Forget network** if the saved settings are wrong

### Cloud cannot send

Check:

- Wi-Fi is connected
- Internet time is synchronized
- Cloud mode is HTTP or MQTT
- Device key or broker settings are entered
- The scale is calibrated and stable
- The reading is non-negative
- The backend URL/topic is correct

## 15. Reset and recovery

### Forget only Wi-Fi

Use **Forget network** in the dashboard Wi-Fi card.

### Clear cloud secrets

Use **Clear saved key/password** in the Cloud card.

### Clear all NVS settings

This removes calibration, Wi-Fi, cloud settings, sequence numbers, and item
names:

```powershell
idf.py -p COM4 erase-flash
idf.py -p COM4 flash
```

Use this only when a complete factory reset is required.

## 16. Safe shipping checklist

Before shipping:

- HX711 DT is on GPIO 5
- HX711 SCK is on GPIO 25
- HX711 VCC is 3.3 V
- Load-cell wires are correct
- Firmware is flashed
- AP dashboard opens at `192.168.4.1`
- GPIO 2 LED blinks
- HX711 health is `ESP_OK`
- Calibration is tested with a known mass
- Wi-Fi setup card works
- Cloud settings are tested if cloud sending is required
- The setup AP password is understood to be none/open
- The station IP is discovered from the serial log or dashboard
- The product has a known factory-reset procedure
