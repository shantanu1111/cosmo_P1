# Load Cell Project - Dependencies and Build Setup

This guide is for both human developers and AI agents. It describes the exact
tools and project settings needed to build and flash this ESP-IDF project.

## 1. Project summary

The project is an ESP32 load-cell monitor using:

- ESP32
- HX711 24-bit ADC
- 4-wire load cell
- ESP-IDF v5.5.1
- ESP-IDF Wi-Fi, HTTP server, HTTP client, MQTT, NVS, SNTP, and timer APIs
- A Wi-Fi access point and optional station connection
- A browser dashboard at `http://192.168.4.1`
- Optional HTTP or MQTT cloud publishing

The firmware source is [main/main.c](main/main.c). The component build
requirements are in [main/CMakeLists.txt](main/CMakeLists.txt).

## 2. Required hardware

- ESP32 development board
- HX711 module
- 4-wire 20 kg load cell
- USB data cable for flashing and serial monitoring
- Stable 3.3 V supply for the HX711

Do not use an RS232-to-TTL adapter for the HX711. The HX711 uses a direct
synchronous digital interface and must connect to ESP32 GPIO pins.

## 3. Required wiring

### HX711 to ESP32

| HX711 | ESP32 |
|---|---|
| VCC | 3V3 |
| GND | GND |
| DT/DOUT | D5 / GPIO 5 |
| SCK | D25 / GPIO 25 |

The ESP32 and HX711 grounds must be common.

### 4-wire load cell to HX711

| Load-cell wire | HX711 |
|---|---|
| Red | E+ |
| Black | E- |
| Green | A- |
| White | A+ |

Do not connect B+ or B- for a 4-wire load cell. If the load-cell wire colors
do not match this table, identify the excitation pair and signal pair with a
multimeter or the load-cell datasheet. The A+/A- pair can be swapped to reverse
the sign, but the firmware supports signed calibration.

## 4. Required software

### Required ESP-IDF version

Use **ESP-IDF v5.5.1**. The project was built and tested with that version.

The project uses:

- CMake 3.16 or newer
- Ninja
- Xtensa ESP32 GCC toolchain
- ESP-IDF Python virtual environment
- `idf.py`

### Required ESP-IDF components

The component requirements in `main/CMakeLists.txt` are:

- `driver`
- `nvs_flash`
- `esp_http_server`
- `esp_http_client`
- `esp_wifi`
- `esp_netif`
- `esp_event`
- `esp_timer`
- `mbedtls`
- `mqtt`

Do not remove these requirements. ESP-IDF resolves their include paths and
libraries through CMake.

## 5. Install ESP-IDF v5.5.1 on Windows

The following is the standard Windows setup. Run commands in PowerShell.

1. Install Git for Windows.
2. Install Python 3.11 or a Python version supported by ESP-IDF v5.5.1.
3. Clone ESP-IDF:

```powershell
git clone --branch v5.5.1 --recursive https://github.com/espressif/esp-idf.git C:\Espressif\frameworks\esp-idf-v5.5.1
```

4. Run the ESP-IDF installer:

```powershell
cd C:\Espressif\frameworks\esp-idf-v5.5.1
.\install.ps1
```

5. Export the environment in each new PowerShell session:

```powershell
Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass
& C:\Espressif\frameworks\esp-idf-v5.5.1\export.ps1
```

6. Confirm the tools:

```powershell
idf.py --version
python --version
cmake --version
ninja --version
```

The ESP-IDF installer normally creates the Python environment and toolchain
under `C:\Users\<user>\.espressif`.

## 5A. VS Code extensions

The project can be built in a terminal without VS Code extensions. For the
VS Code workflow, install:

- **ESP-IDF** by Espressif Systems
  - Extension ID: `espressif.esp-idf-extension`
- **C/C++** by Microsoft
  - Extension ID: `ms-vscode.cpptools`

The C/C++ extension is optional for terminal-only use, but it provides code
navigation and IntelliSense. The ESP-IDF extension is recommended for VS Code
users because it can configure the ESP-IDF path, Python environment, toolchain,
serial port, build, flash, and monitor actions.

In VS Code:

1. Open Extensions (`Ctrl+Shift+X`).
2. Search for `ESP-IDF`.
3. Install **ESP-IDF** by Espressif Systems.
4. Open the Command Palette (`Ctrl+Shift+P`).
5. Run `ESP-IDF: Configure ESP-IDF extension`.
6. Select **Use existing setup**.
7. Choose the ESP-IDF v5.5.1 directory:

```text
C:\Espressif\frameworks\esp-idf-v5.5.1
```

8. Choose the ESP-IDF Python environment created by the installer.
9. Select `COM4` as the serial port when flashing this project.

If the extension cannot find the tools, run `export.ps1` in PowerShell and
configure the extension again using the existing ESP-IDF setup.

## 6. Install ESP-IDF on Linux or macOS

Clone ESP-IDF v5.5.1 and run:

```bash
cd <esp-idf-directory>
./install.sh
. ./export.sh
```

On macOS, install Git, Python, and CMake with the system package manager first.
The ESP-IDF installer installs the required Xtensa toolchain and Python
packages.

## 7. Project files

Important files:

- `CMakeLists.txt` - top-level ESP-IDF project definition
- `main/CMakeLists.txt` - main component source and requirements
- `main/main.c` - complete firmware
- `sdkconfig` - ESP32 settings
- `build/` - generated build output

The project is named `esp32_led_blink` in the top-level CMake file. The name
does not affect the firmware behavior.

## 8. Partition configuration

The project uses the ESP-IDF **single app large** partition table:

```text
CONFIG_PARTITION_TABLE_SINGLE_APP_LARGE=y
CONFIG_PARTITION_TABLE_FILENAME="partitions_singleapp_large.csv"
```

This gives the application a 1500 KB factory partition. The firmware includes
Wi-Fi, HTTP, MQTT, TLS certificate support, and a large dashboard page, so the
normal 1 MB single-app partition is too small.

Do not change back to the normal single-app partition unless the firmware is
reduced significantly.

If a partition-table change was made, regenerate the build:

```powershell
idf.py fullclean
idf.py build
```

## 9. Build the project

From the project root (`E:\load_cell`):

```powershell
idf.py build
```

This:

- Configures CMake
- Compiles `main/main.c`
- Links ESP-IDF components
- Creates `build/esp32_led_blink.bin`
- Checks the application against the partition table

The build should finish with:

```text
Project build complete.
```

## 10. Flash on Windows

Connect the ESP32 with a USB data cable. Confirm the serial port in Device
Manager. The project was tested on `COM4`.

```powershell
idf.py -p COM4 flash
```

To build and flash in one command:

```powershell
idf.py -p COM4 build flash
```

If the ESP32 does not enter download mode:

1. Hold the ESP32 `BOOT` button.
2. Press and release `EN/RST`.
3. Release `BOOT`.
4. Run the flash command again.

## 11. Monitor serial logs

```powershell
idf.py -p COM4 monitor
```

Exit the monitor with `Ctrl+]`.

Useful startup messages:

- `HX711 health: OK - raw sample ...`
- `Tare complete`
- `Wi-Fi: connected to ...`
- `ESP32 Wi-Fi LoadCell-Monitor: dashboard at http://192.168.4.1`

## 12. Flash with esptool if `idf.py` is unavailable

The normal `idf.py` method is preferred. The build output also provides an
esptool command. A typical manual command is:

```powershell
python -m esptool --chip esp32 -b 460800 --before default_reset --after hard_reset write_flash --flash_mode dio --flash_size 2MB --flash_freq 40m 0x1000 build\bootloader\bootloader.bin 0x8000 build\partition_table\partition-table.bin 0x10000 build\esp32_led_blink.bin
```

Use the exact paths from the current build output. Do not use a stale binary
after changing source code.

## 13. Factory reset and NVS

The firmware stores these values in NVS:

- Calibration factor
- Saved Wi-Fi SSID and password
- Cloud mode and settings
- HTTP device key
- MQTT credentials
- Sequence number
- Item list

The dashboard's Wi-Fi card can forget the saved station network. The Cloud card
can clear saved secrets. A full flash erase is only needed to reset every NVS
value:

```powershell
idf.py -p COM4 erase-flash
idf.py -p COM4 flash
```

This deletes all firmware configuration and calibration data.

## 14. Build verification checklist

After a source change:

1. Run `idf.py build`.
2. Confirm the app binary fits the 1500 KB partition.
3. Run `idf.py -p COM4 flash`.
4. Open a serial monitor.
5. Confirm the HX711 health line.
6. Join `LoadCell-Monitor` and open `http://192.168.4.1`.
7. Confirm `/api/status` returns `healthy:true` and `error:"ESP_OK"`.

## 15. Common build failures

### `idf.py` is not recognized

Run `export.ps1` in the current PowerShell session.

### `app_main` undefined

`main/CMakeLists.txt` must contain:

```cmake
idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES driver nvs_flash esp_http_server esp_http_client esp_wifi esp_netif esp_event esp_timer mbedtls mqtt
)
```

### App partition too small

Confirm `sdkconfig` uses:

```text
CONFIG_PARTITION_TABLE_SINGLE_APP_LARGE=y
CONFIG_PARTITION_TABLE_FILENAME="partitions_singleapp_large.csv"
```

Then run:

```powershell
idf.py fullclean
idf.py build
```

### Missing ESP-IDF component

Add the component to `PRIV_REQUIRES` in `main/CMakeLists.txt`, then rebuild.

### COM4 is unavailable

Check Device Manager and replace `COM4` with the actual port.

