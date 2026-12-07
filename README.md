# back-arm-esp32

ESP32 firmware for a servo-driven robotic arm, controlled with a Wii Nunchuk.

## Quickstart

### Build the firmware

Install [VS Code](https://code.visualstudio.com/) with the PlatformIO IDE extension, or install the [PlatformIO Core CLI](https://docs.platformio.org/en/latest/core/installation/index.html). Open a terminal at the repository root and run:

```sh
cd back-arm-esp32
pio run
```

PlatformIO installs the configured ESP32 platform and library dependencies on the first build. The target board and dependencies are defined in [`platformio.ini`](back-arm-esp32/platformio.ini).

### Try the Wokwi simulation

Build the firmware first, then install the Wokwi extension for VS Code, open the `back-arm-esp32` project folder, and run **Wokwi: Start Simulator** from the Command Palette. The simulation includes the ESP32, arm servos, and a Nunchuk mock.

### Run on an ESP32

Connect an ESP32 DevKit and run:

```sh
pio run --target upload
pio device monitor --baud 115200
```

If PlatformIO does not detect the board's serial port, specify it with `--upload-port <port>` when uploading and `--port <port>` when starting the monitor.

### Tests

There are currently no PlatformIO unit tests in the [`test`](back-arm-esp32/test) directory. `pio run` checks that the firmware builds; when tests are added, run them with:

```sh
pio test
```
