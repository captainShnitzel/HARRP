# Firmware

## Controllers

| Directory | Target board | Primary responsibility |
|---|---|---|
| `arm-controller-teensy41` | Teensy 4.1 | Kinematics, filtering, safety gating and Dynamixel commands |
| `robot-communication-nano-esp32` | Arduino Nano ESP32 | Two-client AP: wearable 5005, palm 5006, ARM to Teensy UART |
| `user-wearable-nano-esp32` | Arduino Nano ESP32 | Three wearable IMUs, flex sensors and UDP transmission |
| `hand-controller-esp32s3` | ESP32-S3 | [HRP2 link test](hand-controller-esp32s3/README.md) by default; V1 motor firmware opt-in only |

## Reproducibility work still required

Before declaring a reproducible release, record:

- Arduino IDE or PlatformIO version
- Board-core versions
- Library names and versions
- Board selection and USB mode
- Pinout revision
- Required compile flags
- Flashing procedure
- Calibration data and safe startup procedure

## Credentials

Before compiling the Nano hub and S3 link test, [set up the shared local Wi-Fi header](hand-controller-esp32s3/README.md#one-time-wi-fi-configuration). Both builds require it.

The imported V1 firmware contains development Wi-Fi credentials. Keep the repository private and move credentials into ignored local configuration files before any public release.
