# HARRP V2 palm — HRP2 link test

The default `esp32-s3-devkitc-1` environment builds **only** `src/palm_link.cpp`.
It does not initialize the hand drivers, home the fingers, or apply targets.
The original `src/main-robot hand.cpp` is preserved in the separate
`legacy-hand-v1` environment; that program can move hardware. Keep motor
power isolated during communication tests.

## One-time Wi-Fi configuration

From the repository root, in PowerShell:

```powershell
$src = "firmware/robot-communication-nano-esp32/src"
if (!(Test-Path "$src/HARRPSecrets.h")) {
  Copy-Item "$src/HARRPSecrets.example.h" "$src/HARRPSecrets.h"
}
notepad "$src/HARRPSecrets.h"
```

Set `HARRP_ROBOT_WIFI_PASSWORD` in the ignored local file to the existing
robot password used by the wearable. Both projects read that same file.
A missing or empty password stops the build rather than starting an open AP.

## Bring-up

1. Update the **robot Nano ESP32** first. Follow the [Nano Arduino IDE workflow](../../README.md#arduino-nano-esp32-development-workflow).
   Include `HARRPNetwork.h`, local `HARRPSecrets.h` and `HARRPProtocol.h` alongside the hub source.
   Do **not** upload to the Nano through PlatformIO.
2. Open this hand project in PlatformIO, keeping its sibling hub directory
   in place. The S3 uses the hub's network and HRP2 headers directly.
   Build with `pio run -e esp32-s3-devkitc-1`, select the **palm** board for
   flashing and open its UART serial monitor at 115200 baud.
3. Start the hub and palm alone. The palm joins `robot` via DHCP, binds
   UDP 5006 and sends a valid 23-byte HRP2 SENSOR every 200 ms to its gateway.
   Only the 12-byte session/sequence/timestamp metadata is present. No sensor
   measurement, error code, new packet ID or ACK is needed for registration.
4. Look for `PALM Wi-Fi connected` and rising `heartbeat_tx` on the palm.
   Verify **reception** on the Nano: `PALM_S3_UP`, `palm_known=1` and rising
   `palm_rx`. A local UDP send is not proof of delivery.
5. Add the wearable on UDP 5005. During FINGER traffic, check rising
   `finger_rx` and `finger_recent=1` on the S3. These count structurally
   valid frames from the hub, not accepted motion targets. No wearable
   traffic means `finger_recent=0` is normal. ARM continues to Teensy UART.
6. Disconnect the palm twice, rejoining between trials. Each loss of a
   registered palm should produce one hub error 22 after a confirmed
   disconnect or one second of silence. Check that ARM traffic continues
   and that reconnection never replays a pending finger command.

See the [protocol and routing reference](../robot-communication-nano-esp32/HARRP_V2_Communication_Protocol.md).
