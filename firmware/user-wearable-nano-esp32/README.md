# HARRP V2 wearable — Arduino Nano ESP32

Use the [Nano Arduino IDE workflow](../../README.md#arduino-nano-esp32-development-workflow).
Compile and upload with **Arduino IDE**, not PlatformIO. For a standalone
sketch, use the complete contents of `src/` alongside an empty sketch
`.ino` in a folder of the same name. Keep `main.cpp` as C++ and do not
add a second copy of the BNO08x driver from `lib/`.

The wearable uses the same `HARRP_ROBOT_WIFI_PASSWORD` as the robot hub.
When the sibling source directory is accessible it can use the hub's local
`HARRPSecrets.h`. For an Arduino IDE sketch, copy that header alongside
`main.cpp`. Do not commit the filled header. No hub or palm update is needed.

## Mixed driver versions

Refresh the complete `src/` directory, including `main.cpp`, `BNO08x_MultiSPI.h`,
`SparkFun_BNO08x_Arduino_Library.cpp` and `sh2.c`, from the same revision.
A missing `startTimedSpiPolling` member indicates an old header; an undefined
reference indicates an old or missing driver implementation. Refresh the
sketch files and rebuild rather than bypassing the sample freshness check.

## IMU startup

Use the full wearable sketch, not the offline IMU bench sketch. Each
`Starting IMU` line identifies the sensor being probed. `ID first: 0` means
the first product-ID request succeeded. On an SPI I/O error (`ID first: -4`),
the driver services the next startup packet and retries once. `ID retry: 0`
means detection recovered. The SH-2 product-ID response timeout is 1.5 s.
This boot retry is separate from the runtime `Report retries` counter.

## Bench check

Keep actuator power isolated. Start the hub and palm, then power the wearable.
The initial IMU detection and configuration still run at boot. Once streaming,
the wearable polls each SPI transfer without waiting for an interrupt or
resetting all three sensors. It requests rotation vectors every 5 ms (200 Hz).

- With the wearable monitor closed, check that the hub's `wear_rx` keeps rising
  and the palm receives FINGER frames. A hub showing `03` with no Teensy is
  expected. The hub's one-second inactivity threshold has not changed.
- Open the wearable USB monitor for a status snapshot once per second.
  Watch `Max loop gap ms`, `IMU resets`, `Report retries`, `WiFi losses`,
  `TX errors`, `UDP restarts` and `Bind errors`. These are cumulative since boot.
  The TX counts indicate local sends, not delivery acknowledgements.
- With all three IMUs fresh, calibrate in the reference pose by sending `c`.
  A stale IMU inhibits ARM transmission; FINGER continues independently.
  An IMU reset invalidates calibration and requires a new `c` after recovery.
- Restart the hub and check for an automatic rejoin. Three consecutive local
  UDP send failures also close the socket; binding retries every 500 ms.
  No commands are queued for replay, and reconnecting does not reset the
  producer session or sequence counters.
