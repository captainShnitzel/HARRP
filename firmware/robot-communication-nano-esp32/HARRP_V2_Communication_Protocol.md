# HARRP V2 — Communication Architecture and HRP2 Protocol

**Engineering handoff — Revision 0.3**  
**Date:** 14 December 2026  
**Project:** HARRP V2 robotic arm and anthropomorphic hand  
**Repository:** [`captainShnitzel/HARRP`](https://github.com/captainShnitzel/HARRP)  
**Firmware baseline:** [`master @ f3cb2ef`](https://github.com/captainShnitzel/HARRP/commit/f3cb2effb2dc1c1fa1981bdc3481962dac1c9927)  
**Location:** `firmware/robot-communication-nano-esp32/HARRP_V2_Communication_Protocol.md`

> **Status:** Source-verified engineering reference for student handoff. This revision compares the integrated Nano hub, wearable, Teensy and existing hand firmware on master. It distinguishes implemented behavior from proposed architecture. No new firmware changes, compilation, physical wiring verification or end-to-end hardware testing are claimed by this documentation update. Continue development from master; obsolete feature branches are not required.

---

## 1. At a glance

HARRP is a fixed, multi-controller robot. Its communication software carries **complete binary datasets** between devices; it does not interpret application values or execute robotic actions.

| Design rule | Current decision |
|---|---|
| Protocol signature | ASCII **`HRP2`** (`48 52 50 32`) |
| Transport style | Push-based; no ordinary GET/REPLY exchange |
| Common frame | 4-byte magic + 1-byte ID + 2-byte payload length + payload + 4-byte CRC32 |
| Supported dataset IDs | `0x00`–`0x03`; `0x04`–`0xFF` reserved (252 IDs) |
| Maximum payload / frame | 256 bytes / 267 bytes in the current implementation |
| Control/feedback metadata | 4-byte session token + 4-byte sequence + 4-byte producer timestamp |
| Error metadata | None; one binary error-code byte, decimal range 00–99 |
| Internal UART | Full duplex, 2,000,000 baud, with independent READY GPIOs (Teensy 27 → Nano D3; Nano D2 → Teensy 26) |
| Wireless | Nano ESP32 Wi-Fi access point with UDP, port 5005 |
| Communication hub | Validates frame, routes by fixed dataset ID, displays/logs diagnostics; **does not execute commands** |
| Safety | Local control subsystem decides motion validity and performs required protective action |

**New-contributor rule:** Do not add device addresses, dynamic routing, connection negotiation, universal sequence checks, or an application-level request/response layer without an explicit architecture change.

## 2. Controllers and operating modes

### 2.1 Direct/manual operating mode — implemented communication path

```text
Wearable Nano ESP32 (Wi-Fi STA)
   ARM (99 B) + FINGER (47 B) — one HRP2 frame per UDP datagram
                         ↓
Robot Nano ESP32 (Wi-Fi AP, UDP 5005)
   validated fixed routing / diagnostics
                         ↕
   UART 2 Mbps + independent receiver READY GPIOs
                         ↕
Teensy 4.1 (Serial1)
   ARM → decode → validate → target mailbox / RTOS control
   FINGER → latest-frame mailbox (no downstream consumer yet)
   SENSOR / ERROR ← outbound queues (bench-test producers exist)
   
Palm ESP32-S3: existing legacy UART firmware; not connected to HRP2 yet.
```

The wearable generates Cartesian arm targets from calibrated IMU measurements and independent normalized finger commands from flex sensors. The hub forwards ARM/FINGER to Teensy unchanged. Teensy can generate upstream SENSOR/ERROR frames, and the hub can forward them over UDP to the learned peer; the wearable currently has **no UDP receive/feedback decoding path**. Neither finger actuation through HRP2 nor end-to-end sensor feedback is implemented. Teensy motor transmission remains disabled in this baseline (`ENABLE_MOTOR_TRANSMISSION = false`, `COMMUNICATION_TEST_MODE = true`).

### 2.2 Future topology and Thor migration — not implemented

```text
Wearable Nano ESP32
         ↕ Wi-Fi / UDP
Communication hub (Nano now; Thor communications service later)
         ├── wired link ↔ Teensy 4.1 (arm)
         └── proposed independent link ↔ palm ESP32-S3 (hand)
```

Direct hub-to-palm routing (bypassing Teensy) is a design option discussed for V2, not an approved transport implementation. The existing RJ45 serial wiring could be reterminated at the hub, or the ESP32-S3 could use Wi-Fi. If Thor replaces the Nano, options include a suitable UART/USB/serial bridge, native Ethernet with appropriate palm hardware, or Wi-Fi. An RJ45 connector carrying serial signals is not Ethernet and must not be connected to Thor's Ethernet port. Electrical interface, pins, readiness/flow control, routing changes, feedback ownership and failover policy remain open. Preserve HRP2 framing unless a coordinated protocol revision is explicitly agreed.

Thor's communications service is separate from perception/planning. Planning may consume data and produce new ARM targets; the communications layer transports complete frames. The robot is intended to remain usable with Thor absent. No Thor transport implementation or automatic control-source switching is demonstrated by the reviewed firmware.

### 2.3 Responsibilities

| Component | Must do | Must not do as a communications component |
|---|---|---|
| User-side Nano | Produce ARM/FINGER frames and maintain producer metadata; feedback reception remains to implement | Rely on hub to interpret movement |
| Robot-side Nano hub | Validate frame/CRC, apply fixed routing, buffer/forward, maintain displays/logs, recover interfaces | Perform IK, motion limits, sensor fusion, motor commands, or fault-stop decisions |
| Teensy 4.1 | Consume arm commands, validate local control targets, buffer FINGER, publish SENSOR/ERROR; palm routing not implemented | Treat receipt of a CRC-valid frame alone as proof of a safe command |
| Palm ESP32-S3 | Future HRP2 endpoint: consume finger commands and generate feedback; existing firmware is legacy UART | Depend on hub for local actuator protection |
| Thor communications service | Carry HRP2 frames between interfaces | Implicitly alter targets or manage motors |
| Thor planning application | Generate assisted commands from targets, robot state and perception | Bypass Teensy's required local motion validation |

---

## 3. Universal HRP2 frame format

All multibyte integers use **little-endian** encoding. The frame is identical whether transported as the contents of one UDP datagram or carried in the UART byte stream.

```text
+------------+---------+----------------+------------------+---------+
| MAGIC      | DATA ID | PAYLOAD LENGTH | PAYLOAD          | CRC32   |
| 4 bytes    | 1 byte  | 2 bytes        | N bytes          | 4 bytes |
+------------+---------+----------------+------------------+---------+
    offset 0       4         5–6             7...            7+N...
```

| Offset | Size | Field | Rule |
|---|---:|---|---|
| `0–3` | 4 B | Magic | Literal bytes `48 52 50 32` (`HRP2`) |
| `4` | 1 B | Dataset ID | Assigned category; allowed on wire today: `00`–`03` |
| `5–6` | 2 B | Payload length (`N`) | Unsigned little-endian; includes dataset-specific metadata; excludes header and CRC |
| `7 ... 6+N` | `N` B | Payload | Treated as opaque by a forwarding gateway |
| `7+N ... 10+N` | 4 B | CRC32 | Unsigned little-endian CRC of every preceding frame byte |

**Total length:** `11 + N` bytes. **Current limit:** `0 ≤ N ≤ 256`, hence at most **267 bytes** per frame. Assigned datasets impose stricter requirements (Section 5). The currently implemented frame parser does not accept an arbitrary zero-length frame.

There are deliberately **no** fields for source device, destination device, general packet type, protocol version, or GET/REPLY operation. The protocol signature stays `HRP2` for this first implemented V2 format. An incompatible future format change must be coordinated across all endpoints; reusing `HRP2` does not make the older, incompatible draft1b packets valid.

### 3.1 Validation before forwarding

A receiver or bridge must:

1. Find the four-byte `HRP2` signature. On UART, recover from invalid prefixes without treating them as a packet.
2. Read the dataset ID and little-endian payload length.
3. Check whether the dataset ID is implemented and enforce applicable payload limits; reject reserved IDs.
4. Wait for the **complete** frame, within its bounded receive storage.
5. Recalculate CRC32 over the header and payload and compare with the four CRC bytes.
6. Apply any dataset **structural** constraints, e.g., error code must be `0–99`.
7. Only then publish the complete frame to the predetermined forwarding path or endpoint.

The communication gateway stops here. Session acceptance, target validity, motion freshness, actuator limits and safety reactions belong to the **controller that consumes** the stream.

---

## 4. Dataset ID registry and fixed routing

IDs occupy one unsigned byte. The full **256-identifier space** (`0x00` through `0xFF`, decimal 0–255) is available for allocation. Four IDs are implemented; the other 252 are reserved.

| Hex ID | Decimal | Dataset | Normal producer(s) | Intended recipient / use | Current status |
|---|---:|---|---|---|---|
| `0x00` | 0 | Arm targets | Wearable; future assisted controller | Teensy 4.1 | Defined and encoded/decoded in firmware |
| `0x01` | 1 | Finger targets | Wearable; future assisted controller | Currently Teensy mailbox; intended palm | Defined and encoded; no HRP2 palm consumer yet |
| `0x02` | 2 | Sensor feedback | Teensy bench test; final sensing producer(s) TBD | Hub → upstream wearable or future Thor | Transport supported; production schema and wearable receiver TBD |
| `0x03` | 3 | Error reports | Teensy bench test; future palm and other fault producers | Hub display/log; upstream diagnostics | Transport supported; production codes and wearable receiver TBD |
| `0x04–0xFF` | 4–255 | Reserved | — | — | Rejected as `ReservedId` |

**Rule:** All possible on-wire ID byte values are in range. The shared library sets `MAX_DATASET_ID = 0xFF` and returns `ReservedId` for `0x04–0xFF`; the `InvalidId` enum member is retained for source compatibility but is not returned by the current validators. Reserved IDs remain unsupported until their payload definitions and routing rules are explicitly added. The Nano UART parser counts reserved IDs using the result of `validateHeader()` rather than a hardcoded range. No additional buffers or diagnostic datasets are enabled by this expansion. Existing `0x00–0x03` frames remain wire-compatible; header, CRC, payload sizes and routing are unchanged.

### 4.1 Direction map for the first Nano hub

| Ingress interface | Dataset | Nano behavior |
|---|---|---|
| Wi-Fi/UDP from wearable | `0x00` arm | Forward original frame to Teensy UART |
| Wi-Fi/UDP from wearable | `0x01` fingers | Forward original frame to Teensy UART |
| Wi-Fi/UDP from wearable | `0x03` error | Record/display locally; current hub code **does not** forward this direction to Teensy |
| Wi-Fi/UDP from wearable | `0x02` sensors | Reject as wrong direction in current hub |
| UART from Teensy | `0x02` sensors | Forward original frame to wearable over UDP |
| UART from Teensy | `0x03` error | Record/display; queue original frame for UDP forwarding |
| UART from Teensy | `0x00` or `0x01` | Reject as wrong direction in current hub |

These are the **current hub's** direction-specific rules, not a general-purpose routing table for arbitrary network configurations. Adding a new dataset or control topology requires an explicit update to the appropriate gateway's fixed routing logic.

---

## 5. Dataset payload classes

### 5.1 Sequenced control/feedback: `0x00`, `0x01`, `0x02`

The first **12 payload bytes** are stream metadata. These bytes are *inside* the payload, not part of the seven-byte universal header.

| Offset relative to payload | Size | Field | Meaning |
|---|---:|---|---|
| `0–3` | 4 B | Session token (`uint32`) | Identifies a producer operating session, normally regenerated after restart |
| `4–7` | 4 B | Sequence (`uint32`) | Producer's increasing update counter for that particular stream |
| `8–11` | 4 B | Timestamp (`uint32`) | Producer-local monotonic sample time in milliseconds |
| `12...` | Variable | Application bytes | **Opaque** to the communications hub; semantics specified by dataset owner |

**Stream ownership:** An independently originating dataset stream has its own sequence counter. The wearable generates a nonzero random 32-bit session token at boot using `esp_random()` and shares that token across its ARM and FINGER streams, with independent counters initialized to zero. Reconnecting Wi-Fi does not regenerate the token. Sequence numbers denote attempted generation, not confirmed delivery; gaps are allowed. Do not compare an arm sequence with a sensor sequence or compare independently generated source counters. Any shared ID with multiple sequenced producers needs an agreed stream owner, aggregation strategy, or separate dataset allocation. The sensor student will determine the feedback architecture.

**Counter rollover:** A `uint32` sequence wraps naturally from `0xFFFFFFFF` to `0`. At the consuming endpoint, a standard same-session modular comparison is:

```cpp
uint32_t delta = incomingSequence - lastAcceptedSequence;
bool newer = delta != 0 && delta < 0x80000000u;
```

The comparison assumes a plausible forward gap smaller than half the counter range. Sequence numbers do not create delivery guarantees, and the hub does **not** validate them when forwarding.

**Implemented ARM session policy:** Teensy's `publishTarget()` accepts the first valid target, commits session/sequence only after successful mailbox publication, and accepts subsequent targets only from that same session with `0 < delta < 0x80000000`. A new wearable boot token is rejected even after a command timeout; the current bench-test policy requires restarting the Teensy to accept another producer session. Wi-Fi reconnect without wearable reboot can keep the same session. A robust restart/producer-handoff policy is still open. **No session negotiation or HELLO/ACK is part of HRP2.** FINGER has no corresponding receiver acceptance policy yet.

**Time/freshness:** Producer timestamps are from the producer's own monotonic clock. Without synchronized clocks, do not subtract another MCU's absolute timestamp from the receiver's clock. An endpoint may use local arrival time and its own application-level timeout rules. The hub must not make motion freshness decisions. Teensy stamps ARM reception at frame routing and uses its own local arrival age (250 ms maximum validity, not a synchronized producer clock). Wearable ARM timestamps use the oldest contributing IMU measurement; FINGER timestamps are captured after the flex-sensor read.

### 5.2 Arm targets — `0x00`

**Implemented schema:** `HRP2Arm::ArmDataset` in `HARRPArmDataset.h` (identical copies in the Teensy and wearable projects). 12 metadata bytes plus 19 little-endian IEEE-754 float32 values, giving an 88-byte payload (`58 00`) and a **99-byte frame**. All quaternion arrays use `w, x, y, z`. The offsets below are relative to the payload; add 7 to obtain the absolute frame offset.

| Payload offset | Frame offset | Bytes | Field | Meaning |
|---:|---:|---:|---|---|
| 0 | 7 | 4 | sessionToken | uint32 |
| 4 | 11 | 4 | sequence | uint32 |
| 8 | 15 | 4 | timestampMs | uint32, producer-local ms |
| 12 | 19 | 12 | targetPosition[3] | x, y, z in metres (TCP) |
| 24 | 31 | 16 | targetOrientation[4] | Required TCP orientation quaternion |
| 40 | 47 | 16 | upperArmOrientation[4] | Optional upper-arm posture quaternion |
| 56 | 63 | 16 | forearmOrientation[4] | Optional forearm posture quaternion |
| 72 | 79 | 16 | palmOrientation[4] | Optional palm posture quaternion |

CRC bytes are at frame offsets 95–98. These fields describe a Cartesian target plus posture preferences, not seven joint angles. `HRP2Arm::encode(frame, data)` and `HRP2Arm::decode(frame, data)` handle serialization and framing. The hub still treats these 76 application bytes as opaque.

**Wearable producer:** `sendArmDataset()` uses `UserKinematics::calculate()` to produce the TCP target, orientation and three measured segment orientations in the calibrated provisional robot base frame. The startup upper-arm reference defines that frame; the neutral link vectors run along +X. The current FK returns palm orientation as TCP orientation. Final physical base alignment must be validated on the robot. ARM transmission requires passing the FK self-test, calibration via USB `c` or `C`, Wi-Fi/UDP readiness and valid IMU samples no older than 150 ms. Every IMU must supply a new sample since the previous successful ARM transmission. The 10 ms sending interval is a nominal maximum of 100 Hz, not a guaranteed update rate.

**Teensy consumer:** `processArmRxMailbox()` decodes the latest frame, requires finite position/rotation values, rejects a zero required quaternion, accepts an all-zero optional quaternion as unavailable, and normalizes nonzero quaternions only if squared norm is in [0.95, 1.05]. It sets posture-valid bits, assigns local linear/angular limits (0.10 m/s and 0.50 rad/s), and uses local arrival-time validity of 250 ms and modular sequence/session checks in `publishTarget()`. No velocity or validity fields are transmitted. True Cartesian workspace limits and physical motion validation are not yet complete.

### 5.3 Finger targets — `0x01`

**Implemented schema:** `HRP2Finger::FingerDataset` in wearable `HARRPFingerDataset.h`. Payload is 36 bytes (`24 00`), frame is **47 bytes**. The first 12 payload bytes are the same metadata fields as ARM, followed by six dimensionless IEEE-754 float32 commands, each finite and within [0, 1].

| Index | Payload offset | Frame offset | Field |
|---:|---:|---:|---|
| 0 | 12 | 19 | Thumb flex |
| 1 | 16 | 23 | Thumb rotation |
| 2 | 20 | 27 | Index |
| 3 | 24 | 31 | Middle |
| 4 | 28 | 35 | Ring |
| 5 | 32 | 39 | Pinkie |

CRC bytes occupy offsets 43–46. The wearable maps each filtered flex-channel voltage to a normalized open-to-closed command (0=open end of calibration, 1=closed end), clamps it and applies a 0.03 deadband. Thumb rotation uses its own calibration endpoints. Values are not encoder counts, PWM, torque or physical finger joint angles. The later palm controller must define the actuator mapping.

`HRP2Finger::encode()` and `decode()` reject nonfinite/out-of-range values. `sendFingerDataset()` runs independently of ARM calibration/IMU availability, gated by Wi-Fi readiness and a 10 ms interval (nominal up to 100 Hz). Teensy currently validates the **frame** and overwrites `fingerRxMailbox`; it does not yet use the finger decoder or forward commands to the palm. The palm's existing legacy protocol is incompatible with HRP2 (see Section 9.4).

### 5.4 Sensor feedback — `0x02`

**Schema TBD; student-owned.** The number and type of sensors, data encoding, producer organization, sample rates, and downstream consumer behavior have not been finalized.

The *present library* accepts a sensor payload from **12 through 256 bytes**. This reserves a 12-byte stream metadata prefix and provides **0–244 bytes** for application data; frame size is **23–267 bytes**. This is a software capacity, **not** an endorsement of an empty or particular sensor schema.

**Implemented bench test:** in Teensy communication-test mode, USB command `s` generates a 16-byte SENSOR payload (27-byte complete frame): session `0x12345678`, independent incrementing sequence, local `millis()` timestamp and synthetic uint32 value `12345` at payload offset 12. `HubCommunication::publishSensorFrame()` validates and overwrites the single TX mailbox. This is a transport test, not a production sensor definition. The hub forwards it upstream; a test UDP receiver is currently required because the wearable has no feedback decoder.

Sensor owners must publish a revision to the shared dataset definition before their payload is treated as stable. They must also resolve how independent sensor producers share (or do not share) sequence ownership.

### 5.5 Diagnostic errors — `0x03`

Errors use **only one application byte**, without session, sequence, or timestamp. Their complete frame is **12 bytes**.

- The byte is a **binary integer** in the inclusive decimal range `00–99` (`0x00–0x63`), **not** two ASCII digit characters and not BCD.
- Every assigned code will eventually be globally unique across HARRP and identify its subsystem by the catalog entry; there is **no separate source address**.
- Codes, ownership, severity, conditions, and clearing semantics are **TBD**. In particular, the meaning of `00` as a possible clear or no-error condition is not yet agreed.
- The Nano may display/log received error numbers without assigning them robotic consequences. Some future errors will require a stop, but **the detecting/controlling embedded subsystem must enforce its own required protective action**; it must not depend on the hub, UDP delivery, or the display.
- Teensy USB command `e` in communication-test mode queues error 42 via `HubCommunication::publishError(42)` (test only; no production fault meaning assigned). The hub retains/display-logs this code and queues the original frame for UDP forwarding.
- Error frames are events in the current implementation. They are not sequenced, deduplicated or acknowledged by HRP2. This is sufficient for an initial diagnostic channel, **not guaranteed delivery of every fault event**.

### 5.6 Complete size table

| Dataset | Stream metadata | Application data | Frame payload (`N`) | Complete frame |
|---|---:|---:|---:|---:|
| `0x00` Arm | 12 B | 76 B | 88 B | **99 B** |
| `0x01` Fingers | 12 B | 24 B | 36 B | **47 B** |
| `0x02` Sensors | 12 B (provisional convention) | 0–244 B, TBD | 12–256 B | **23–267 B** |
| `0x03` Errors | 0 B | 1 B | 1 B | **12 B** |

---

## 6. CRC32: integrity verification

HARRP uses **CRC-32/ISO-HDLC** for every HRP2 frame, including errors. The common header and every payload byte are protected.

| Parameter | Value |
|---|---|
| Generator polynomial (normal) | `0x04C11DB7` |
| Reflected polynomial used in software | `0xEDB88320` |
| Initial remainder | `0xFFFFFFFF` |
| Input / output reflection | Yes / Yes |
| Final XOR | `0xFFFFFFFF` |
| Serialized CRC field | 4 bytes, **little-endian** |
| Independent standard test | ASCII `123456789` → `0xCBF43926` |

### 6.1 Worked error-frame example

This example is only an **encoding demonstration**: decimal error **42** is not yet assigned to any real fault.

```text
48 52 50 32   03   01 00   2A   B1 11 B3 34
|------------| |--| |-----| |--| |-----------|
   'HRP2'      ID   N = 1   42   CRC32 LE
```

1. The CRC input is the first eight bytes: `48 52 50 32 03 01 00 2A`.
2. CRC-32/ISO-HDLC produces `0x34B311B1`.
3. The sender appends the result in little-endian byte order: `B1 11 B3 34`.
4. The receiver independently computes the CRC over the first eight bytes and compares it with the decoded four-byte value.
5. If they differ, the frame is invalid and is discarded; its payload must not be published.

CRC32 is **not** encryption, sender authentication, reliable delivery, or command authorization. A frame can have a correct CRC while containing an unsafe target or coming from an unauthorized device. The application control and security requirements are separate.

---

## 7. Physical interfaces and readiness flow control

### 7.1 Nano ↔ Teensy UART

The initial configuration uses 2,000,000 baud, full-duplex UART and a common electrical ground. TX/RX are crossed. The protocol is binary; do not treat UART bytes as line-oriented text. There are two **independent** active-HIGH receiver-ready signals, one per receiving endpoint:

| Signal | Driven by | Read by | Connection |
|---|---|---|---|
| `TEENSY_READY` | Teensy | Nano | **Teensy GPIO27 → Nano D3** (existing) |
| `NANO_READY` | Nano | Teensy | **Nano D2 → Teensy GPIO26** (current firmware) |

Total logical interconnect: TX, RX, GND, and two READY signals (five conductors). Use compatible 3.3 V logic. Physical pin mapping, board wiring, power-on default LOW, and signal timing must be confirmed on actual hardware. D2 corresponds to the Nano board's default Arduino digital pin name; use the board mapping rather than assuming arbitrary ESP32 GPIO numbers.

**READY contract:**

- `HIGH`: This receiver has sufficient capacity to accept the next **complete maximum-sized HRP2 frame** under the agreed headroom/flow-control rules.
- `LOW`: Do not start another frame in that direction.
- A sender checks the peer's READY before starting a new frame, without blocking its other tasks.
- Once a frame has started, it is finished even if READY falls during transmission.
- A continuously HIGH READY may allow back-to-back frames **only if** the receiver's buffer margin and timing genuinely support them; READY is level-based, not a per-packet edge handshake.
- UART readiness represents UART receiver capacity **only**. Wi-Fi connection status must not directly drive the READY GPIO.

**Current Nano implementation parameters (subject to hardware measurement):** 2,048-byte UART RX driver buffer; 1,024-byte TX driver buffer; 256 RX/TX bytes serviced per loop pass; maximum frame 267 bytes; receive-ready reserve of `2 × 267 + 128 = 662` bytes; stalled partial-frame timeout of 20 ms. Teensy uses `Serial1` with 4,096 bytes of additional RX storage, 512 bytes of additional TX storage, 662-byte READY headroom, a 1,024-byte RX service budget and 20 ms partial-frame timeout. Its communication task runs every 1 RTOS tick (`COMMUNICATION_PERIOD = 1`, priority 3). Both senders wait for physical UART transmission completion before starting the next frame and recheck READY. These are implementation values, not validated guaranteed response times.

### 7.2 Wi-Fi / UDP

- Robot-side Nano operates as a Wi-Fi access point (development SSID: `robot`).
- Application traffic uses **UDP port 5005**; wearable STA sends to `192.168.4.1:5005` and binds its own UDP socket to 5005. Hub AP is configured on channel 1 with one allowed station. Wearable attempts network recovery on a 500 ms check / 2 s retry schedule.
- The hub learns the wearable IP address and source port from a valid accepted packet, using that endpoint for reverse UDP traffic.
- One UDP datagram is expected to contain **one complete HRP2 frame**. No GET/REPLY exchange is used.
- Loss, reordering and duplication can occur on UDP; endpoints responsible for control streams determine their sequence/session/freshness policy.
- ARM and FINGER are independently rate-limited to 10 ms. The nominal total downstream HRP2 bytes at 100 Hz each are 14,600 B/s (116.8 kbit/s of HRP2 frame data over UDP; 146 kbit/s serial line consumption assuming 8N1), excluding network overhead. Actual rates depend on acquisition, processing, debug output and link conditions.
- **Normal silence is not a socket error.** The manually revised firmware removes the former three-second inactivity-triggered socket rebind. Actual AP, station, or socket failure is still handled by connection-recovery logic.
- Wi-Fi disconnect must **not** make UART unavailable. Nano READY stays governed by UART receive capacity; local error display and logging can continue without a wearable connection.

**Security note:** The firmware has used an easily guessed development AP credential. CRC does not authenticate control packets, and the current peer-learning model is not an authorization scheme. Change credentials and define sender authorization before allowing operation in a shared/untrusted radio environment or relying on wireless commands for safety-relevant use.

---

## 8. Buffering, forwarding and diagnostics

### 8.1 Latest-value versus event handling

Continuous commands/feedback and discrete errors have different queue semantics:

| Traffic | Current storage behavior | Reason / limitation |
|---|---|---|
| Outbound arm target | One pending latest-value slot | Avoid building a queue of obsolete movement commands |
| Outbound finger target | One pending latest-value slot | Same |
| Upstream sensors | One latest-value slot | Most recent snapshot replaces an unsent older snapshot |
| Upstream error forwarding | FIFO, 8 frames in current hub | Events should not be collapsed into one snapshot; FIFO overflow is possible |
| Local USB error log | FIFO, 16 entries in current hub | Local diagnostic history is bounded and volatile |
| Local link-event log | FIFO, 8 entries in current hub | Records transport state changes without blocking UART |
| Teensy incoming ARM / FINGER | One overwrite mailbox each | ARM consumed by communication task; FINGER currently only retained |
| Teensy outbound SENSOR / ERROR | One overwrite mailbox / 8-event FIFO | Error events take priority when selecting a new frame; full error queue rejects new event |

The hub alternates between available ARM/FINGER slots; outgoing UDP services an error before a pending sensor snapshot. A complete UART frame already in transmission must remain immutable. A newly received snapshot may replace an **unsent** snapshot, not an in-flight frame. The hub forwards original valid bytes without recalculating or changing session, sequence, or payload values.

**Delivery caveat:** No general acknowledgement or guaranteed event delivery is implemented. Wi-Fi disconnection can clear unsent network-oriented buffers; local USB logs are separate and volatile. If a future application requires reliable preservation of every error, that is a separately specified safety/telemetry requirement.

### 8.2 Display and USB diagnostics

The Nano retains its existing two-digit seven-segment display circuitry (SN74LS47N drivers) and USB serial diagnostics.

- Decimal error codes are shown as tens and ones digits when an error packet is received.
- In the current firmware model, the latest received error takes display priority over routine link-status indications and remains visible until reboot or a future explicitly defined display policy.
- Received code `00` is not yet established as a universal clear event; do **not** build an implicit global fault reset around it.
- USB Serial reports accepted error events and link events with local reception time, and can emit optional periodic counters.
- USB output is processed with a bounded, nonblocking write budget; an unavailable serial monitor must not stall packet forwarding.
- A red/green/blue status LED set also indicates transport status; exact meanings should be checked against the committed firmware during hardware bring-up.

A communications link-health indication is **not** the same thing as authorization to move. Error messages for logging and actual physical stop mechanisms must remain separate.

### 8.3 Startup and interruption behavior

The Nano starts with `NANO_READY = LOW` until its UART receiver is initialized and has headroom. It may then advertise READY regardless of whether its Wi-Fi access point is up.

When a wearable disconnects, the hub can invalidate its stored UDP peer and unsent control snapshots, preventing stale queued operator commands from being forwarded later. A frame already transmitting on UART is finished. The Teensy must independently apply its own loss-of-command policy; the Nano must not attempt to implement motor stop behavior.

---

## 9. Software organization and change management

### 9.1 Shared packet library

`firmware/robot-communication-nano-esp32/src/HARRPProtocol.h`

Header-only C++ definitions (no Arduino-dependent headers):

- Magic bytes and dataset constants.
- Maximum sizes and fixed arm/finger payload lengths.
- Little-endian integer helpers.
- CRC-32/ISO-HDLC calculation.
- Structural validation and frame encode helper.

The Teensy, hub and wearable copies of `HARRPProtocol.h` are byte-identical at the referenced master commit (Git blob `cccc6b46cc8089e551c34ec230b477339a2abb76`). Teensy and wearable copies of `HARRPArmDataset.h` are also identical (`32ad3061e057ee56b292f52e71cbd5b338f4fc6a`). The wearable includes `HARRPFingerDataset.h`. Reuse these definitions on future endpoints, or implement equivalent byte layouts and test vectors; coordinate any changes in master.

### 9.2 Robot-side Nano hub

`firmware/robot-communication-nano-esp32/src/main_nano_esp32_comm_hub_v2.cpp`

Owns hardware integration: Wi-Fi AP / UDP, `Serial0` UART, GPIO READY, LED/display, frame buffering, UART parsing/resynchronization, diagnostic queues and nonblocking main loop. The firmware is not a general robotic application.

### 9.3 Current source map

| Project | Source under `firmware/` | Current role |
|---|---|---|
| Hub | `robot-communication-nano-esp32/src/main_nano_esp32_comm_hub_v2.cpp` | AP/UDP, Serial0, READY, frame routing, USB/display |
| Wearable | `user-wearable-nano-esp32/src/main.cpp`, `UserKinematics.{h,cpp}`, `HARRPArmDataset.h`, `HARRPFingerDataset.h` | ARM/FINGER production; no return-stream handler |
| Arm | `arm-controller-teensy41/src/main_Teensy.cpp`, `HARRPArmDataset.h` | RTOS `HubCommunication`, ARM decoding, FINGER mailbox, sensor/error TX test |
| Hand | `hand-controller-esp32s3/src/main-robot hand.cpp` | Existing legacy hand firmware, not HRP2 |

Each has its own PlatformIO project. The integrated repository is now **master**; the previous feature branch names are historical. The earlier larger HRP2 draft with GET/REPLY and addresses, V1 framing, and present legacy hand frames are not compatible with this HRP2 implementation despite any similarities.

### 9.4 Legacy palm interface and migration boundary

The current hand source uses `Serial1` at 921600 baud, 8N1, with RX/TX pin placeholders. It is a separate packed binary protocol, not HRP2:

| Packet | Layout | Size |
|---|---|---:|
| Command | `0xFA` + six int32 encoder-count targets + uint8 enable mask + XOR checksum | 27 B |
| Telemetry | `0xFB` + six int32 encoder counts + six int16 PWM outputs + uint8 status + XOR checksum | 39 B |

The legacy telemetry period is 20 ms (50 Hz nominal); current status byte is zero. The existing hand code drives DC motors via TB6612FNG drivers; do not treat this as the implemented final V2 palm actuator architecture. The HRP2 finger commands are normalized floats and are not interchangeable with these encoder-count targets. A direct hub-to-palm path or any legacy bridge requires explicit conversion/endpoint work. No such route is present in the reviewed hub or Teensy code.

**Source of truth:** This document describes the referenced Git source, not verified hardware behavior. Do not treat compilation, electrical checks, measured latency, physical actuation, or end-to-end operation as completed without test evidence.

---

## 10. Integration checklist for new contributors

The following is a practical handoff checklist; it is **not** a claim that these tests have already passed on physical hardware.

- [ ] Check out `master`, review the baseline commit and compile each of the three active HRP2 PlatformIO projects independently.
- [ ] Confirm `HARRPProtocol.h` and the Nano firmware compile in the appropriate Arduino Nano ESP32 PlatformIO environment.
- [ ] Verify GPIO27 → Nano D3 and Nano D2 → GPIO26 READY wiring, UART TX/RX crossing and 3.3 V electrical compatibility. Confirm signal directions against both boards before powering.
- [ ] Confirm UART startup, cold reset and two READY signals default to safe levels and recover afterward.
- [ ] Verify CRC32 with `123456789 → CBF43926` and the complete example error frame in Section 6.
- [ ] Verify a valid 99-byte arm frame and valid 47-byte finger frame travel unchanged from Wi-Fi to Teensy.
- [ ] During bench testing, calibrate wearable with `c`, verify ARM/FINGER cadence and payload field order, and confirm Teensy ARM acceptance and FINGER mailbox counters. Test stale IMU samples, invalid quaternions, typed FINGER helper rejection of out-of-range values, duplicated/out-of-order ARM sequences and new ARM session rejection. Do not expect palm motion.
- [ ] Use Teensy USB `s` and `e` to verify SENSOR and ERROR bytes through the hub with a test UDP receiver; the wearable's feedback handler is not implemented.
- [ ] Verify error frames reach local display/log and appropriate upstream destination; simulate queue overflow.
- [ ] Test malformed header, reserved IDs (including `0x04`, `0x10` and `0xFF`), bad length, corrupted CRC, truncated UART frame, and noise before a valid frame. Confirm rejection and the reserved counter on both UDP and UART.
- [ ] Test sustained 2 Mbps UART traffic, back-to-back frames, full-duplex traffic and READY flow control with a logic analyzer.
- [ ] Confirm that Wi-Fi silence alone does not close the socket or toggle UART READY; test actual station and AP failure recovery.
- [ ] Confirm that stale commands do not resume unexpectedly after link or producer restart; test this in final consuming controllers.
- [ ] Agree on real error-code definitions and fault/stop policies **before** enabling safety-relevant robotic motion.
- [ ] Update this document whenever a dataset definition, pin assignment, buffer policy or supported transport is changed.

### Expected interfaces from collaborating students

| Work package | Required contribution | Current owner/status |
|---|---|---|
| Arm control | Maintain implemented 76-byte schema; validate physical base/workspace and real-time execution | ARM decoding implemented; hardware motion disabled |
| Palm/fingers | Implement normalized command consumer, actuator mapping, HRP2 transport and local protection | Schema defined; palm route/endpoint pending |
| Sensors and return stream | Determine sensors, byte representation, sample rates, producer ownership, and consumer requirements | Assigned to another student; **TBD** |
| Errors and safety | Define global 00–99 codebook, severity, local fault response, stop/clear behavior | **TBD** |
| Communication hub | Maintain transport, validation, recovery, routing and local diagnostics; implement approved palm path and return integration | Current master source reviewed; physical validation pending |
| Thor integration | Implement equivalent frame transport, and separately integrate AI/planning application | Future stage |

---

## 11. Known limitations and deliberately open decisions

| Item | Status | Rationale / next action |
|---|---|---|
| Sensor application payload | **OPEN** | Sensor student will specify fields, data sizes, sampling and return path |
| Sensor sequence ownership | **OPEN** | Multiple independent sensor producers cannot share one sequence comparison without an agreed aggregator or new ID assignment |
| Error-code definitions | **OPEN** | 00–99 globally unique numbering is reserved; meanings and fault origins will be assigned later |
| Stop-triggering errors | **OPEN** | Local fault classification and control reaction to be designed separately |
| Error `00` semantics | **OPEN** | Do not assume global fault clear |
| Session restart acceptance | **BENCH POLICY IMPLEMENTED; final policy OPEN** | Teensy locks to first accepted ARM session until reset. Explicit safe producer restart/handoff required before operation |
| ARM/FINGER application values | **DEFINED** | Byte layout and normalized finger convention implemented; mechanical mapping, base alignment and workspace validation remain open |
| Teensy input for Nano D2 READY | **ASSIGNED IN CODE** | GPIO26; physical wiring and timing still require verification |
| Palm HRP2 routing/receiver | **OPEN** | FINGER currently ends in Teensy mailbox; direct hub-to-palm link is proposed; legacy hand protocol incompatible |
| Wearable feedback reception | **OPEN** | Hub emits SENSOR/ERROR UDP but wearable currently transmits only |
| Thor integration | **OPEN** | Preserve HRP2 where possible; choose physical interfaces and separate planning from transport |
| READY timing and parser capacity | **UNVERIFIED ON HARDWARE** | Validate with sustained full-duplex traffic, including backpressure and cold boot |
| Wi-Fi security | **DEVELOPMENT ONLY** | Harden credentials and define authorized sender model before deployment |
| Reliable delivery of every error | **NOT PROVIDED** | Bounded volatile queues, UDP transport and no ACK are insufficient for guaranteed event delivery |
| Compatibility with older HRP2 draft1b | **INCOMPATIBLE** | Update all endpoints together; signature alone cannot distinguish these two drafts |

## 12. Revision history

| Revision | Date | Description |
|---|---|---|
| **0.3** | 2026-12-14 | Synchronize with integrated master: document implemented ARM/FINGER schemas, sender/receiver behavior, READY pins, bench-test feedback, legacy palm protocol and pending palm/Thor topology. Wire format unchanged. |
| **0.2** | 2026-11-27 | Expand the dataset ID allocation space to 256 values; retain four implemented IDs and classify all 252 unassigned values as reserved. Document unchanged wire layout and library-driven UART reserved-ID counting. Update integration tests and baseline status. |
| **0.1** | 2026-11-13 | Initial student handoff draft. Documents fixed-routing HRP2, shared header, dataset registry, allocated sizes, CRC, Nano hardware interfaces, buffering and current open decisions. |

### Revision procedure

When changing the protocol, update **both** the relevant code definitions and this document in the same development cycle. Record: rationale, affected dataset IDs, exact old/new byte layouts, backward compatibility, test evidence, and the developer responsible. Application payload revisions should be owned and reviewed by the corresponding subsystem team.

---

**Project principle:** *Transport validated bytes; execute commands only in the responsible controller. Keep safety decisions local, and keep future dataset definitions explicit rather than inferred.*
