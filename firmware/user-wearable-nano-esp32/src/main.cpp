#include <Arduino.h>
#include <SPI.h>
#include "BNO08x_MultiSPI.h"
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_system.h>
#include <atomic>

// The IDE sketch can carry a local copy; a repository build can reuse the hub's.
#ifndef HARRP_ROBOT_WIFI_PASSWORD
#if __has_include("HARRPSecrets.h")
#include "HARRPSecrets.h"
#elif __has_include("../../robot-communication-nano-esp32/src/HARRPSecrets.h")
#include "../../robot-communication-nano-esp32/src/HARRPSecrets.h"
#else
#error "Copy the hub's local HARRPSecrets.h alongside the wearable sketch."
#endif
#endif

#include "HARRPProtocol.h"
#include "HARRPArmDataset.h"
#include "HARRPFingerDataset.h"
#include "UserKinematics.h"

// =========================
// IMU objects
// =========================
BNO08x imu1;
BNO08x imu2;
BNO08x imu3;

// =========================
// Pin definitions
// =========================
#define BNO08X_CS1   10
#define BNO08X_CS2   9
#define BNO08X_CS3   8
#define BNO08X_INT1  7
#define BNO08X_INT2  6
#define BNO08X_INT3  3
#define BNO08X_RST   4

#define ledRed       14
#define ledGreen     15
#define ledBlue      16

static constexpr int NUM_FINGERS = 6;

static constexpr int FLEX_ADC_PIN = A3;

static constexpr int MUX_S0 = A4;
static constexpr int MUX_S1 = A5;
static constexpr int MUX_S2 = A6;
static constexpr int MUX_S3 = A7;

// MUX channels for the 6 flex sensors
static constexpr uint8_t FLEX_MUX_CH[NUM_FINGERS] = {
  0,  // Thumb flex
  1,  // Thumb rotation
  2,  // Index
  3,  // Middle
  4,  // Ring
  5   // Pinkie
};

// Measured calibration voltages
static constexpr float FLEX_OPEN_V[NUM_FINGERS] = {
  1.90f,  // Thumb flex
  1.65f,  // Thumb rotation
  2.00f,  // Index
  2.00f,  // Middle
  2.00f,  // Ring
  2.00f   // Pinkie
};

static constexpr float FLEX_CLOSED_V[NUM_FINGERS] = {
  1.25f,  // Thumb flex
  1.30f,  // Thumb rotation
  1.16f,  // Index
  1.14f,  // Middle
  1.16f,  // Ring
  1.10f   // Pinkie
};

struct Kalman1D {
  float x;
  float p;
  float q;
  float r;
  bool initialized;

  void begin(float initialValue, float processNoise, float measurementNoise) {
    x = initialValue;
    p = 1.0f;
    q = processNoise;
    r = measurementNoise;
    initialized = true;
  }

  float update(float measurement) {
    if (!initialized) {
      begin(measurement, 0.00005f, 0.0008f);
      return measurement;
    }

    p = p + q;

    float k = p / (p + r);
    x = x + k * (measurement - x);
    p = (1.0f - k) * p;

    return x;
  }
};

Kalman1D flexKalman[NUM_FINGERS];

float flexVoltageRaw[NUM_FINGERS];
float flexVoltageFiltered[NUM_FINGERS];
float flexCommand[NUM_FINGERS];

void setupMuxPins() {
  pinMode(MUX_S0, OUTPUT);
  pinMode(MUX_S1, OUTPUT);
  pinMode(MUX_S2, OUTPUT);
  pinMode(MUX_S3, OUTPUT);

  digitalWrite(MUX_S0, LOW);
  digitalWrite(MUX_S1, LOW);
  digitalWrite(MUX_S2, LOW);
  digitalWrite(MUX_S3, LOW);
}

void selectMuxChannel(uint8_t channel) {
  digitalWrite(MUX_S0, (channel & 0x01) ? HIGH : LOW);
  digitalWrite(MUX_S1, (channel & 0x02) ? HIGH : LOW);
  digitalWrite(MUX_S2, (channel & 0x04) ? HIGH : LOW);
  digitalWrite(MUX_S3, (channel & 0x08) ? HIGH : LOW);

  delayMicroseconds(20);
}

float readMuxVoltage(uint8_t channel) {
  selectMuxChannel(channel);

  const int samples = 8;
  uint32_t totalMv = 0;

  for (int i = 0; i < samples; i++) {
    totalMv += analogReadMilliVolts(FLEX_ADC_PIN);
    delayMicroseconds(100);
  }

  float mv = (float)totalMv / (float)samples;
  return mv / 1000.0f;
}

float voltageToFlexCommand(float voltage, float openVoltage, float closedVoltage) {
  float denominator = openVoltage - closedVoltage;

  if (fabsf(denominator) < 0.05f) {
    return 0.0f;
  }

  float command = (openVoltage - voltage) / denominator;

  if (command < 0.0f) command = 0.0f;
  if (command > 1.0f) command = 1.0f;

  return command;
}

float applyDeadband(float value, float deadband) {
  if (value < deadband) {
    return 0.0f;
  }

  if (value > 1.0f - deadband) {
    return 1.0f;
  }

  return value;
}

// One channel per pass keeps all three 5 ms IMU streams serviced during
// the 6 x 8 ADC conversions. Only transmit after a complete scan.
bool sampleNextFlexChannel() {
  static int i = 0;
  const float rawV = readMuxVoltage(FLEX_MUX_CH[i]);
  const float filtV = flexKalman[i].update(rawV);
  const float cmd = voltageToFlexCommand(filtV, FLEX_OPEN_V[i], FLEX_CLOSED_V[i]);
  flexVoltageRaw[i] = rawV;
  flexVoltageFiltered[i] = filtV;
  flexCommand[i] = applyDeadband(cmd, 0.03f);
  if (++i < NUM_FINGERS) return false;
  i = 0;
  return true;
}

// =========================
// Wi-Fi config
// =========================
const char* WIFI_SSID = "robot";
constexpr char WIFI_PASS[] = HARRP_ROBOT_WIFI_PASSWORD;
static_assert(sizeof(WIFI_PASS) >= 9 && sizeof(WIFI_PASS) <= 64,
              "Set an 8-63 byte robot password in HARRPSecrets.h");
IPAddress ROBOT_IP(192, 168, 4, 1);
const uint16_t ROBOT_PORT = 5005;

WiFiUDP udp;
// =========================
// HRP2 configuration
// =========================

static constexpr uint32_t ARM_TX_PERIOD_MS = 10;
static constexpr uint32_t FINGER_TX_PERIOD_MS = 10;

static constexpr uint32_t UDP_BIND_RETRY_MS = 500;
static constexpr uint8_t UDP_FAILURE_LIMIT = 3;
static constexpr uint32_t WIFI_RETRY_PERIOD_MS = 2000;

// Producer session
static uint32_t sessionToken = 0;

// Independent dataset sequences
static uint32_t armSequence = 0;
static uint32_t fingerSequence = 0;

// Transmission timing
static uint32_t lastArmSendMs = 0;
static uint32_t lastFingerSendMs = 0;

// Communication diagnostics
static uint32_t armTxCount = 0;
static uint32_t fingerTxCount = 0;
static uint32_t txErrorCount = 0;
static uint32_t encodeErrorCount = 0;
static uint32_t udpRestarts = 0, bindErrors = 0, wifiLosses = 0;
static uint32_t imuResets = 0, reportRetries = 0, maxLoopGapMs = 0;
static uint8_t consecutiveTxFailures = 0;
static uint32_t lastJoinMs = 0, lastBindMs = 0;
static IPAddress boundIp;
static std::atomic<bool> lostStation{false};
// =========================
// Status flags
// =========================
bool imu_ok1 = false;
bool imu_ok2 = false;
bool imu_ok3 = false;
bool wifi_ok = false;

// =========================
// Timing
// =========================
static constexpr uint32_t USB_REPORT_MS = 1000;
static constexpr uint16_t ROTATION_PERIOD_MS = 5; // enableRotationVector takes ms, not Hz.
static constexpr uint32_t REPORT_RETRY_MS = 250;
static uint32_t lastUsbPrint = 0;

const uint32_t IMU_SPI_SPEED = 3000000;


struct Quat
{
    float w, x, y, z;

    bool valid;

    uint32_t timestampMs;
};

Quat q1 = {0, 0, 0, 0, false, 0};
Quat q2 = {0, 0, 0, 0, false, 0};
Quat q3 = {0, 0, 0, 0, false, 0};

// ============================================================
// ARM kinematics configuration
// ============================================================

static constexpr uint32_t MAX_IMU_AGE_MS = 150;

static bool kinematicsReady = false;
static const char* calibrationResult = "Send c to calibrate.";

static bool armPoseAvailable = false;

static bool armSamplesTransmitted = false;

static uint32_t lastArmSampleMs[3] = {0, 0, 0};

static uint32_t fkErrorCount = 0;

static UserKinematics::Pose lastArmPose{};

// =========================
// IMU setup helper
// =========================
struct ImuPoll {
  bool needsReport = false;
  uint32_t lastAttempt = 0;
};
ImuPoll poll1, poll2, poll3;

// Only used before the network starts. No delays in runtime reconfiguration.
bool configureAtBoot(BNO08x &imu, const char *name) {
  Serial.print("Setting reports for ");
  Serial.println(name);

  for (int attempt = 1; attempt <= 5; attempt++) {
    Serial.print(name);
    Serial.print(": report attempt ");
    Serial.println(attempt);

    imu.getSensorEvent();
    delay(100);

    bool ok = imu.enableRotationVector(ROTATION_PERIOD_MS);
    delay(200);

    if (ok) {
      Serial.print(name);
      Serial.println(": Rotation Vector enabled @ 200 Hz");
      return true;
    }
  }

  Serial.print(name);
  Serial.println(": FAILED to enable Rotation Vector");
  return false;
}

// =========================
// Wi-Fi and UDP lifecycle
// =========================
void onWifiEvent(WiFiEvent_t event) {
  // Arduino dispatches this callback from another task. Only loop() owns UDP.
  if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) lostStation.store(true);
}

void joinRobot() {
  lastJoinMs = millis();
  WiFi.begin(WIFI_SSID, WIFI_PASS);
}

void wifiInit() {
  WiFi.persistent(false);
  WiFi.onEvent(onWifiEvent);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  lastBindMs = millis() - UDP_BIND_RETRY_MS;
  joinRobot();
}

void closeUdp() {
  udp.stop();
  wifi_ok = false;
  consecutiveTxFailures = 0;
}

void serviceWiFi() {
  const uint32_t now = millis();
  const bool lost = lostStation.exchange(false);
  const bool connected = WiFi.status() == WL_CONNECTED;
  const IPAddress ip = connected ? WiFi.localIP() : IPAddress();
  if (lost) ++wifiLosses;
  if (wifi_ok && (lost || !connected || !(ip == boundIp))) {
    closeUdp();
    lastBindMs = now - UDP_BIND_RETRY_MS;
  }
  if (!connected) {
    if (uint32_t(now - lastJoinMs) >= WIFI_RETRY_PERIOD_MS) joinRobot();
    return;
  }
  if (wifi_ok || !uint32_t(ip) || uint32_t(now - lastBindMs) < UDP_BIND_RETRY_MS)
    return;

  lastBindMs = now;
  if (udp.begin(ROBOT_PORT) != 1) {
    ++bindErrors;
    udp.stop();
    return;
  }
  boundIp = ip;
  wifi_ok = true;
  consecutiveTxFailures = 0;
}

bool sendHRP2Frame(const HRP2::Frame& frame) {
  if (!wifi_ok || WiFi.status() != WL_CONNECTED) return false;
  if (HRP2::validate(frame.bytes, frame.length) != HRP2::Validation::Valid) {
    ++encodeErrorCount;
    return false;
  }

  // Never send a partial frame. A successful local send is not an ACK.
  if (udp.beginPacket(ROBOT_IP, ROBOT_PORT) == 1 &&
      udp.write(frame.bytes, frame.length) == frame.length &&
      udp.endPacket() == 1) {
    consecutiveTxFailures = 0;
    return true;
  }
  ++txErrorCount;
  if (++consecutiveTxFailures >= UDP_FAILURE_LIMIT) {
    ++udpRestarts;
    closeUdp();
    lastBindMs = millis(); // retry on the same port, without cycling the radio
  }
  return false; // Never queue a movement target for later replay.
}

void sendFingerDataset(uint32_t sampleTimestampMs)
{
    if (!wifi_ok)
    {
        return;
    }

    uint32_t now = millis();

    if (
        uint32_t(now - lastFingerSendMs) <
        FINGER_TX_PERIOD_MS
    )
    {
        return;
    }

    lastFingerSendMs = now;

    static_assert(
        NUM_FINGERS == HRP2Finger::FINGER_COUNT,
        "Finger count mismatch"
    );

    HRP2Finger::FingerDataset data{};

    data.sessionToken = sessionToken;
    data.sequence = fingerSequence++;
    data.timestampMs = sampleTimestampMs;

    for (int i = 0; i < NUM_FINGERS; ++i)
    {
        data.command[i] = flexCommand[i];
    }

    HRP2::Frame frame{};

    if (!HRP2Finger::encode(frame, data))
    {
        ++encodeErrorCount;
        return;
    }

    if (sendHRP2Frame(frame))
    {
        ++fingerTxCount;
    }
}



// =========================
// Poll one IMU without waiting for either SPI interrupt.
// =========================
void startPolling(BNO08x& imu, ImuPoll& poll, const char* name) {
  poll.needsReport = !configureAtBoot(imu, name);
  imu.wasReset(); // Consume the initial power-on notification.
  imu.startTimedSpiPolling();
}

void handleImu(BNO08x& imu, bool detected, ImuPoll& poll, Quat& sample) {
  if (!detected) return;
  const uint32_t now = millis();
  if (poll.needsReport && uint32_t(now - poll.lastAttempt) >= REPORT_RETRY_MS &&
      imu.spiReportReady()) {
    poll.lastAttempt = now;
    ++reportRetries;
    poll.needsReport = !imu.enableRotationVector(ROTATION_PERIOD_MS);
  }

  const bool gotSample = imu.getSensorEvent();
  // Check after servicing SH-2 so a reset in this very packet invalidates
  // all three samples before calibration or an ARM transmit can run.
  if (imu.wasReset()) {
    ++imuResets;
    q1.valid = q2.valid = q3.valid = false;
    UserKinematics::invalidateCalibration();
    calibrationResult = "IMU reset: ARM disabled. Send c after recovery.";
    armPoseAvailable = false;
    armSamplesTransmitted = false;
    poll.needsReport = true;
    poll.lastAttempt = now - REPORT_RETRY_MS;
    return;
  }

  if (uint32_t(now - sample.timestampMs) > MAX_IMU_AGE_MS) sample.valid = false;
  if (poll.needsReport || !gotSample ||
      imu.getSensorEventID() != SENSOR_REPORTID_ROTATION_VECTOR) return;

  sample.w = imu.getQuatReal();
  sample.x = imu.getQuatI();
  sample.y = imu.getQuatJ();
  sample.z = imu.getQuatK();
  // A long gap between the two SPI interrupts must not freshen old data.
  sample.timestampMs = imu.spiSampleMs();
  sample.valid = uint32_t(millis() - sample.timestampMs) <= MAX_IMU_AGE_MS &&
                 isfinite(sample.w) && isfinite(sample.x) &&
                 isfinite(sample.y) && isfinite(sample.z);
}

// ============================================================
// IMU measurement freshness
// ============================================================

bool imuSampleFresh(
    const Quat& sample,
    uint32_t now
)
{
    return
        sample.valid &&
        uint32_t(now - sample.timestampMs)
            <= MAX_IMU_AGE_MS;
}

bool allImuSamplesFresh(uint32_t now)
{
    return
        imuSampleFresh(q1, now) &&
        imuSampleFresh(q2, now) &&
        imuSampleFresh(q3, now);
}

// ============================================================
// Quaternion type conversion
// ============================================================

UserKinematics::Quaternion convertQuaternion(
    const Quat& sample
)
{
    return
    {
        sample.w,
        sample.x,
        sample.y,
        sample.z
    };
}

// ============================================================
// Calibration
// ============================================================

bool calibrateArm()
{
    if (!kinematicsReady)
    {
        calibrationResult = "Calibration refused: FK self-test failed.";

        return false;
    }

    uint32_t now = millis();

    if (!allImuSamplesFresh(now))
    {
        calibrationResult = "Calibration refused: stale IMU data.";

        return false;
    }

    bool success = UserKinematics::calibrate(
        convertQuaternion(q1),
        convertQuaternion(q2),
        convertQuaternion(q3)
    );

    armPoseAvailable = false;
    armSamplesTransmitted = false;

    calibrationResult = success ? "ARM calibration successful." : "ARM calibration failed.";

    return success;
}

// ============================================================
// USB calibration command
// ============================================================

void serviceCalibration()
{
    for (uint8_t i = 0; i < 8 && Serial.available() > 0; ++i)
    {
        int command = Serial.read();

        if (command == 'c' || command == 'C')
        {
            calibrateArm();
        }
    }
}


// ============================================================
// Copy quaternion to HRP2 representation
// ============================================================

void copyQuaternion(
    float destination[4],
    const UserKinematics::Quaternion& source
)
{
    destination[0] = source.w;
    destination[1] = source.x;
    destination[2] = source.y;
    destination[3] = source.z;
}

// ============================================================
// ARM transmission
// ============================================================

void sendArmDataset()
{
    if (!kinematicsReady || !wifi_ok)
    {
        return;
    }

    if (!UserKinematics::isCalibrated())
    {
        return;
    }

    uint32_t now = millis();

    if (
        uint32_t(now - lastArmSendMs) <
        ARM_TX_PERIOD_MS
    )
    {
        return;
    }

    if (!allImuSamplesFresh(now))
    {
        return;
    }

    // Require a new measurement from every IMU.

    if (armSamplesTransmitted)
    {
        if (
            q1.timestampMs == lastArmSampleMs[0] ||
            q2.timestampMs == lastArmSampleMs[1] ||
            q3.timestampMs == lastArmSampleMs[2]
        )
        {
            return;
        }
    }

    lastArmSendMs = now;

    // ========================================================
    // Forward kinematics
    // ========================================================

    UserKinematics::Pose pose{};

    if (
        !UserKinematics::calculate(
            convertQuaternion(q1),
            convertQuaternion(q2),
            convertQuaternion(q3),
            pose
        )
    )
    {
        ++fkErrorCount;

        return;
    }

    // ========================================================
    // Construct HRP2 ARM dataset
    // ========================================================

    HRP2Arm::ArmDataset data{};

    data.sessionToken = sessionToken;

    data.sequence = armSequence++;

    // Use oldest contributing measurement timestamp.

    uint32_t oldestAge = now - q1.timestampMs;

    uint32_t age2 = now - q2.timestampMs;
    uint32_t age3 = now - q3.timestampMs;

    if (age2 > oldestAge)
    {
        oldestAge = age2;
    }

    if (age3 > oldestAge)
    {
        oldestAge = age3;
    }

    data.timestampMs = now - oldestAge;

    // ========================================================
    // Cartesian TCP target [metres]
    // ========================================================

    data.targetPosition[0] = pose.position.x;
    data.targetPosition[1] = pose.position.y;
    data.targetPosition[2] = pose.position.z;

    // ========================================================
    // Target orientation and posture
    // ========================================================

    copyQuaternion(
        data.targetOrientation,
        pose.orientation
    );

    copyQuaternion(
        data.upperArmOrientation,
        pose.upperArm
    );

    copyQuaternion(
        data.forearmOrientation,
        pose.forearm
    );

    copyQuaternion(
        data.palmOrientation,
        pose.palm
    );

    // ========================================================
    // Encoding
    // ========================================================

    HRP2::Frame frame{};

    if (!HRP2Arm::encode(frame, data))
    {
        ++encodeErrorCount;

        return;
    }

    // ========================================================
    // Transmission
    // ========================================================

    if (sendHRP2Frame(frame))
    {
        ++armTxCount;

        lastArmPose = pose;

        armPoseAvailable = true;

        lastArmSampleMs[0] = q1.timestampMs;
        lastArmSampleMs[1] = q2.timestampMs;
        lastArmSampleMs[2] = q3.timestampMs;

        armSamplesTransmitted = true;
    }
}


void printFlexDebug(Print& out) {
  out.println("Finger readings:");

  for (int i = 0; i < NUM_FINGERS; i++) {
    out.print(i);
    out.print(" raw=");
    out.print(flexVoltageRaw[i], 3);
    out.print("V filtered=");
    out.print(flexVoltageFiltered[i], 3);
    out.print("V command=");
    out.println(flexCommand[i], 3);
  }

  out.println();
}


void printKinematicsDebug(Print& out)
{
    constexpr float RAD_TO_DEG_F =
        57.29577951308232f;

    out.println();
    out.println("===== ARM KINEMATICS =====");

    out.print("Self-test: ");
    out.println(
        kinematicsReady ? "PASS" : "FAIL"
    );

    out.print("Calibrated: ");
    out.println(
        UserKinematics::isCalibrated()
            ? "YES"
            : "NO"
    );

    out.print("IMU data fresh: ");
    out.println(
        allImuSamplesFresh(millis())
            ? "YES"
            : "NO"
    );

    out.print("FK errors: ");
    out.println(fkErrorCount);

    if (!armPoseAvailable)
    {
        out.println("TCP: unavailable");

        return;
    }

    const auto& pose = lastArmPose;

    // Cartesian target.

    out.print("Last TX TCP [mm]: ");

    out.print(pose.position.x * 1000.0f, 2);
    out.print(", ");

    out.print(pose.position.y * 1000.0f, 2);
    out.print(", ");

    out.println(pose.position.z * 1000.0f, 2);

    // Target orientation.

    out.print("TCP quaternion: ");

    out.print(pose.orientation.w, 4);
    out.print(", ");

    out.print(pose.orientation.x, 4);
    out.print(", ");

    out.print(pose.orientation.y, 4);
    out.print(", ");

    out.println(pose.orientation.z, 4);

    // Reconstructed wrist angles.

    out.print("Q5 [deg]: ");
    out.println(
        pose.wrist.q5 * RAD_TO_DEG_F,
        2
    );

    out.print("Q6 [deg]: ");
    out.println(
        pose.wrist.q6 * RAD_TO_DEG_F,
        2
    );

    out.print("Q7 [deg]: ");
    out.println(
        pose.wrist.q7 * RAD_TO_DEG_F,
        2
    );

    // First wrist rotation centre.

    out.print("Q6 position [mm]: ");

    out.print(pose.q6Position.x * 1000.0f, 2);
    out.print(", ");

    out.print(pose.q6Position.y * 1000.0f, 2);
    out.print(", ");

    out.println(pose.q6Position.z * 1000.0f, 2);

    // Second wrist rotation centre.

    out.print("Q7 position [mm]: ");

    out.print(pose.q7Position.x * 1000.0f, 2);
    out.print(", ");

    out.print(pose.q7Position.y * 1000.0f, 2);
    out.print(", ");

    out.println(pose.q7Position.z * 1000.0f, 2);

    out.println("==========================");
}


// Format one bounded snapshot per second, only with a monitor attached.
// Never wait for the host to drain a full USB transmit buffer.
struct UsbReport : public Print {
  uint8_t bytes[2048];
  size_t used = 0, offset = 0;

  size_t write(uint8_t c) override {
    if (used >= sizeof(bytes)) return 0;
    bytes[used++] = c;
    return 1;
  }
} usbReport;

void printImu(Print& out, const char* label, const Quat& q) {
  out.print(label);
  if (!q.valid) {
    out.println("stale");
    return;
  }
  out.print(q.w, 3); out.print(", ");
  out.print(q.x, 3); out.print(", ");
  out.print(q.y, 3); out.print(", ");
  out.println(q.z, 3);
}

void formatReport(Print& out) {
  out.println("===== HRP2 COMMUNICATION =====");
  out.print("Session: "); out.println(sessionToken);
  out.print("UDP ready: "); out.println(wifi_ok ? "YES" : "NO");
  out.print("ARM TX: "); out.println(armTxCount);
  out.print("FINGER TX: "); out.println(fingerTxCount);
  out.print("TX errors: "); out.println(txErrorCount);
  out.print("Encoding errors: "); out.println(encodeErrorCount);
  out.print("WiFi losses: "); out.println(wifiLosses);
  out.print("UDP restarts: "); out.println(udpRestarts);
  out.print("Bind errors: "); out.println(bindErrors);
  out.print("IMU resets: "); out.println(imuResets);
  out.print("Report retries: "); out.println(reportRetries);
  out.print("Max loop gap ms: "); out.println(maxLoopGapMs);
  out.println(calibrationResult);
  printImu(out, "q1: ", q1);
  printImu(out, "q2: ", q2);
  printImu(out, "q3: ", q3);
  printKinematicsDebug(out);
  printFlexDebug(out);
}

void serviceUsbReport(uint32_t now) {
  if (!Serial) {
    usbReport.offset = usbReport.used = 0;
    return;
  }
  if (usbReport.offset == usbReport.used) {
    if (uint32_t(now - lastUsbPrint) < USB_REPORT_MS) return;
    lastUsbPrint = now;
    usbReport.offset = usbReport.used = 0;
    formatReport(usbReport);
  }
  const int available = Serial.availableForWrite();
  if (available <= 0) return;
  size_t count = usbReport.used - usbReport.offset;
  if (count > size_t(available)) count = size_t(available);
  if (count > 96) count = 96;
  usbReport.offset += Serial.write(usbReport.bytes + usbReport.offset, count);
}

// =========================
// Arduino setup
// =========================
void setup() {
  pinMode(ledRed, OUTPUT);
  pinMode(ledGreen, OUTPUT);
  pinMode(ledBlue, OUTPUT);

  delay(2000);
  Serial.begin(2000000);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);
#endif
  delay(1000);

  Serial.println("BOOT START");

  SPI.begin(13, 12, 11);

pinMode(BNO08X_CS1, OUTPUT);
pinMode(BNO08X_CS2, OUTPUT);
pinMode(BNO08X_CS3, OUTPUT);
pinMode(BNO08X_RST, OUTPUT);
digitalWrite(BNO08X_RST, LOW);
delay(20);
digitalWrite(BNO08X_RST, HIGH);
delay(200);
digitalWrite(BNO08X_CS1, HIGH);
digitalWrite(BNO08X_CS2, HIGH);
digitalWrite(BNO08X_CS3, HIGH);

  delay(500);

digitalWrite(BNO08X_CS1, HIGH);
digitalWrite(BNO08X_CS2, HIGH);
digitalWrite(BNO08X_CS3, HIGH);
delay(200);

imu_ok1 = imu1.beginSPI(BNO08X_CS1, BNO08X_INT1, BNO08X_RST, IMU_SPI_SPEED);
delay(300);

imu_ok2 = imu2.beginSPI(BNO08X_CS2, BNO08X_INT2, BNO08X_RST, IMU_SPI_SPEED);
delay(300);

imu_ok3 = imu3.beginSPI(BNO08X_CS3, BNO08X_INT3, BNO08X_RST, IMU_SPI_SPEED);
delay(500);

if (imu_ok1) {
  Serial.println("IMU1 detected.");
} else {
  Serial.println("IMU1 not detected. Continuing without IMU1.");
}

if (imu_ok2) {
  Serial.println("IMU2 detected.");
} else {
  Serial.println("IMU2 not detected. Continuing without IMU2.");
}

if (imu_ok3) {
  Serial.println("IMU3 detected.");
} else {
  Serial.println("IMU3 not detected. Continuing without IMU3.");
}

delay(500);

if (imu_ok1) imu1.getSensorEvent();
delay(150);
if (imu_ok2) imu2.getSensorEvent();
delay(150);
if (imu_ok3) imu3.getSensorEvent();
delay(300);

if (imu_ok1) {
  startPolling(imu1, poll1, "IMU1");
}

delay(300);

if (imu_ok2) {
  startPolling(imu2, poll2, "IMU2");
}

delay(300);

if (imu_ok3) {
  startPolling(imu3, poll3, "IMU3");
}

delay(500);

  // Initialize HRP2 producer session.

do
{
    sessionToken = esp_random();
}
while (sessionToken == 0);

Serial.print("HRP2 session: ");
Serial.println(sessionToken);

  wifiInit();

  setupMuxPins();

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  for (int i = 0; i < NUM_FINGERS; i++) {
    flexKalman[i].begin(FLEX_OPEN_V[i], 0.00005f, 0.0008f);
    flexVoltageRaw[i] = FLEX_OPEN_V[i];
    flexVoltageFiltered[i] = FLEX_OPEN_V[i];
    flexCommand[i] = 0.0f;
  }
  // ============================================================
// Kinematics startup self-test
// ============================================================

kinematicsReady = UserKinematics::selfTest();

if (kinematicsReady)
{
    Serial.println("FK self-test PASSED.");

    Serial.print("Maximum TCP reach [mm]: ");

    Serial.println(
        UserKinematics::MAX_REACH_M * 1000.0f,
        2
    );

    Serial.println(
        "ARM calibration required. Send 'c'."
    );
}
else
{
    Serial.println("FK self-test FAILED.");

    Serial.println(
        "ARM transmission disabled."
    );
}
  Serial.println("BOOT COMPLETE");
}

// =========================
// Arduino loop
// =========================
void loop() {
  const uint32_t start = millis();
  static uint32_t previousStart = start;
  const uint32_t gap = start - previousStart;
  if (gap > maxLoopGapMs) maxLoopGapMs = gap;
  previousStart = start;

  handleImu(imu1, imu_ok1, poll1, q1);
  handleImu(imu2, imu_ok2, poll2, q2);
  handleImu(imu3, imu_ok3, poll3, q3);

  // ===== WIFI RECONNECT MANAGER =====
  serviceWiFi();

  const bool wifiConnected = wifi_ok;
  const uint32_t now = millis();

  // ===== LED STATE MACHINE =====
  static uint32_t lastBlink = 0;
  static bool ledState = false;

  const bool imuError = !allImuSamplesFresh(now);

  if (imuError) {
    if (now - lastBlink >= 300) {
      lastBlink = now;
      ledState = !ledState;

      digitalWrite(ledRed, !ledState);
      digitalWrite(ledGreen, HIGH);
      digitalWrite(ledBlue, HIGH);
    }
  }
  else if (!wifiConnected) {
    if (now - lastBlink >= 300) {
      lastBlink = now;
      ledState = !ledState;

      digitalWrite(ledRed, HIGH);
      digitalWrite(ledGreen, HIGH);
      digitalWrite(ledBlue, !ledState);
    }
  }
  else {
    digitalWrite(ledRed, HIGH);
    digitalWrite(ledGreen, LOW);
    digitalWrite(ledBlue, HIGH);
  }

  const bool scanComplete = sampleNextFlexChannel();
  const uint32_t flexSampleTimestampMs = millis();
  serviceCalibration();
  sendArmDataset();
  if (scanComplete) sendFingerDataset(flexSampleTimestampMs);

  serviceUsbReport(millis());
}
