#include <Arduino.h>
#include <SPI.h>
#include "BNO08x_MultiSPI.h"
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_system.h>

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

void readFlexSensors() {
  for (int i = 0; i < NUM_FINGERS; i++) {
    float rawV = readMuxVoltage(FLEX_MUX_CH[i]);
    float filtV = flexKalman[i].update(rawV);
    float cmd = voltageToFlexCommand(filtV, FLEX_OPEN_V[i], FLEX_CLOSED_V[i]);

    cmd = applyDeadband(cmd, 0.03f);

    flexVoltageRaw[i] = rawV;
    flexVoltageFiltered[i] = filtV;
    flexCommand[i] = cmd;
  }
}

// =========================
// Wi-Fi config
// =========================
const char* WIFI_SSID = "robot";
const char* WIFI_PASS = "12345678";
IPAddress ROBOT_IP(192, 168, 4, 1);
const uint16_t ROBOT_PORT = 5005;

WiFiUDP udp;
// =========================
// HRP2 configuration
// =========================

static constexpr uint32_t ARM_TX_PERIOD_MS = 10;
static constexpr uint32_t FINGER_TX_PERIOD_MS = 10;

static constexpr uint32_t WIFI_CHECK_PERIOD_MS = 500;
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
static uint32_t lastPrint = 0;
static uint32_t lastFlash = 0;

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

static bool armPoseAvailable = false;

static bool armSamplesTransmitted = false;

static uint32_t lastArmSampleMs[3] = {0, 0, 0};

static uint32_t fkErrorCount = 0;

static UserKinematics::Pose lastArmPose{};

// =========================
// IMU setup helper
// =========================
bool setReports(BNO08x &imu, const char *name) {
  Serial.print("Setting reports for ");
  Serial.println(name);

  for (int attempt = 1; attempt <= 5; attempt++) {
    Serial.print(name);
    Serial.print(": report attempt ");
    Serial.println(attempt);

    imu.getSensorEvent();
    delay(100);

    bool ok = imu.enableRotationVector(200);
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
// Wi-Fi setup
// =========================
bool wifiInit(uint32_t timeoutMs = 8000) {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  Serial.print("WiFi connecting");
  uint32_t start = millis();

  while (WiFi.status() != WL_CONNECTED && (millis() - start) < timeoutMs) {
    delay(250);
    Serial.print(".");
  }

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("\nWiFi timeout, continuing without network");
    return false;
  }

  Serial.println("\nWiFi connected.");
  Serial.print("User IP: ");
  Serial.println(WiFi.localIP());

  if (udp.begin(ROBOT_PORT) != 1)
{
    Serial.println("UDP initialization failed.");
    return false;
}

Serial.println("UDP ready.");

return true;
}


void serviceWiFi()
{
    static uint32_t lastWifiCheck = 0;
    static uint32_t lastReconnectAttempt = 0;

    uint32_t now = millis();

    bool connected =
        WiFi.status() == WL_CONNECTED;

    if (!connected && wifi_ok)
    {
        udp.stop();

        wifi_ok = false;

        Serial.println("[WiFi] Connection lost.");
    }

    if (
        uint32_t(now - lastWifiCheck) <
        WIFI_CHECK_PERIOD_MS
    )
    {
        return;
    }

    lastWifiCheck = now;

    if (connected)
    {
        if (!wifi_ok)
        {
            udp.stop();

            wifi_ok =
                udp.begin(ROBOT_PORT) == 1;

            if (wifi_ok)
            {
                Serial.println(
                    "[WiFi] UDP connection restored."
                );
            }
        }

        return;
    }

    if (
        uint32_t(now - lastReconnectAttempt) <
        WIFI_RETRY_PERIOD_MS
    )
    {
        return;
    }

    lastReconnectAttempt = now;

    Serial.println("[WiFi] Reconnecting...");

    WiFi.disconnect();

    WiFi.begin(WIFI_SSID, WIFI_PASS);
}


bool sendHRP2Frame(const HRP2::Frame& frame)
{
    if (!wifi_ok)
    {
        return false;
    }

    if (WiFi.status() != WL_CONNECTED)
    {
        return false;
    }

    if (
        HRP2::validate(frame.bytes, frame.length) !=
        HRP2::Validation::Valid
    )
    {
        ++encodeErrorCount;
        return false;
    }

    if (udp.beginPacket(ROBOT_IP, ROBOT_PORT) != 1)
    {
        ++txErrorCount;
        return false;
    }

    size_t written = udp.write(
        frame.bytes,
        frame.length
    );

    bool sent = udp.endPacket() == 1;

    if (written != frame.length || !sent)
    {
        ++txErrorCount;
        return false;
    }

    return true;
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
// Read one IMU and send one packet
// =========================

void handleImu(
    BNO08x& imu,
    bool imu_ok,
    const char* name,
    Quat& sample
)
{
    if (!imu_ok)
    {
        sample.valid = false;
        return;
    }

    if (imu.wasReset())
{
    q1.valid = false;
    q2.valid = false;
    q3.valid = false;

    UserKinematics::invalidateCalibration();

    armPoseAvailable = false;
    armSamplesTransmitted = false;

    Serial.println(
        "ARM calibration invalidated by IMU reset."
    );
        Serial.print(name);

        Serial.println(
            " was reset; re-enabling reports..."
        );

        if (!setReports(imu, name))
        {
            Serial.print(name);

            Serial.println(
                " report re-enable failed."
            );

            return;
        }
    }

    if (
        imu.getSensorEvent() &&
        imu.getSensorEventID() ==
        SENSOR_REPORTID_ROTATION_VECTOR
    )
    {
        sample.w = imu.getQuatReal();
        sample.x = imu.getQuatI();
        sample.y = imu.getQuatJ();
        sample.z = imu.getQuatK();

        sample.timestampMs = millis();

        sample.valid =
            isfinite(sample.w) &&
            isfinite(sample.x) &&
            isfinite(sample.y) &&
            isfinite(sample.z);
    }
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
        Serial.println(
            "Calibration refused: FK self-test failed."
        );

        return false;
    }

    uint32_t now = millis();

    if (!allImuSamplesFresh(now))
    {
        Serial.println(
            "Calibration refused: stale IMU data."
        );

        return false;
    }

    bool success = UserKinematics::calibrate(
        convertQuaternion(q1),
        convertQuaternion(q2),
        convertQuaternion(q3)
    );

    armPoseAvailable = false;
    armSamplesTransmitted = false;

    Serial.println(
        success
            ? "ARM calibration successful."
            : "ARM calibration failed."
    );

    return success;
}

// ============================================================
// USB calibration command
// ============================================================

void serviceCalibration()
{
    while (Serial.available())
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


void printFlexDebug() {
  Serial.println("Finger readings:");

  for (int i = 0; i < NUM_FINGERS; i++) {
    Serial.print(i);
    Serial.print(" raw=");
    Serial.print(flexVoltageRaw[i], 3);
    Serial.print("V filtered=");
    Serial.print(flexVoltageFiltered[i], 3);
    Serial.print("V command=");
    Serial.println(flexCommand[i], 3);
  }

  Serial.println();
}


void printKinematicsDebug()
{
    constexpr float RAD_TO_DEG_F =
        57.29577951308232f;

    Serial.println();
    Serial.println("===== ARM KINEMATICS =====");

    Serial.print("Self-test: ");
    Serial.println(
        kinematicsReady ? "PASS" : "FAIL"
    );

    Serial.print("Calibrated: ");
    Serial.println(
        UserKinematics::isCalibrated()
            ? "YES"
            : "NO"
    );

    Serial.print("IMU data fresh: ");
    Serial.println(
        allImuSamplesFresh(millis())
            ? "YES"
            : "NO"
    );

    Serial.print("FK errors: ");
    Serial.println(fkErrorCount);

    if (!armPoseAvailable)
    {
        Serial.println("TCP: unavailable");

        return;
    }

    const auto& pose = lastArmPose;

    // Cartesian target.

    Serial.print("Last TX TCP [mm]: ");

    Serial.print(pose.position.x * 1000.0f, 2);
    Serial.print(", ");

    Serial.print(pose.position.y * 1000.0f, 2);
    Serial.print(", ");

    Serial.println(pose.position.z * 1000.0f, 2);

    // Target orientation.

    Serial.print("TCP quaternion: ");

    Serial.print(pose.orientation.w, 4);
    Serial.print(", ");

    Serial.print(pose.orientation.x, 4);
    Serial.print(", ");

    Serial.print(pose.orientation.y, 4);
    Serial.print(", ");

    Serial.println(pose.orientation.z, 4);

    // Reconstructed wrist angles.

    Serial.print("Q5 [deg]: ");
    Serial.println(
        pose.wrist.q5 * RAD_TO_DEG_F,
        2
    );

    Serial.print("Q6 [deg]: ");
    Serial.println(
        pose.wrist.q6 * RAD_TO_DEG_F,
        2
    );

    Serial.print("Q7 [deg]: ");
    Serial.println(
        pose.wrist.q7 * RAD_TO_DEG_F,
        2
    );

    // First wrist rotation centre.

    Serial.print("Q6 position [mm]: ");

    Serial.print(pose.q6Position.x * 1000.0f, 2);
    Serial.print(", ");

    Serial.print(pose.q6Position.y * 1000.0f, 2);
    Serial.print(", ");

    Serial.println(pose.q6Position.z * 1000.0f, 2);

    // Second wrist rotation centre.

    Serial.print("Q7 position [mm]: ");

    Serial.print(pose.q7Position.x * 1000.0f, 2);
    Serial.print(", ");

    Serial.print(pose.q7Position.y * 1000.0f, 2);
    Serial.print(", ");

    Serial.println(pose.q7Position.z * 1000.0f, 2);

    Serial.println("==========================");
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

imu1.getSensorEvent();
delay(150);
imu2.getSensorEvent();
delay(150);
imu3.getSensorEvent();
delay(300);

if (imu_ok1) {
  imu_ok1 = setReports(imu1, "IMU1");
}

delay(300);

if (imu_ok2) {
  imu_ok2 = setReports(imu2, "IMU2");
}

delay(300);

if (imu_ok3) {
  imu_ok3 = setReports(imu3, "IMU3");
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

  wifi_ok = wifiInit();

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
  uint32_t now = millis();

  handleImu(imu1, imu_ok1, "IMU1", q1);
  handleImu(imu2, imu_ok2, "IMU2", q2);
  handleImu(imu3, imu_ok3, "IMU3", q3);

  // ===== WIFI RECONNECT MANAGER =====
  serviceWiFi();

bool wifiConnected = wifi_ok;

now = millis();

  // ===== LED STATE MACHINE =====
  static uint32_t lastBlink = 0;
  static bool ledState = false;

  bool imuError = !(imu_ok1 && imu_ok2 && imu_ok3);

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

  // Acquire and process flex measurements.

readFlexSensors();

uint32_t flexSampleTimestampMs = millis();

// Process USB calibration commands.

serviceCalibration();

// Generate and transmit Cartesian ARM target.

sendArmDataset();

// Transmit independent FINGER dataset.

sendFingerDataset(flexSampleTimestampMs);

// Refresh diagnostic time.

now = millis();

  // ===== UNIFIED USB DEBUG =====
  if (now - lastUsbPrint >= 1000) {
    lastUsbPrint = now;
    printKinematicsDebug();

    Serial.println();
Serial.println("===== HRP2 COMMUNICATION =====");

Serial.print("Session: ");
Serial.println(sessionToken);

Serial.print("UDP ready: ");
Serial.println(wifi_ok ? "YES" : "NO");

Serial.print("ARM TX: ");
Serial.println(armTxCount);

Serial.print("FINGER TX: ");
Serial.println(fingerTxCount);

Serial.print("TX errors: ");
Serial.println(txErrorCount);

Serial.print("Encoding errors: ");
Serial.println(encodeErrorCount);

Serial.println("==============================");

    Serial.print("[IMU] ");

    Serial.print("1:");
    Serial.print(q1.valid ? "OK " : "NO ");

    Serial.print("| 2:");
    Serial.print(q2.valid ? "OK " : "NO ");

    Serial.print("| 3:");
    Serial.print(q3.valid ? "OK " : "NO ");

    Serial.print(" || ");

    if (q1.valid) {
      Serial.print("q1(");
      Serial.print(q1.w,3); Serial.print(",");
      Serial.print(q1.x,3); Serial.print(",");
      Serial.print(q1.y,3); Serial.print(",");
      Serial.print(q1.z,3); Serial.print(") ");
    }

    if (q2.valid) {
      Serial.print("q2(");
      Serial.print(q2.w,3); Serial.print(",");
      Serial.print(q2.x,3); Serial.print(",");
      Serial.print(q2.y,3); Serial.print(",");
      Serial.print(q2.z,3); Serial.print(") ");
    }

    if (q3.valid) {
      Serial.print("q3(");
      Serial.print(q3.w,3); Serial.print(",");
      Serial.print(q3.x,3); Serial.print(",");
      Serial.print(q3.y,3); Serial.print(",");
      Serial.print(q3.z,3); Serial.print(") ");
    }

    Serial.println();
    printFlexDebug();
  }

  //delay(1);
}