// HARRP V2.0 Teensy 4.1 FreeRTOS control software v1.07
// Seven-DOF kinematics and Dynamixel interface.
// Hardware motor transmission remains disabled.

#include <Arduino.h>
#include <math.h>
#include "HARRPProtocol.h"
#include "arduino_freertos.h"
#include "queue.h"
#include "Dynamixel2Arduino.h"
#include "HARRPArmDataset.h"




// ============================================================
// Configuration
// ============================================================

namespace Config
{
constexpr uint32_t SERIAL_BAUD = 115200;

// ============================================================
// HRP2 communication configuration
// ============================================================

constexpr bool COMMUNICATION_TEST_MODE = true;

constexpr uint32_t HUB_UART_BAUD = 2000000;

constexpr uint8_t TEENSY_READY_PIN = 27;

// Additional hardware UART receive storage.
constexpr size_t HUB_RX_BUFFER_SIZE = 4096;

// Reserve capacity for frames already in transmission
// and UART hardware buffering.
constexpr size_t HUB_RX_HEADROOM =
    2 * HRP2::MAX_FRAME + 128;

// Maximum number of bytes processed per task iteration.
constexpr size_t HUB_RX_BYTES_PER_PASS = 1024;

// Incomplete UART frame timeout.
constexpr uint32_t HUB_RX_TIMEOUT_MS = 20;

// Communication task runs once per RTOS tick.
constexpr TickType_t COMMUNICATION_PERIOD = 1;

constexpr uint16_t COMMUNICATION_STACK_DEPTH = 1024;

constexpr uint8_t COMMUNICATION_PRIORITY = 3;

// Nano receiver-readiness input.
// GPIO assignment has not yet been finalized.
constexpr int NANO_READY_PIN = -1;

// Additional UART transmit buffer.
constexpr size_t HUB_TX_BUFFER_SIZE = 512;

// Number of pending error events.
constexpr uint8_t HUB_ERROR_QUEUE_DEPTH = 8;

static_assert(
    HUB_TX_BUFFER_SIZE > HRP2::MAX_FRAME,
    "UART TX buffer must accommodate a complete frame"
);

static_assert(
    HUB_RX_BUFFER_SIZE > HUB_RX_HEADROOM,
    "Insufficient HRP2 receive buffer"
);

constexpr TickType_t SAFETY_PERIOD =
    pdMS_TO_TICKS(5);       // 200 Hz

constexpr TickType_t CONTROL_PERIOD =
    pdMS_TO_TICKS(10);      // 100 Hz

constexpr TickType_t TRAJECTORY_PERIOD =
    pdMS_TO_TICKS(10);  // 100 Hz

constexpr TickType_t MOTOR_PERIOD =
    pdMS_TO_TICKS(10);      // 100 Hz

constexpr TickType_t DIAGNOSTIC_PERIOD =
    pdMS_TO_TICKS(1000);    // 1 Hz

// FreeRTOS stack depths are expressed in StackType_t units,
// not bytes. On Teensy 4.1 this will normally mean 32-bit words.
constexpr uint16_t SAFETY_STACK_DEPTH = 512;
constexpr uint16_t CONTROL_STACK_DEPTH = 1024;
constexpr uint16_t TRAJECTORY_STACK_DEPTH = 768;
constexpr uint16_t MOTOR_STACK_DEPTH = 768;
constexpr uint16_t DIAGNOSTIC_STACK_DEPTH = 512;

constexpr uint8_t JOINT_COUNT = 7;
constexpr uint8_t ALL_JOINTS_ONLINE_MASK = 0x7F;

// A remote sender cannot keep a target valid indefinitely.
constexpr uint32_t MAX_TARGET_VALIDITY_MS = 250;
constexpr float TARGET_LINEAR_VELOCITY_M_S = 0.10f;
constexpr float TARGET_ANGULAR_VELOCITY_RAD_S = 0.50f;

constexpr uint8_t UPPER_ARM_VALID = 0x01;
constexpr uint8_t FOREARM_VALID   = 0x02;
constexpr uint8_t PALM_VALID      = 0x04;

// A joint command must be regenerated regularly.
constexpr uint32_t JOINT_COMMAND_VALIDITY_MS = 50;

// Maximum age of measured motor feedback.
constexpr uint32_t JOINT_STATE_MAX_AGE_MS = 100;

constexpr uint32_t JOINT_GOAL_VALIDITY_MS = 50;

constexpr uint32_t TASK_WATCHDOG_MS = 300;
constexpr uint32_t TASK_WATCHDOG_BOOT_GRACE_MS = 2000;

// Hardware configuration — NOT YET VERIFIED
constexpr bool ESTOP_PIN_CONFIGURED = false;
constexpr uint8_t ESTOP_PIN = 255;
constexpr uint8_t ESTOP_RELEASED_LEVEL = arduino::LOW;

constexpr bool MOTOR_ENABLE_PIN_CONFIGURED = false;
constexpr uint8_t MOTOR_ENABLE_PIN = 255;
constexpr uint8_t MOTOR_ENABLE_DISABLED_LEVEL = arduino::LOW;

// Physical joint limits — NOT YET CONFIGURED
constexpr bool JOINT_LIMITS_CONFIGURED = false;
constexpr bool KINEMATICS_CONFIGURED = false;

constexpr float JOINT_MIN_RAD[7] =
    {0, 0, 0, 0, 0, 0, 0};

constexpr float JOINT_MAX_RAD[7] =
    {0, 0, 0, 0, 0, 0, 0};

constexpr float JOINT_MAX_VELOCITY_RAD_S[7] =
    {0, 0, 0, 0, 0, 0, 0};

constexpr float JOINT_MAX_ACCEL_RAD_S2[7] =
    {0, 0, 0, 0, 0, 0, 0};


// Keep false until all of these are implemented and tested:
// - emergency-stop input
// - hardware motor-enable output
// - joint feedback
// - joint limits
// - inverse kinematics
// - Dynamixel communication
constexpr bool ENABLE_MOTOR_TRANSMISSION = false;

constexpr bool ARM_MOTOR_MAP_CONFIGURED = false;

// Preliminary serial configuration.
// Restored from original HARRP V1 hardware interface.
constexpr int DXL_DIR_PIN = 28;
constexpr uint32_t DXL_BAUD = 3000000;

// Initial feedback polling rate: 20 Hz.
constexpr uint32_t MOTOR_FEEDBACK_PERIOD_MS = 50;

}

// ============================================================
// Robot states
// ============================================================

enum class RobotState : uint8_t
{
    Boot,
    SelfTest,
    Idle,
    Ready,
    Active,
    Hold,
    Fault,
    EmergencyStop
};

enum class FaultCode : uint16_t
{
    None,
    StartupFailure,
    CommandTimeout,
    InvalidTarget,
    IkFailure,
    InvalidJointCommand,
    JointLimitViolation,
    JointStateTimeout,
    MotorCommunicationFailure,
    EmergencyStopActive,
    TaskWatchdogFailure,
    JointGoalTimeout,
    TrajectoryFailure
};

// ============================================================
// Shared control structures
// ============================================================

struct Vector3
{
    float x;
    float y;
    float z;
};

struct Quaternion
{
    float w;
    float x;
    float y;
    float z;
};


struct TargetPose
{
    // Position in metres, expressed in robot base frame.
    Vector3 position;

    // Desired end-effector orientation.
    Quaternion orientation;

    // Optional user posture preferences.
    Quaternion upperArmOrientation;
    Quaternion forearmOrientation;
    Quaternion palmOrientation;

    // Indicates which posture quaternions are available.
    uint8_t postureValidMask;

    float maximumLinearVelocity;   // m/s
    float maximumAngularVelocity;  // rad/s

    uint32_t sessionToken;
    uint32_t sequence;

    // Producer-local timestamp, diagnostic use only.
    uint32_t sourceTimestampMs;

    // Local Teensy reception timestamp.
    uint32_t receivedAtMs;

    uint32_t validityMs;
    bool valid;
};


struct JointState
{
    float positionRad[Config::JOINT_COUNT];
    float velocityRadPerSecond[Config::JOINT_COUNT];

    // One bit per joint. Bits 0-6 correspond to Q1-Q7.
    uint8_t onlineMask;

    uint32_t measuredAtMs;
    bool valid;
};

struct JointGoal
{
    float positionRad[Config::JOINT_COUNT];

    float velocityLimitRadPerSecond[Config::JOINT_COUNT];

    uint32_t sourceSequence;
    uint32_t generatedAtMs;
    uint32_t validityMs;

    bool valid;
};

struct JointCommand
{
    float positionRad[Config::JOINT_COUNT];
    float velocityLimitRadPerSecond[Config::JOINT_COUNT];

    uint32_t sourceSequence;
    uint32_t generatedAtMs;
    uint32_t validityMs;

    bool valid;
};

struct SystemStatus
{
    RobotState state;
    FaultCode fault;

    uint32_t stateChangedAtMs;
    uint32_t faultRaisedAtMs;

    // This means permission to transmit motion commands.
    // It does not mean that the physical motor-power relay is closed.
    bool motionCommandPermitted;
};

// ============================================================
// Communication structures
// ============================================================

struct HubRxFrame
{
    HRP2::Frame frame;

    // Local Teensy timestamp assigned upon reception.
    uint32_t receivedAtMs;
};

struct HubRxStatistics
{
    uint32_t armFrames;
    uint32_t fingerFrames;

    uint32_t badHeaders;
    uint32_t badCrc;
    uint32_t reservedIds;
    uint32_t wrongDirection;
    uint32_t partialTimeouts;

    uint32_t discardedBytes;

    uint32_t sensorFramesSent;
    uint32_t errorFramesSent;
    uint32_t bytesSent;
};

// ============================================================
// RTOS objects
// ============================================================

TaskHandle_t safetyTaskHandle = nullptr;
TaskHandle_t controlTaskHandle = nullptr;
TaskHandle_t trajectoryTaskHandle = nullptr;
TaskHandle_t motorTaskHandle = nullptr;
TaskHandle_t diagnosticTaskHandle = nullptr;

// Length-one queues act as latest-value mailboxes.
QueueHandle_t targetMailbox = nullptr;
QueueHandle_t jointStateMailbox = nullptr;
QueueHandle_t jointGoalMailbox = nullptr;
QueueHandle_t jointCommandMailbox = nullptr;

volatile uint32_t controlHeartbeatMs = 0;
volatile uint32_t trajectoryHeartbeatMs = 0;
volatile uint32_t motorHeartbeatMs = 0;

volatile uint32_t safetyLoopCount = 0;
volatile uint32_t controlLoopCount = 0;
volatile uint32_t trajectoryLoopCount = 0;
volatile uint32_t motorLoopCount = 0;

struct AxisProfile
{
    float positionRad;
    float velocityRadPerSecond;
};

SystemStatus systemStatus{
    RobotState::Boot,
    FaultCode::None,
    0,
    0,
    false
};

TaskHandle_t communicationTaskHandle = nullptr;
// Latest received communication datasets.
QueueHandle_t armRxMailbox = nullptr;
QueueHandle_t fingerRxMailbox = nullptr;

// Communication diagnostics.
QueueHandle_t hubRxStatsMailbox = nullptr;
// Latest outgoing sensor dataset.
QueueHandle_t sensorTxMailbox = nullptr;

// Pending outgoing error events.
QueueHandle_t errorTxQueue = nullptr;

// ============================================================
// Forward declarations
// ============================================================

void communicationTask(void* parameter);

namespace HubCommunication
{
    void initialize();

    void updateReady();
    bool nanoIsReady();

    void serviceRx();
    void serviceTx();

    bool publishSensorFrame(
        const HRP2::Frame& frame
    );

    bool publishErrorFrame(
        const HRP2::Frame& frame
    );

    bool publishError(
        uint8_t errorCode
    );
}

void safetyTask(void* parameter);

namespace ArmBus
{
    bool initialize();
    bool readFeedback(JointState& state);
    bool writePositions(const JointCommand& command);
}

void controlTask(void* parameter);
void trajectoryTask(void* parameter);
void motorTask(void* parameter);
void diagnosticTask(void* parameter);

void initializeSystem();
bool createRtosObjects();
bool createTasks();

[[noreturn]] void stopOnStartupFailure();

SystemStatus getSystemStatus();
void setMotionCommandPermission(bool permitted);
void enterHold();
bool requestReady();
bool requestActive();
bool requestIdle();

void forceMotorEnableDisabled();
bool estopIsReleased();

bool runTrajectoryMathSelfTest();
bool runCommunicationProtocolSelfTest();
void raiseFault(FaultCode fault);

bool validateTargetFields(const TargetPose& target);
bool targetIsFresh(const TargetPose& target, uint32_t nowMs);

bool jointStateIsFresh(
    const JointState& state,
    uint32_t nowMs
);

bool validateJointGoal(const JointGoal& goal);

bool jointGoalIsFresh(
    const JointGoal& goal,
    uint32_t nowMs
);

bool validateJointCommand(
    const JointCommand& command
);

bool jointCommandIsFresh(
    const JointCommand& command,
    uint32_t nowMs
);

bool commandMatchesCurrentData(
    const JointCommand& command,
    uint32_t nowMs
);

bool controlDataReady(uint32_t nowMs);

bool movementPermitted(
    const JointCommand& command,
    uint32_t nowMs
);

bool publishTarget(TargetPose target);
void processArmRxMailbox();
bool publishJointState(JointState state);

bool calculateInverseKinematics(
    const TargetPose& target,
    const JointState& measuredState,
    JointGoal& goal
);

// Trajectory generator
bool advanceAxisProfile(
    AxisProfile& axis,
    float target,
    float velocityLimit,
    float accelerationLimit,
    float dt
);

bool sendJointCommandToMotors(
    const JointCommand& command
);

void applyNonActiveMotorPolicy(RobotState state);

// ============================================================
// Arduino entry points
// ============================================================

void setup()
{
    Serial.begin(Config::SERIAL_BAUD);

    digitalWrite(
    Config::TEENSY_READY_PIN,
    arduino::LOW
);

pinMode(
    Config::TEENSY_READY_PIN,
    arduino::OUTPUT
);

    initializeSystem();

    if (!createRtosObjects())
    {
        stopOnStartupFailure();
    }

    if (!runTrajectoryMathSelfTest())
    {
    Serial.println("FATAL: trajectory math self-test failed");
    stopOnStartupFailure();
    }

    if (!runCommunicationProtocolSelfTest())
    {
        Serial.println(
            "FATAL: HRP2 protocol self-test failed"
        );

        stopOnStartupFailure();
    }

    Serial.println(
    "HRP2 protocol self-test passed"
    );

    if (!createTasks())
    {
        stopOnStartupFailure();
    }

    Serial.println("Starting FreeRTOS scheduler");
    Serial.flush();

    vTaskStartScheduler();

    // Returning means that the scheduler could not start.
    stopOnStartupFailure();
}

void loop()
{
    // Unused after the scheduler starts.
}

// ============================================================
// Initialization
// ============================================================

void forceMotorEnableDisabled() //Establishes the safety interface.
{
    if (Config::MOTOR_ENABLE_PIN_CONFIGURED)
    {
        digitalWrite(
            Config::MOTOR_ENABLE_PIN,
            Config::MOTOR_ENABLE_DISABLED_LEVEL
        );
    }
}

bool estopIsReleased()
{
    if (!Config::ESTOP_PIN_CONFIGURED)
        return false;

    return digitalRead(Config::ESTOP_PIN)
        == Config::ESTOP_RELEASED_LEVEL;
}

void initializeSystem() //Initializes only verified hardware interfaces, keeps motion disabled, and starts the controller in Idle without automatically entering an armed state.
{
    if (Config::MOTOR_ENABLE_PIN_CONFIGURED)
    {
        digitalWrite(
            Config::MOTOR_ENABLE_PIN,
            Config::MOTOR_ENABLE_DISABLED_LEVEL
        );

        pinMode(Config::MOTOR_ENABLE_PIN, arduino::OUTPUT);

        forceMotorEnableDisabled();
    }

    if (Config::ESTOP_PIN_CONFIGURED)
    {
        pinMode(Config::ESTOP_PIN, arduino::INPUT_PULLUP);
    }

    systemStatus.state = RobotState::SelfTest;
    systemStatus.fault = FaultCode::None;
    systemStatus.stateChangedAtMs = millis();
    systemStatus.faultRaisedAtMs = 0;
    systemStatus.motionCommandPermitted = false;

    systemStatus.state = RobotState::Idle;
    systemStatus.stateChangedAtMs = millis();
}

bool createRtosObjects()
{
    // Control mailboxes.
    targetMailbox =
        xQueueCreate(1, sizeof(TargetPose));

    jointStateMailbox =
        xQueueCreate(1, sizeof(JointState));

    jointGoalMailbox =
        xQueueCreate(1, sizeof(JointGoal));

    jointCommandMailbox =
        xQueueCreate(1, sizeof(JointCommand));

    // Incoming communication mailboxes.
    armRxMailbox =
        xQueueCreate(1, sizeof(HubRxFrame));

    fingerRxMailbox =
        xQueueCreate(1, sizeof(HubRxFrame));

    hubRxStatsMailbox =
        xQueueCreate(1, sizeof(HubRxStatistics));

    // Outgoing communication queues.
    sensorTxMailbox =
        xQueueCreate(1, sizeof(HRP2::Frame));

    errorTxQueue =
        xQueueCreate(
            Config::HUB_ERROR_QUEUE_DEPTH,
            sizeof(HRP2::Frame)
        );

    // Validate all allocations.
    if (
        targetMailbox == nullptr ||
        jointStateMailbox == nullptr ||
        jointGoalMailbox == nullptr ||
        jointCommandMailbox == nullptr ||
        armRxMailbox == nullptr ||
        fingerRxMailbox == nullptr ||
        hubRxStatsMailbox == nullptr ||
        sensorTxMailbox == nullptr ||
        errorTxQueue == nullptr
    )
    {
        return false;
    }

    // Initialize control mailboxes.
    const TargetPose invalidTarget{};
    const JointState invalidJointState{};
    const JointCommand invalidJointCommand{};
    const JointGoal invalidJointGoal{};

    xQueueOverwrite(
        jointGoalMailbox,
        &invalidJointGoal
    );

    xQueueOverwrite(
        targetMailbox,
        &invalidTarget
    );

    xQueueOverwrite(
        jointStateMailbox,
        &invalidJointState
    );

    xQueueOverwrite(
        jointCommandMailbox,
        &invalidJointCommand
    );

    // Initialize communication statistics.
    const HubRxStatistics initialStats{};

    xQueueOverwrite(
        hubRxStatsMailbox,
        &initialStats
    );

    return true;
}

bool createTasks()
{
 /*
 * Control has higher priority than Motor to reduce command
 * generation latency. Correctness does not depend on task
 * wake order; timestamps and sequence checks enforce command
 * validity.
 */
    if (
        xTaskCreate(
            safetyTask,
            "Safety",
            Config::SAFETY_STACK_DEPTH,
            nullptr,
            4,
            &safetyTaskHandle
        ) != pdPASS
    )
    {
        return false;
    }

    if (
    xTaskCreate(
        communicationTask,
        "Comm",
        Config::COMMUNICATION_STACK_DEPTH,
        nullptr,
        Config::COMMUNICATION_PRIORITY,
        &communicationTaskHandle
    ) != pdPASS
    )
    {
        return false;
    }

    if (
        xTaskCreate(
            controlTask,
            "Control",
            Config::CONTROL_STACK_DEPTH,
            nullptr,
            3,
            &controlTaskHandle
        ) != pdPASS
    )
    {
        return false;
    }

    if (
        xTaskCreate(
            trajectoryTask,
            "Trajectory",
            Config::TRAJECTORY_STACK_DEPTH,
            nullptr,
            3,
            &trajectoryTaskHandle
        ) != pdPASS
    )
    {
        return false;
    }

    if (
        xTaskCreate(
            motorTask,
            "Motor",
            Config::MOTOR_STACK_DEPTH,
            nullptr,
            2,
            &motorTaskHandle
        ) != pdPASS
    )
    {
        return false;
    }

    if (
        xTaskCreate(
            diagnosticTask,
            "Diag",
            Config::DIAGNOSTIC_STACK_DEPTH,
            nullptr,
            1,
            &diagnosticTaskHandle
        ) != pdPASS
    )
    {
        return false;
    }

    return true;
}

[[noreturn]] void stopOnStartupFailure()
{
    systemStatus.state = RobotState::Fault;
    systemStatus.fault = FaultCode::StartupFailure;
    systemStatus.stateChangedAtMs = millis();
    systemStatus.faultRaisedAtMs = millis();
    systemStatus.motionCommandPermitted = false;

    forceMotorEnableDisabled();

    Serial.println(
        "FATAL: RTOS startup failed; motors remain disabled"
    );
    Serial.flush();

    while (true)
    {
        delay(1000);
    }
}

bool runCommunicationProtocolSelfTest()
{
    // Verify the standard CRC-32/ISO-HDLC test vector.
    const uint8_t crcTest[] = {
        '1', '2', '3', '4', '5',
        '6', '7', '8', '9'
    };

    if (HRP2::crc32(crcTest, sizeof(crcTest)) !=
        0xCBF43926u)
    {
        return false;
    }

    HRP2::Frame frame{};

    // Verify error-frame encoding.
    const uint8_t errorCode = 42;

    if (!HRP2::encode(
        frame,
        HRP2::ERROR,
        &errorCode,
        sizeof(errorCode)))
    {
        return false;
    }

    const uint8_t expectedErrorFrame[] = {
        0x48, 0x52, 0x50, 0x32,
        0x03,
        0x01, 0x00,
        0x2A,
        0xB1, 0x11, 0xB3, 0x34
    };

    if (frame.length != sizeof(expectedErrorFrame) ||
        memcmp(
            frame.bytes,
            expectedErrorFrame,
            sizeof(expectedErrorFrame)
        ) != 0)
    {
        return false;
    }

    if (HRP2::validate(frame.bytes, frame.length) !=
        HRP2::Validation::Valid)
    {
        return false;
    }

    // Corrupt one payload byte.
    frame.bytes[HRP2::HEADER_SIZE] ^= 0x01;

    if (HRP2::validate(frame.bytes, frame.length) !=
        HRP2::Validation::BadCrc)
    {
        return false;
    }

    // Verify the ARM dataset allocation.
    
// Verify ARM application-level encoding and decoding.

const HRP2Arm::ArmDataset original{
    0x12345678u,             // Session token
    42u,                     // Sequence
    1000u,                   // Timestamp

    {0.5f, -0.25f, 0.125f},  // Target position

    {1, 0, 0, 0},            // Target orientation
    {0, 1, 0, 0},            // Upper-arm orientation
    {0, 0, 1, 0},            // Forearm orientation
    {0, 0, 0, 1}             // Palm orientation
};

if (
    !HRP2Arm::encode(frame, original) ||
    frame.length != 99
)
{
    return false;
}

// Verify the wire representation of 0.5f.

if (
    HRP2::read32(
        frame.bytes +
        HRP2::HEADER_SIZE +
        HRP2Arm::POSITION_OFFSET
    ) != 0x3F000000u
)
{
    return false;
}

HRP2Arm::ArmDataset decoded{};

if (!HRP2Arm::decode(frame, decoded))
{
    return false;
}

if (
    decoded.sessionToken != original.sessionToken ||
    decoded.sequence != original.sequence ||
    decoded.timestampMs != original.timestampMs
)
{
    return false;
}

for (size_t i = 0; i < 3; ++i)
{
    if (decoded.targetPosition[i] !=
        original.targetPosition[i])
    {
        return false;
    }
}

for (size_t i = 0; i < 4; ++i)
{
    if (
        decoded.targetOrientation[i] !=
            original.targetOrientation[i] ||

        decoded.upperArmOrientation[i] !=
            original.upperArmOrientation[i] ||

        decoded.forearmOrientation[i] !=
            original.forearmOrientation[i] ||

        decoded.palmOrientation[i] !=
            original.palmOrientation[i]
    )
    {
        return false;
    }
}


    // Verify the FINGER dataset allocation.
    uint8_t fingerPayload[HRP2::FINGER_PAYLOAD]{};

    if (!HRP2::encode(
        frame,
        HRP2::FINGER,
        fingerPayload,
        sizeof(fingerPayload)) ||
        frame.length != 47)
    {
        return false;
    }

    // Verify maximum-sized SENSOR frame.
    uint8_t sensorPayload[HRP2::MAX_PAYLOAD]{};

    if (!HRP2::encode(
        frame,
        HRP2::SENSOR,
        sensorPayload,
        sizeof(sensorPayload)) ||
        frame.length != HRP2::MAX_FRAME)
    {
        return false;
    }

    // Verify all 252 reserved identifiers.
    // Use uint16_t to prevent rollover at 255.
    for (uint16_t id = 4;
         id <= HRP2::MAX_DATASET_ID;
         ++id)
    {
        uint8_t header[HRP2::HEADER_SIZE] = {
            'H', 'R', 'P', '2',
            static_cast<uint8_t>(id),
            1, 0
        };

        if (HRP2::validateHeader(header) !=
            HRP2::Validation::ReservedId)
        {
            return false;
        }
    }

    return true;
}

// ============================================================
// RTOS tasks
// ============================================================


void communicationTask(void*)
{
    HubCommunication::initialize();

    TickType_t previousWakeTime =
        xTaskGetTickCount();

    while (true)
    {
        // Receive and validate HRP2 frames.
        HubCommunication::serviceRx();

        // Convert the latest ARM frame into a target.
        processArmRxMailbox();

        // Service outgoing HRP2 communication.
        HubCommunication::serviceTx();

        vTaskDelayUntil(
            &previousWakeTime,
            Config::COMMUNICATION_PERIOD
        );
    }
}


void safetyTask(void*)
{
    TickType_t previousWakeTime = xTaskGetTickCount();
    const uint32_t bootMs = millis();

    while (true)
    {
        const uint32_t nowMs = millis();

        ++safetyLoopCount;

        const SystemStatus status = getSystemStatus();

        // Never authorize movement without configured safety hardware.
        if (!Config::ESTOP_PIN_CONFIGURED ||
            !Config::MOTOR_ENABLE_PIN_CONFIGURED)
        {
            setMotionCommandPermission(false);
            forceMotorEnableDisabled();
        }
        else if (!estopIsReleased())
        {
            forceMotorEnableDisabled();
            raiseFault(FaultCode::EmergencyStopActive);
        }
        else if (status.state == RobotState::Active)
        {
            TargetPose target{};
            JointState measured{};

            const bool targetFresh =
                xQueuePeek(targetMailbox, &target, 0) == pdPASS &&
                targetIsFresh(target, nowMs);

            const bool stateFresh =
                xQueuePeek(jointStateMailbox, &measured, 0) == pdPASS &&
                jointStateIsFresh(measured, nowMs);

            if (!targetFresh || !stateFresh)
            {
                enterHold();
            }
            else
            {
                setMotionCommandPermission(
                    controlDataReady(nowMs)
                );
            }
        }
        else
        {
            setMotionCommandPermission(false);
        }

        // Detect stalled control, trajectory, or motor tasks.
        if (
            (uint32_t)(nowMs - bootMs) >
                Config::TASK_WATCHDOG_BOOT_GRACE_MS &&
            (
                (uint32_t)(nowMs - controlHeartbeatMs) >
                    Config::TASK_WATCHDOG_MS ||

                (uint32_t)(nowMs - trajectoryHeartbeatMs) >
                    Config::TASK_WATCHDOG_MS ||

                (uint32_t)(nowMs - motorHeartbeatMs) >
                    Config::TASK_WATCHDOG_MS
            )
        )
        {
            forceMotorEnableDisabled();
            raiseFault(FaultCode::TaskWatchdogFailure);
        }

        vTaskDelayUntil(
            &previousWakeTime,
            Config::SAFETY_PERIOD
        );
    }
}

void controlTask(void*)
{
    TickType_t previousWakeTime = xTaskGetTickCount();

    while (true)
    {
        const uint32_t nowMs = millis();

        controlHeartbeatMs = nowMs;
        ++controlLoopCount;

        const SystemStatus status = getSystemStatus();

        if (
            status.state == RobotState::Ready ||
            status.state == RobotState::Active
        )
        {
            TargetPose target{};
            JointState measured{};

            const bool targetFresh =
                xQueuePeek(
                    targetMailbox,
                    &target,
                    0
                ) == pdPASS &&
                targetIsFresh(target, nowMs);

            const bool feedbackFresh =
                xQueuePeek(
                    jointStateMailbox,
                    &measured,
                    0
                ) == pdPASS &&
                jointStateIsFresh(measured, nowMs);

            if (targetFresh && feedbackFresh)
            {
                JointGoal goal{};

                if (!calculateInverseKinematics(
                    target,
                    measured,
                    goal
                ))
                {
                    raiseFault(FaultCode::IkFailure);
                }
                else
                {
                    goal.sourceSequence = target.sequence;
                    goal.generatedAtMs = nowMs;
                    goal.validityMs =
                        Config::JOINT_GOAL_VALIDITY_MS;
                    goal.valid = true;

                    if (!validateJointGoal(goal))
                    {
                        raiseFault(
                            FaultCode::InvalidJointCommand
                        );
                    }
                    else
                    {
                        xQueueOverwrite(
                            jointGoalMailbox,
                            &goal
                        );
                    }
                }
            }
            else if (status.state == RobotState::Active)
            {
                enterHold();
            }
        }

        vTaskDelayUntil(
            &previousWakeTime,
            Config::CONTROL_PERIOD
        );
    }
}

void trajectoryTask(void*)
{
    TickType_t previousWakeTime = xTaskGetTickCount();

    AxisProfile profile[Config::JOINT_COUNT]{};

    bool initialized = false;
    uint32_t lastUpdateMs = 0;

    while (true)
    {
        const uint32_t nowMs = millis();

        trajectoryHeartbeatMs = nowMs;
        ++trajectoryLoopCount;

        const SystemStatus status = getSystemStatus();

        JointGoal goal{};
        JointState measured{};
        TargetPose target{};

        const bool allowedState =
            status.state == RobotState::Ready ||
            status.state == RobotState::Active;

        const bool validData =
            allowedState &&
            Config::JOINT_LIMITS_CONFIGURED &&

            xQueuePeek(
                jointGoalMailbox,
                &goal,
                0
            ) == pdPASS &&

            jointGoalIsFresh(goal, nowMs) &&

            xQueuePeek(
                jointStateMailbox,
                &measured,
                0
            ) == pdPASS &&

            jointStateIsFresh(measured, nowMs) &&

            xQueuePeek(
                targetMailbox,
                &target,
                0
            ) == pdPASS &&

            targetIsFresh(target, nowMs) &&

            target.sequence == goal.sourceSequence;

        if (!validData)
        {
            initialized = false;

            const JointCommand invalid{};

            xQueueOverwrite(
                jointCommandMailbox,
                &invalid
            );
        }
        else
        {
            // Initialize from real joint feedback.
            if (!initialized)
            {
                for (
                    uint8_t j = 0;
                    j < Config::JOINT_COUNT;
                    ++j
                )
                {
                    profile[j].positionRad =
                        measured.positionRad[j];

                    profile[j].velocityRadPerSecond = 0.0f;
                }

                lastUpdateMs = nowMs;
                initialized = true;
            }

            const float dt = fminf(
                0.02f,
                fmaxf(
                    0.001f,
                    (uint32_t)(nowMs - lastUpdateMs) * 0.001f
                )
            );

            lastUpdateMs = nowMs;

            JointCommand command{};
            bool valid = true;

            for (
                uint8_t j = 0;
                j < Config::JOINT_COUNT;
                ++j
            )
            {
                const float velocityCap = fminf(
                    goal.velocityLimitRadPerSecond[j],
                    Config::JOINT_MAX_VELOCITY_RAD_S[j]
                );

                if (!advanceAxisProfile(profile[j], goal.positionRad[j], velocityCap, Config::JOINT_MAX_ACCEL_RAD_S2[j],dt))
                {
                    valid = false;
                    break;
                }

                command.positionRad[j] =
                    profile[j].positionRad;

                command.velocityLimitRadPerSecond[j] =
                    velocityCap;
            }

            if (!valid)
            {
                initialized = false;
                raiseFault(FaultCode::TrajectoryFailure);
            }
            else
            {
                command.sourceSequence = goal.sourceSequence;
                command.generatedAtMs = nowMs;
                command.validityMs =
                    Config::JOINT_COMMAND_VALIDITY_MS;
                command.valid = true;

                if (validateJointCommand(command))
                {
                    xQueueOverwrite(
                        jointCommandMailbox,
                        &command
                    );
                }
                else
                {
                    initialized = false;

                    raiseFault(
                        FaultCode::InvalidJointCommand
                    );
                }
            }
        }

        vTaskDelayUntil(
            &previousWakeTime,
            Config::TRAJECTORY_PERIOD
        );
    }
}


void motorTask(void*)
{
    TickType_t previousWakeTime = xTaskGetTickCount();

    bool busStartAttempted = false;
    bool busReady = false;

    uint32_t lastFeedbackReadMs = 0;

    uint8_t consecutiveCommunicationFailures = 0;
    uint8_t consecutiveFeedbackFailures = 0;

    while (true)
    {
        const uint32_t nowMs = millis();

        motorHeartbeatMs = nowMs;
        ++motorLoopCount;

        // Initialize the verified motor configuration once.
        // This does not enable motor torque.
        if (!busStartAttempted &&
            Config::ARM_MOTOR_MAP_CONFIGURED)
        {
            busStartAttempted = true;
            busReady = ArmBus::initialize();

            if (!busReady)
            {
                raiseFault(
                    FaultCode::MotorCommunicationFailure
                );
            }
        }

        // Read real joint positions and velocities.
        if (
            busReady &&
            (uint32_t)(nowMs - lastFeedbackReadMs) >=
                Config::MOTOR_FEEDBACK_PERIOD_MS
        )
        {
            lastFeedbackReadMs = nowMs;

            JointState measured{};

            if (
                ArmBus::readFeedback(measured) &&
                publishJointState(measured)
            )
            {
                consecutiveFeedbackFailures = 0;
            }
            else
            {
                if (++consecutiveFeedbackFailures >= 3)
                {
                    raiseFault(FaultCode::JointStateTimeout);
                }
            }
        }

        // Read the latest intermediate trajectory command.
        JointCommand command{};

        const bool commandAvailable =
            xQueuePeek(
                jointCommandMailbox,
                &command,
                0
            ) == pdPASS;

        if (
            commandAvailable &&
            movementPermitted(command, millis())
        )
        {
            if (sendJointCommandToMotors(command))
            {
                consecutiveCommunicationFailures = 0;
            }
            else
            {
                ++consecutiveCommunicationFailures;

                if (consecutiveCommunicationFailures >= 3)
                {
                    raiseFault(
                        FaultCode::MotorCommunicationFailure
                    );
                }
            }
        }
        else
        {
            consecutiveCommunicationFailures = 0;

            const RobotState state =
                getSystemStatus().state;

            if (state != RobotState::Active)
            {
                applyNonActiveMotorPolicy(state);
            }
        }

        vTaskDelayUntil(
            &previousWakeTime,
            Config::MOTOR_PERIOD
        );
    }
}


void diagnosticTask(void*)
{
    TickType_t previousWakeTime =
        xTaskGetTickCount();

    while (true)
    {
        const uint32_t nowMs = millis();

        const SystemStatus status =
            getSystemStatus();

        TargetPose target{};
        JointState jointState{};
        JointCommand command{};

        xQueuePeek(
            targetMailbox,
            &target,
            0
        );

        xQueuePeek(
            jointStateMailbox,
            &jointState,
            0
        );

        xQueuePeek(
            jointCommandMailbox,
            &command,
            0
        );


if (targetIsFresh(target, nowMs))
{
    Serial.println("--- ARM TARGET ---");

    Serial.print("Session: ");
    Serial.println(target.sessionToken);

    Serial.print("Sequence: ");
    Serial.println(target.sequence);

    Serial.print("Target XYZ [mm]: ");

    Serial.print(target.position.x * 1000.0f, 2);
    Serial.print(", ");

    Serial.print(target.position.y * 1000.0f, 2);
    Serial.print(", ");

    Serial.println(target.position.z * 1000.0f, 2);

    Serial.print("Orientation [wxyz]: ");

    Serial.print(target.orientation.w, 4);
    Serial.print(", ");

    Serial.print(target.orientation.x, 4);
    Serial.print(", ");

    Serial.print(target.orientation.y, 4);
    Serial.print(", ");

    Serial.println(target.orientation.z, 4);

    Serial.print("Posture validity: 0b");

    for (int bit = 2; bit >= 0; --bit)
    {
        Serial.print((target.postureValidMask >> bit) & 1u);
    }

    Serial.println();

    Serial.print("Upper arm: ");
    Serial.println(
        target.postureValidMask &
        Config::UPPER_ARM_VALID ? "VALID" : "N/A"
    );

    Serial.print("Forearm: ");
    Serial.println(
        target.postureValidMask &
        Config::FOREARM_VALID ? "VALID" : "N/A"
    );

    Serial.print("Palm: ");
    Serial.println(
        target.postureValidMask &
        Config::PALM_VALID ? "VALID" : "N/A"
    );

    Serial.println("------------------");
}
else
{
    Serial.println("ARM TARGET: unavailable or stale");
}


        Serial.print("State: ");
        Serial.print(
            static_cast<uint8_t>(status.state)
        );

        Serial.print(" | Fault: ");
        Serial.print(
            static_cast<uint16_t>(status.fault)
        );

        Serial.print(" | Motion permitted: ");
        Serial.print(
            status.motionCommandPermitted
                ? "YES"
                : "NO"
        );

        Serial.print(" | Target age: ");

        if (target.valid)
        {
            Serial.print(
                nowMs - target.receivedAtMs
            );
        }
        else
        {
            Serial.print("INVALID");
        }

        Serial.print(" | Joint state age: ");

        if (jointState.valid)
        {
            Serial.print(
                nowMs - jointState.measuredAtMs
            );
        }
        else
        {
            Serial.print("INVALID");
        }
        Serial.print(" | Task loops(S/C/T/M): ");

        Serial.print(safetyLoopCount);
        Serial.print('/');

        Serial.print(controlLoopCount);
        Serial.print('/');

        Serial.print(trajectoryLoopCount);
        Serial.print('/');

        Serial.print(motorLoopCount);

        Serial.print(" | ESTOP: ");

        Serial.print(
            Config::ESTOP_PIN_CONFIGURED
                ? (estopIsReleased() ? "RELEASED" : "ACTIVE")
                : "UNCONFIGURED"
        );

        Serial.print(" | Motors: ");

        Serial.print(
            Config::ENABLE_MOTOR_TRANSMISSION
                ? "ENABLED"
                : "LOCKED"
        );
        Serial.print(" | Command age: ");

        if (command.valid)
        {
            Serial.println(
                nowMs - command.generatedAtMs
            );
        }
        else
        {
            Serial.println("INVALID");
        }

        HubRxStatistics commStats{};

if (
    xQueuePeek(
        hubRxStatsMailbox,
        &commStats,
        0
    ) == pdPASS
)
{
    // Reception diagnostics.
    Serial.print("HRP2 RX | ARM: ");
    Serial.print(commStats.armFrames);

    Serial.print(" | FINGER: ");
    Serial.print(commStats.fingerFrames);

    Serial.print(" | Header errors: ");
    Serial.print(commStats.badHeaders);

    Serial.print(" | CRC errors: ");
    Serial.print(commStats.badCrc);

    Serial.print(" | Reserved IDs: ");
    Serial.print(commStats.reservedIds);

    Serial.print(" | Wrong direction: ");
    Serial.print(commStats.wrongDirection);

    Serial.print(" | Timeouts: ");
    Serial.print(commStats.partialTimeouts);

    Serial.print(" | Discarded bytes: ");
    Serial.println(commStats.discardedBytes);

    // Transmission diagnostics.
    Serial.print("HRP2 TX | SENSOR: ");
    Serial.print(commStats.sensorFramesSent);

    Serial.print(" | ERROR: ");
    Serial.print(commStats.errorFramesSent);

    Serial.print(" | Bytes: ");
    Serial.println(commStats.bytesSent);
}

if (
    xQueuePeek(
        hubRxStatsMailbox,
        &commStats,
        0
    ) == pdPASS
)
{
    Serial.print("HRP2 | ARM: ");
    Serial.print(commStats.armFrames);

    Serial.print(" | FINGER: ");
    Serial.print(commStats.fingerFrames);

    Serial.print(" | Header errors: ");
    Serial.print(commStats.badHeaders);

    Serial.print(" | CRC errors: ");
    Serial.print(commStats.badCrc);

    Serial.print(" | Reserved IDs: ");
    Serial.print(commStats.reservedIds);

    Serial.print(" | Wrong direction: ");
    Serial.print(commStats.wrongDirection);

    Serial.print(" | Timeouts: ");
    Serial.print(commStats.partialTimeouts);

    Serial.print(" | Discarded bytes: ");
    Serial.println(commStats.discardedBytes);
}
if (Config::COMMUNICATION_TEST_MODE &&
    Serial.available() > 0)
{
    const int command = Serial.read();

    if (command == 'e')
    {
        const bool queued =
            HubCommunication::publishError(42);

        Serial.println(
            queued
                ? "Test error queued"
                : "Test error rejected"
        );
    }
    else if (command == 's')
    {
        static uint32_t testSequence = 0;

        uint8_t payload[
            HRP2::METADATA_SIZE + 4
        ]{};

        // Test session token.
        HRP2::write32(payload + 0, 0x12345678u);

        // Sequence number.
        HRP2::write32(payload + 4, testSequence++);

        // Producer timestamp.
        HRP2::write32(payload + 8, millis());

        // Synthetic sensor value.
        HRP2::write32(payload + 12, 12345u);

        HRP2::Frame frame{};

        const bool queued =
            HRP2::encode(
                frame,
                HRP2::SENSOR,
                payload,
                sizeof(payload)
            ) &&
            HubCommunication::publishSensorFrame(frame);

        Serial.println(
            queued
                ? "Test sensor queued"
                : "Test sensor rejected"
        );
    }
}
        vTaskDelayUntil(
            &previousWakeTime,
            Config::DIAGNOSTIC_PERIOD
        );
    }
}


bool decodeArmQuaternion(
    const float source[4],
    Quaternion& output,
    bool optional,
    bool& available
)
{
    available = false;
    output = Quaternion{1, 0, 0, 0};

    for (uint8_t i = 0; i < 4; ++i)
    {
        if (!isfinite(source[i]))
        {
            return false;
        }
    }

    // All-zero quaternion represents unavailable
    // optional posture information.
    if (
        source[0] == 0.0f &&
        source[1] == 0.0f &&
        source[2] == 0.0f &&
        source[3] == 0.0f
    )
    {
        return optional;
    }

    const float normSquared =
        source[0] * source[0] +
        source[1] * source[1] +
        source[2] * source[2] +
        source[3] * source[3];

    if (
        !isfinite(normSquared) ||
        normSquared < 0.95f ||
        normSquared > 1.05f
    )
    {
        return false;
    }

    const float invNorm =
        1.0f / sqrtf(normSquared);

    output.w = source[0] * invNorm;
    output.x = source[1] * invNorm;
    output.y = source[2] * invNorm;
    output.z = source[3] * invNorm;

    available = true;

    return true;
}


void processArmRxMailbox()
{
    HubRxFrame received{};

    if (
        xQueueReceive(
            armRxMailbox,
            &received,
            0
        ) != pdPASS
    )
    {
        return;
    }

    HRP2Arm::ArmDataset data{};

    if (!HRP2Arm::decode(received.frame, data))
    {
        return;
    }

    TargetPose target{};

    // Cartesian position.
    target.position = {
        data.targetPosition[0],
        data.targetPosition[1],
        data.targetPosition[2]
    };

    bool available = false;

    // Required end-effector orientation.
    if (!decodeArmQuaternion(
        data.targetOrientation,
        target.orientation,
        false,
        available
    ))
    {
        return;
    }

    // Optional upper-arm posture.
    if (!decodeArmQuaternion(
        data.upperArmOrientation,
        target.upperArmOrientation,
        true,
        available
    ))
    {
        return;
    }

    if (available)
    {
        target.postureValidMask |=
            Config::UPPER_ARM_VALID;
    }

    // Optional forearm posture.
    if (!decodeArmQuaternion(
        data.forearmOrientation,
        target.forearmOrientation,
        true,
        available
    ))
    {
        return;
    }

    if (available)
    {
        target.postureValidMask |=
            Config::FOREARM_VALID;
    }

    // Optional palm posture.
    if (!decodeArmQuaternion(
        data.palmOrientation,
        target.palmOrientation,
        true,
        available
    ))
    {
        return;
    }

    if (available)
    {
        target.postureValidMask |=
            Config::PALM_VALID;
    }

    // Local movement parameters.
    target.maximumLinearVelocity =
        Config::TARGET_LINEAR_VELOCITY_M_S;

    target.maximumAngularVelocity =
        Config::TARGET_ANGULAR_VELOCITY_RAD_S;

    // Stream metadata.
    target.sessionToken = data.sessionToken;
    target.sequence = data.sequence;
    target.sourceTimestampMs = data.timestampMs;
    target.receivedAtMs = received.receivedAtMs;

    target.validityMs =
        Config::MAX_TARGET_VALIDITY_MS;

    target.valid = true;

    publishTarget(target);
}



bool publishTarget(TargetPose target)
{
    // Single producer: communication task.
    static bool haveSession = false;
    static uint32_t activeSession = 0;
    static uint32_t previousSequence = 0;

    if (targetMailbox == nullptr)
    {
        return false;
    }

    target.valid = true;

    if (!validateTargetFields(target))
    {
        return false;
    }

    // Reject expired targets using the Teensy's clock.
    const uint32_t ageMs =
        millis() - target.receivedAtMs;

    if (ageMs > target.validityMs)
    {
        return false;
    }

    if (haveSession)
    {
        // Initial bench-test policy:
        // Accept only the established producer session.
        if (target.sessionToken != activeSession)
        {
            return false;
        }

        // Modular sequence comparison.
        // Supports normal uint32_t rollover.
        const uint32_t delta =
            target.sequence - previousSequence;

        if (delta == 0 || delta >= 0x80000000u)
        {
            return false;
        }
    }

    if (
        xQueueOverwrite(
            targetMailbox,
            &target
        ) != pdPASS
    )
    {
        return false;
    }

    // Commit stream state only after successful publication.
    activeSession = target.sessionToken;
    previousSequence = target.sequence;
    haveSession = true;

    return true;
}


bool publishJointState(JointState state)
{
    if (jointStateMailbox == nullptr)
    {
        return false;
    }

    state.measuredAtMs = millis();
    state.valid = true;

    return
        xQueueOverwrite(
            jointStateMailbox,
            &state
        ) == pdPASS;
}


// ============================================================
// HRP2 communication interface
// ============================================================

namespace HubCommunication
{
    // Additional memory for the Teensy hardware UART driver.
    static uint8_t rxStorage[Config::HUB_RX_BUFFER_SIZE];
    // Additional UART transmit storage.
    static uint8_t txStorage[Config::HUB_TX_BUFFER_SIZE];

    // Frame currently being transmitted.
    static HRP2::Frame txFrame{};

    static size_t txOffset = 0;

    static bool txActive = false;

    // Driver capacity when its software TX buffer is empty.
    static int txIdleCapacity = 0;
    // Current UART frame reconstruction buffer.
    static HRP2::Frame rxFrame{};

    static HubRxStatistics statistics{};

    static uint32_t lastByteMs = 0;

    // --------------------------------------------------------
    // UART initialization
    // --------------------------------------------------------

    void initialize()
{
    Serial1.addMemoryForRead(
        rxStorage,
        sizeof(rxStorage)
    );

    Serial1.addMemoryForWrite(
        txStorage,
        sizeof(txStorage)
    );

    Serial1.begin(Config::HUB_UART_BAUD);

    txIdleCapacity =
        Serial1.availableForWrite();

    // Configure the Nano READY input only
    // after an actual GPIO has been assigned.
    if (Config::NANO_READY_PIN >= 0)
    {
        pinMode(
            Config::NANO_READY_PIN,
            arduino::INPUT_PULLDOWN
        );
    }
}

    // --------------------------------------------------------
    // Receiver readiness
    // --------------------------------------------------------

    void updateReady()
    {
        const int occupied = Serial1.available();

        const bool ready =
            occupied >= 0 &&
            static_cast<size_t>(occupied) <=
                Config::HUB_RX_BUFFER_SIZE -
                Config::HUB_RX_HEADROOM;

        digitalWrite(
            Config::TEENSY_READY_PIN,
            ready ? arduino::HIGH : arduino::LOW
        );
    }
    bool nanoIsReady()
    {
        if (Config::NANO_READY_PIN < 0)
        {
            return false;
        }

        return digitalRead(
            Config::NANO_READY_PIN
        ) == arduino::HIGH;
    }
    // --------------------------------------------------------
    // Remove processed or invalid bytes
    // --------------------------------------------------------

    void removePrefix(size_t count)
    {
        if (count >= rxFrame.length)
        {
            rxFrame.length = 0;
            return;
        }

        rxFrame.length -= count;

        memmove(
            rxFrame.bytes,
            rxFrame.bytes + count,
            rxFrame.length
        );
    }

    void discardByte()
    {
        removePrefix(1);
        ++statistics.discardedBytes;
    }

    // --------------------------------------------------------
    // Route complete validated frames
    // --------------------------------------------------------

    void routeFrame(
        const uint8_t* bytes,
        size_t length
    )
    {
        HubRxFrame received{};

        received.frame.length = length;
        received.receivedAtMs = millis();

        memcpy(
            received.frame.bytes,
            bytes,
            length
        );

        const uint8_t datasetId = bytes[4];

        switch (datasetId)
        {
            case HRP2::ARM:

                xQueueOverwrite(
                    armRxMailbox,
                    &received
                );

                ++statistics.armFrames;
                break;

            case HRP2::FINGER:

                xQueueOverwrite(
                    fingerRxMailbox,
                    &received
                );

                ++statistics.fingerFrames;
                break;

            default:

                // SENSOR and ERROR are not downstream
                // datasets from the current Nano hub.
                ++statistics.wrongDirection;
                break;
        }
    }

    // --------------------------------------------------------
    // Reconstruct and validate HRP2 frames
    // --------------------------------------------------------

    void parseRxBuffer()
    {
        while (rxFrame.length >= sizeof(HRP2::MAGIC))
        {
            // Search for the HRP2 signature.
            if (
                memcmp(
                    rxFrame.bytes,
                    HRP2::MAGIC,
                    sizeof(HRP2::MAGIC)
                ) != 0
            )
            {
                discardByte();
                continue;
            }

            // Wait until the complete header is available.
            if (rxFrame.length < HRP2::HEADER_SIZE)
            {
                return;
            }

            const HRP2::Validation headerResult =
                HRP2::validateHeader(rxFrame.bytes);

            if (headerResult != HRP2::Validation::Valid)
            {
                if (
                    headerResult ==
                    HRP2::Validation::ReservedId
                )
                {
                    ++statistics.reservedIds;
                }
                else
                {
                    ++statistics.badHeaders;
                }

                discardByte();
                continue;
            }

            const uint16_t payloadLength =
                HRP2::read16(rxFrame.bytes + 5);

            const size_t expectedLength =
                HRP2::HEADER_SIZE +
                payloadLength +
                HRP2::CRC_SIZE;

            // Wait for the remaining payload and CRC.
            if (rxFrame.length < expectedLength)
            {
                return;
            }

            const HRP2::Validation result =
                HRP2::validate(
                    rxFrame.bytes,
                    expectedLength
                );

            if (result != HRP2::Validation::Valid)
            {
                if (result == HRP2::Validation::BadCrc)
                {
                    ++statistics.badCrc;
                }
                else
                {
                    ++statistics.badHeaders;
                }

                discardByte();
                continue;
            }

            // Publish only complete and validated frames.
            routeFrame(
                rxFrame.bytes,
                expectedLength
            );

            removePrefix(expectedLength);
        }
    }

    // --------------------------------------------------------
    // Service the UART receiver
    // --------------------------------------------------------

    void serviceRx()
    {
        updateReady();

        const uint32_t nowMs = millis();

        // Recover from interrupted or incomplete frames.
        if (
            rxFrame.length != 0 &&
            Serial1.available() == 0 &&
            uint32_t(nowMs - lastByteMs) >
                Config::HUB_RX_TIMEOUT_MS
        )
        {
            ++statistics.partialTimeouts;

            discardByte();

            // Attempt to recover an embedded valid frame.
            parseRxBuffer();

            statistics.discardedBytes += rxFrame.length;
            rxFrame.length = 0;
        }

        for (
            size_t count = 0;
            count < Config::HUB_RX_BYTES_PER_PASS;
            ++count
        )
        {
            const int value = Serial1.read();

            if (value < 0)
            {
                break;
            }

            // Defensive protection against buffer overflow.
            if (rxFrame.length >= HRP2::MAX_FRAME)
            {
                discardByte();
            }

            rxFrame.bytes[rxFrame.length++] =
                static_cast<uint8_t>(value);

            lastByteMs = millis();

            parseRxBuffer();
        }

        updateReady();

        xQueueOverwrite(
            hubRxStatsMailbox,
            &statistics
        );
    }

    // --------------------------------------------------------
// Publish a complete sensor frame.
// --------------------------------------------------------

bool publishSensorFrame(
    const HRP2::Frame& frame
)
{
    if (sensorTxMailbox == nullptr)
    {
        return false;
    }

    if (
        HRP2::validate(
            frame.bytes,
            frame.length
        ) != HRP2::Validation::Valid ||
        frame.bytes[4] != HRP2::SENSOR
    )
    {
        return false;
    }

    return xQueueOverwrite(
        sensorTxMailbox,
        &frame
    ) == pdPASS;
}

// --------------------------------------------------------
// Publish a complete error frame.
// --------------------------------------------------------

bool publishErrorFrame(
    const HRP2::Frame& frame
)
{
    if (errorTxQueue == nullptr)
    {
        return false;
    }

    if (
        HRP2::validate(
            frame.bytes,
            frame.length
        ) != HRP2::Validation::Valid ||
        frame.bytes[4] != HRP2::ERROR
    )
    {
        return false;
    }

    return xQueueSend(
        errorTxQueue,
        &frame,
        0
    ) == pdPASS;
}

// --------------------------------------------------------
// Generate a local Teensy error report.
// --------------------------------------------------------

bool publishError(uint8_t errorCode)
    {
        HRP2::Frame frame{};

        if (!HRP2::encode(
            frame,
            HRP2::ERROR,
            &errorCode,
            sizeof(errorCode)
        ))
        {
            return false;
        }

        return publishErrorFrame(frame);
    }
    // --------------------------------------------------------
// Determine whether UART transmission has completed.
// --------------------------------------------------------

bool uartTxComplete()
{
    // Verify that the software transmit buffer is empty.
    if (
        Serial1.availableForWrite() !=
        txIdleCapacity
    )
    {
        return false;
    }

    // Serial1 on Teensy 4.1 uses LPUART6.
    // TC indicates that physical transmission is complete.
    return
        (IMXRT_LPUART6.STAT & LPUART_STAT_TC) != 0;
}

// --------------------------------------------------------
// Service outgoing UART frames.
// --------------------------------------------------------

void serviceTx()
    {
        // Wait for the previous frame to physically finish.
        if (
            txActive &&
            txOffset == txFrame.length
        )
        {
            if (!uartTxComplete())
            {
                return;
            }
            if (txFrame.bytes[4] == HRP2::SENSOR)
            {
                ++statistics.sensorFramesSent;
            }
            else if (txFrame.bytes[4] == HRP2::ERROR)
            {
                ++statistics.errorFramesSent;
            }

            statistics.bytesSent += txFrame.length;
            txActive = false;
            txOffset = 0;
        }

        // Select a new outgoing frame.
        if (!txActive)
        {
            if (!nanoIsReady())
            {
                return;
            }

            if (
                Serial1.availableForWrite() <
                static_cast<int>(HRP2::MAX_FRAME)
            )
            {
                return;
            }

            // Give pending error events priority.
            if (
                xQueueReceive(
                    errorTxQueue,
                    &txFrame,
                    0
                ) != pdPASS
            )
            {
                // Otherwise send the newest sensor dataset.
                if (
                    xQueueReceive(
                        sensorTxMailbox,
                        &txFrame,
                        0
                    ) != pdPASS
                )
                {
                    return;
                }
            }

            txOffset = 0;
            txActive = true;
        }
// Refresh an unsent continuous sensor dataset.
if (
    txActive &&
    txOffset == 0 &&
    txFrame.bytes[4] == HRP2::SENSOR
)
{
    HRP2::Frame newerFrame{};

    if (
        xQueueReceive(
            sensorTxMailbox,
            &newerFrame,
            0
        ) == pdPASS
    )
    {
        txFrame = newerFrame;
    }
}
        // Check readiness again before starting transmission.
        if (
            txOffset == 0 &&
            !nanoIsReady()
        )
        {
            return;
        }

        const int capacity =
            Serial1.availableForWrite();

        if (capacity <= 0)
        {
            return;
        }

        size_t count =
            txFrame.length - txOffset;

        if (
            count >
            static_cast<size_t>(capacity)
        )
        {
            count =
                static_cast<size_t>(capacity);
        }

        txOffset += Serial1.write(
            txFrame.bytes + txOffset,
            count
        );
    }
} // namespace HubCommunication
// ============================================================
// Protected system-state access
// ============================================================

SystemStatus getSystemStatus()
{
    SystemStatus snapshot;

    taskENTER_CRITICAL();
    snapshot = systemStatus;
    taskEXIT_CRITICAL();

    return snapshot;
}

void setMotionCommandPermission(bool permitted)
{
    taskENTER_CRITICAL();

    systemStatus.motionCommandPermitted =
        Config::ENABLE_MOTOR_TRANSMISSION &&
        permitted &&
        systemStatus.state == RobotState::Active &&
        systemStatus.fault == FaultCode::None;

    taskEXIT_CRITICAL();
}

static bool physicalSafetyConfigured()
{
    return Config::ESTOP_PIN_CONFIGURED &&
           Config::MOTOR_ENABLE_PIN_CONFIGURED &&
           Config::ESTOP_PIN != Config::MOTOR_ENABLE_PIN &&
           Config::ESTOP_PIN != 255 &&
           Config::MOTOR_ENABLE_PIN != 255;
}

static bool physicalJointLimitsConfigured()
{
    if (!Config::JOINT_LIMITS_CONFIGURED)
        return false;

    for (
        uint8_t j = 0;
        j < Config::JOINT_COUNT;
        ++j
    )
    {
        if (
            !isfinite(Config::JOINT_MIN_RAD[j]) ||
            !isfinite(Config::JOINT_MAX_RAD[j]) ||
            Config::JOINT_MIN_RAD[j] >=
                Config::JOINT_MAX_RAD[j] ||
            Config::JOINT_MAX_VELOCITY_RAD_S[j] <= 0 ||
            Config::JOINT_MAX_ACCEL_RAD_S2[j] <= 0
        )
        {
            return false;
        }
    }

    return true;
}

bool requestReady()
{
    if (
        !Config::ENABLE_MOTOR_TRANSMISSION ||
        !Config::KINEMATICS_CONFIGURED ||
        !physicalSafetyConfigured() ||
        !physicalJointLimitsConfigured() ||
        !estopIsReleased()
    )
    {
        return false;
    }

    JointState measured{};

    if (
        jointStateMailbox == nullptr ||
        xQueuePeek(
            jointStateMailbox,
            &measured,
            0
        ) != pdPASS ||
        !jointStateIsFresh(measured, millis())
    )
    {
        return false;
    }

    taskENTER_CRITICAL();

    const bool allowed =
        systemStatus.fault == FaultCode::None &&
        (
            systemStatus.state == RobotState::Idle ||
            systemStatus.state == RobotState::Hold
        );

    if (allowed)
    {
        systemStatus.state = RobotState::Ready;
        systemStatus.stateChangedAtMs = millis();
        systemStatus.motionCommandPermitted = false;
    }

    taskEXIT_CRITICAL();

    return allowed;
}

bool requestActive()
{
    if (
        !Config::ENABLE_MOTOR_TRANSMISSION ||
        !physicalSafetyConfigured() ||
        !estopIsReleased() ||
        !physicalJointLimitsConfigured() ||
        !Config::KINEMATICS_CONFIGURED ||
        !controlDataReady(millis())
    )
    {
        return false;
    }

    taskENTER_CRITICAL();

    const bool allowed =
        systemStatus.state == RobotState::Ready &&
        systemStatus.fault == FaultCode::None;

    if (allowed)
    {
        systemStatus.state = RobotState::Active;
        systemStatus.stateChangedAtMs = millis();

        systemStatus.motionCommandPermitted = false;
    }

    taskEXIT_CRITICAL();

    return allowed;
}

bool requestIdle()
{
    taskENTER_CRITICAL();

    const bool allowed =
        systemStatus.fault == FaultCode::None &&
        (
            systemStatus.state == RobotState::Ready ||
            systemStatus.state == RobotState::Hold
        );

    if (allowed)
    {
        systemStatus.state = RobotState::Idle;
        systemStatus.stateChangedAtMs = millis();
        systemStatus.motionCommandPermitted = false;
    }

    taskEXIT_CRITICAL();

    return allowed;
}

void enterHold()
{
    taskENTER_CRITICAL();

    if (
        systemStatus.state == RobotState::Active &&
        systemStatus.fault == FaultCode::None
    )
    {
        systemStatus.state = RobotState::Hold;
        systemStatus.stateChangedAtMs = millis();
    }

    systemStatus.motionCommandPermitted = false;

    taskEXIT_CRITICAL();

    if (jointGoalMailbox != nullptr)
    {
    const JointGoal invalidGoal{};

    xQueueOverwrite(
        jointGoalMailbox,
        &invalidGoal
    );
    }
    if (jointCommandMailbox != nullptr)
    {
        const JointCommand invalidCommand{};

        xQueueOverwrite(
            jointCommandMailbox,
            &invalidCommand
        );
    }
}

void raiseFault(FaultCode fault)
{
    if (fault == FaultCode::None)
    {
        return;
    }

    taskENTER_CRITICAL();

    /*
     * Preserve the first detected fault. Otherwise a secondary
     * failure could hide the event that started the problem.
     */
    if (systemStatus.fault == FaultCode::None)
    {
        systemStatus.fault = fault;
        systemStatus.faultRaisedAtMs = millis();
    }

    if (
        fault == FaultCode::EmergencyStopActive ||
        systemStatus.state == RobotState::EmergencyStop
    )
    {
        systemStatus.state = RobotState::EmergencyStop;
    }
    else
    {
        systemStatus.state = RobotState::Fault;
    }

    systemStatus.stateChangedAtMs = millis();
    systemStatus.motionCommandPermitted = false;

    taskEXIT_CRITICAL();

    if (jointCommandMailbox != nullptr)
    {
        const JointCommand invalidCommand{};

        xQueueOverwrite(
            jointCommandMailbox,
            &invalidCommand
        );
    }

    forceMotorEnableDisabled();
}

// ============================================================
// Target and command validation
// ============================================================

bool validateTargetFields(const TargetPose& target)
{
    const bool positionFinite =
        isfinite(target.position.x) &&
        isfinite(target.position.y) &&
        isfinite(target.position.z);

    const bool orientationFinite =
        isfinite(target.orientation.w) &&
        isfinite(target.orientation.x) &&
        isfinite(target.orientation.y) &&
        isfinite(target.orientation.z);

    if (!positionFinite || !orientationFinite)
    {
        return false;
    }

    const float quaternionNormSquared =
        target.orientation.w * target.orientation.w +
        target.orientation.x * target.orientation.x +
        target.orientation.y * target.orientation.y +
        target.orientation.z * target.orientation.z;

    /*
     * This permits a small numerical error but rejects a clearly
     * invalid orientation. Later, the communication layer can
     * normalize accepted quaternions before publication.
     */
    if (
        quaternionNormSquared < 0.95f ||
        quaternionNormSquared > 1.05f
    )
    {
        return false;
    }

    if (
        !isfinite(target.maximumLinearVelocity) ||
        !isfinite(target.maximumAngularVelocity) ||
        target.maximumLinearVelocity < 0.0f ||
        target.maximumAngularVelocity < 0.0f
    )
    {
        return false;
    }

    if (
        target.validityMs == 0 ||
        target.validityMs >
            Config::MAX_TARGET_VALIDITY_MS
    )
    {
        return false;
    }

    /*
     * TODO:
     * Add the true Cartesian workspace limits after the final
     * base frame and V2 link dimensions are fixed.
     */

    return true;
}

bool targetIsFresh(
    const TargetPose& target,
    uint32_t nowMs
)
{
    return
        target.valid &&
        validateTargetFields(target) &&
        static_cast<uint32_t>(
            nowMs - target.receivedAtMs
        ) <= target.validityMs;
}

bool jointStateIsFresh(
    const JointState& state,
    uint32_t nowMs
)
{
    if (
        !state.valid ||
        state.onlineMask !=
            Config::ALL_JOINTS_ONLINE_MASK
    )
    {
        return false;
    }

    if (
        static_cast<uint32_t>(
            nowMs - state.measuredAtMs
        ) > Config::JOINT_STATE_MAX_AGE_MS
    )
    {
        return false;
    }

    for (
        uint8_t joint = 0;
        joint < Config::JOINT_COUNT;
        ++joint
    )
    {
        if (
            !isfinite(state.positionRad[joint]) ||
            !isfinite(
                state.velocityRadPerSecond[joint]
            )
        )
        {
            return false;
        }
    }

    return true;
}

bool validateJointGoal(const JointGoal& goal)
{
    if (
        !Config::JOINT_LIMITS_CONFIGURED ||
        !goal.valid ||
        goal.validityMs == 0 ||
        goal.validityMs > Config::JOINT_GOAL_VALIDITY_MS
    )
    {
        return false;
    }

    for (
        uint8_t j = 0;
        j < Config::JOINT_COUNT;
        ++j
    )
    {
        if (
            !isfinite(goal.positionRad[j]) ||
            !isfinite(goal.velocityLimitRadPerSecond[j]) ||

            goal.positionRad[j] <
                Config::JOINT_MIN_RAD[j] ||

            goal.positionRad[j] >
                Config::JOINT_MAX_RAD[j] ||

            goal.velocityLimitRadPerSecond[j] <= 0 ||

            goal.velocityLimitRadPerSecond[j] >
                Config::JOINT_MAX_VELOCITY_RAD_S[j] ||

            Config::JOINT_MAX_ACCEL_RAD_S2[j] <= 0
        )
        {
            return false;
        }
    }

    return true;
}

bool jointGoalIsFresh(
    const JointGoal& goal,
    uint32_t nowMs
)
{
    return validateJointGoal(goal) &&
        (uint32_t)(nowMs - goal.generatedAtMs)
            <= goal.validityMs;
}

bool validateJointCommand(const JointCommand& command)
{
    if (
        command.validityMs == 0 ||
        command.validityMs >
            Config::JOINT_COMMAND_VALIDITY_MS
    )
    {
        return false;
    }

    for (
        uint8_t joint = 0;
        joint < Config::JOINT_COUNT;
        ++joint
    )
    {
        if (
            !isfinite(command.positionRad[joint]) ||
            !isfinite(
                command.velocityLimitRadPerSecond[joint]
            ) ||
            command.velocityLimitRadPerSecond[joint] < 0.0f
        )
        {
            return false;
        }

        if (
    !Config::JOINT_LIMITS_CONFIGURED ||

    command.positionRad[joint] <
        Config::JOINT_MIN_RAD[joint] ||

    command.positionRad[joint] >
        Config::JOINT_MAX_RAD[joint] ||

    command.velocityLimitRadPerSecond[joint] >
        Config::JOINT_MAX_VELOCITY_RAD_S[joint]
)
{
    return false;
}
    }

    return true;
}

bool jointCommandIsFresh(
    const JointCommand& command,
    uint32_t nowMs
)
{
    return
        command.valid &&
        validateJointCommand(command) &&
        static_cast<uint32_t>(
            nowMs - command.generatedAtMs
        ) <= command.validityMs;
}

bool commandMatchesCurrentData(
    const JointCommand& command,
    uint32_t nowMs
)
{
    TargetPose target{};
    JointState measuredState{};

    if (
        targetMailbox == nullptr ||
        jointStateMailbox == nullptr
    )
    {
        return false;
    }

    if (
        xQueuePeek(
            targetMailbox,
            &target,
            0
        ) != pdPASS
    )
    {
        return false;
    }

    if (
        xQueuePeek(
            jointStateMailbox,
            &measuredState,
            0
        ) != pdPASS
    )
    {
        return false;
    }

    return
        targetIsFresh(target, nowMs) &&
        jointStateIsFresh(measuredState, nowMs) &&
        jointCommandIsFresh(command, nowMs) &&
        command.sourceSequence == target.sequence;
}

bool controlDataReady(uint32_t nowMs)
{
    JointCommand command{};

    if (
        jointCommandMailbox == nullptr ||
        xQueuePeek(
            jointCommandMailbox,
            &command,
            0
        ) != pdPASS
    )
    {
        return false;
    }

    return commandMatchesCurrentData(
        command,
        nowMs
    );
}

bool movementPermitted(
    const JointCommand& command,
    uint32_t nowMs
)
{
    const SystemStatus status =
        getSystemStatus();

    return
        Config::ENABLE_MOTOR_TRANSMISSION &&
        status.state == RobotState::Active &&
        status.fault == FaultCode::None &&
        status.motionCommandPermitted &&
        commandMatchesCurrentData(
            command,
            nowMs
        );
}

// ============================================================
// Kinematics and motor placeholders
// ============================================================

static inline float clampFloat(
    float value,
    float lo,
    float hi
)
{
    return value < lo
        ? lo
        : (value > hi ? hi : value);
}

bool advanceAxisProfile(AxisProfile& axis, float target, float velocityLimit, float accelerationLimit, float dt)
{
    if (
        !isfinite(axis.positionRad) ||
        !isfinite(axis.velocityRadPerSecond) ||
        !isfinite(target) ||
        !isfinite(velocityLimit) ||
        !isfinite(accelerationLimit) ||
        !isfinite(dt) ||
        velocityLimit <= 0.0f ||
        accelerationLimit <= 0.0f ||
        dt <= 0.0f ||
        dt > 0.05f
    )
    {
        return false;
    }

    const float error =
        target - axis.positionRad;

    const float brakingSpeed = sqrtf(
        fmaxf(
            0.0f,
            2.0f * accelerationLimit * fabsf(error)
        )
    );

    const float brakingMargin =
        0.5f * accelerationLimit * dt;

    const float requestedSpeed =
        (
            error > 0 ? 1.0f :
            (error < 0 ? -1.0f : 0.0f)
        ) *
        fminf(
            velocityLimit,
            fmaxf(0.0f, brakingSpeed - brakingMargin)
        );

    const float deltaSpeed =
        accelerationLimit * dt;

    if (
        fabsf(error) <= accelerationLimit * dt * dt &&
        fabsf(axis.velocityRadPerSecond) <= deltaSpeed
    )
    {
        axis.positionRad = target;
        axis.velocityRadPerSecond = 0.0f;
    }
    else
    {
        const float newSpeed = clampFloat(
            requestedSpeed,

            axis.velocityRadPerSecond - deltaSpeed,

            axis.velocityRadPerSecond + deltaSpeed
        );

        axis.positionRad += newSpeed * dt;
        axis.velocityRadPerSecond = newSpeed;
    }

    return
        isfinite(axis.positionRad) &&
        isfinite(axis.velocityRadPerSecond);
}

bool runTrajectoryMathSelfTest()
{
    AxisProfile axis{0.0f, 0.0f};

    float previousPosition = axis.positionRad;
    float previousSpeed = axis.velocityRadPerSecond;

    bool reached = false;

    for (int i = 0; i < 1000; ++i)
    {
        if (!advanceAxisProfile(
            axis,
            1.0f,
            0.65f,
            1.5f,
            0.01f
        ))
        {
            return false;
        }

        if (
            fabsf(axis.velocityRadPerSecond) > 0.651f ||
            fabsf(axis.velocityRadPerSecond - previousSpeed)
                > 0.0151f ||
            axis.positionRad < previousPosition - 0.0001f ||
            axis.positionRad > 1.00001f
        )
        {
            return false;
        }

        previousPosition = axis.positionRad;
        previousSpeed = axis.velocityRadPerSecond;

        if (fabsf(axis.positionRad - 1.0f) < 0.001f)
        {
            reached = true;
            break;
        }
    }

    if (!reached)
        return false;

    // Invalid velocity limit must be rejected.
    if (advanceAxisProfile(
        axis, 2.0f, 0.0f, 1.5f, 0.01f
    ))
    {
        return false;
    }

    // NaN input must be rejected.
    if (advanceAxisProfile(
        axis, NAN, 0.65f, 1.5f, 0.01f
    ))
    {
        return false;
    }

    // Test reverse movement.
    for (int i = 0; i < 1000; ++i)
    {
        if (!advanceAxisProfile(
            axis,
            -0.5f,
            0.65f,
            1.5f,
            0.01f
        ))
        {
            return false;
        }
    }

    return fabsf(axis.positionRad + 0.5f) < 0.002f;
}

namespace ArmKinematics
{
    struct ScrewAxis
    {
        Vector3 point;
        Vector3 axis;
    };

    // All points and axes are expressed in the robot
    // base frame when q1...q7 = 0.
    //
    // THESE ARE PLACEHOLDERS, NOT HARRP GEOMETRY.

    constexpr ScrewAxis joints[7] = {
        {{0,0,0}, {0,0,0}},
        {{0,0,0}, {0,0,0}},
        {{0,0,0}, {0,0,0}},
        {{0,0,0}, {0,0,0}},
        {{0,0,0}, {0,0,0}},
        {{0,0,0}, {0,0,0}},
        {{0,0,0}, {0,0,0}}
    };

    constexpr Vector3 homeToolPosition{0,0,0};
    constexpr Quaternion homeToolOrientation{1,0,0,0};

    struct State
    {
        Vector3 position;
        Quaternion orientation;
        Vector3 jointPoint[7];
        Vector3 jointAxis[7];
    };

    inline Vector3 add(Vector3 a, Vector3 b)
    {
        return {a.x+b.x, a.y+b.y, a.z+b.z};
    }

    inline Vector3 sub(Vector3 a, Vector3 b)
    {
        return {a.x-b.x, a.y-b.y, a.z-b.z};
    }

    inline Vector3 mul(Vector3 a, float s)
    {
        return {a.x*s, a.y*s, a.z*s};
    }

    inline float dot(Vector3 a, Vector3 b)
    {
        return a.x*b.x + a.y*b.y + a.z*b.z;
    }

    inline Vector3 cross(Vector3 a, Vector3 b)
    {
        return {
            a.y*b.z-a.z*b.y,
            a.z*b.x-a.x*b.z,
            a.x*b.y-a.y*b.x
        };
    }

    inline bool finite(Vector3 a)
    {
        return isfinite(a.x) &&
               isfinite(a.y) &&
               isfinite(a.z);
    }

    inline Quaternion qmul(Quaternion a, Quaternion b)
    {
        return {
            a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
            a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
            a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
            a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w
        };
    }

    inline Quaternion conj(Quaternion q)
    {
        return {q.w,-q.x,-q.y,-q.z};
    }

    inline Quaternion normalized(Quaternion q)
    {
        float n = sqrtf(
            q.w*q.w + q.x*q.x +
            q.y*q.y + q.z*q.z
        );

        if (n < 1e-8f)
            return {0,0,0,0};

        float k = 1.0f / n;

        return {q.w*k,q.x*k,q.y*k,q.z*k};
    }

    inline Vector3 rotate(Quaternion q, Vector3 v)
    {
        Vector3 u{q.x,q.y,q.z};
        Vector3 t=mul(cross(u,v),2.0f);

        return add(
            v,
            add(mul(t,q.w),cross(u,t))
        );
    }

    inline Quaternion axisRotation(Vector3 a, float angle)
    {
        float h=angle*0.5f;
        float s=sinf(h);

        return {
            cosf(h),
            a.x*s,
            a.y*s,
            a.z*s
        };
    }

    inline Vector3 rotationError(
        Quaternion target,
        Quaternion actual
    )
    {
        Quaternion e=normalized(
            qmul(target,conj(actual))
        );

        if (e.w<0)
            e={-e.w,-e.x,-e.y,-e.z};

        float s=sqrtf(
            e.x*e.x+e.y*e.y+e.z*e.z
        );

        float k=s<1e-6f
            ? 2.0f
            : 2.0f*atan2f(s,e.w)/s;

        return {e.x*k,e.y*k,e.z*k};
    }

    bool modelValid()
    {
        if (!Config::KINEMATICS_CONFIGURED ||
            !Config::JOINT_LIMITS_CONFIGURED ||
            !finite(homeToolPosition))
            return false;

        float n=
            homeToolOrientation.w*homeToolOrientation.w+
            homeToolOrientation.x*homeToolOrientation.x+
            homeToolOrientation.y*homeToolOrientation.y+
            homeToolOrientation.z*homeToolOrientation.z;

        if (!isfinite(n) || fabsf(n-1.0f)>0.01f)
            return false;

        for (int j=0; j<7; ++j)
        {
            const auto& a=joints[j];

            float axisNorm=dot(a.axis,a.axis);

            if (!finite(a.point) ||
                !finite(a.axis) ||
                fabsf(axisNorm-1.0f)>0.01f ||
                !isfinite(Config::JOINT_MIN_RAD[j]) ||
                !isfinite(Config::JOINT_MAX_RAD[j]) ||
                Config::JOINT_MIN_RAD[j] >=
                    Config::JOINT_MAX_RAD[j] ||
                Config::JOINT_MAX_VELOCITY_RAD_S[j]<=0)
                return false;
        }

        return true;
    }

    bool forward(const float q[7], State& out)
    {
        Vector3 p{0,0,0};
        Quaternion r{1,0,0,0};

        for (int j=0; j<7; ++j)
        {
            if (!isfinite(q[j]))
                return false;

            const auto& s=joints[j];

            out.jointPoint[j]=
                add(p,rotate(r,s.point));

            out.jointAxis[j]=
                rotate(r,s.axis);

            Quaternion step=
                axisRotation(s.axis,q[j]);

            p=add(
                p,
                rotate(
                    r,
                    sub(s.point,rotate(step,s.point))
                )
            );

            r=normalized(qmul(r,step));
        }

        out.position=add(
            p,
            rotate(r,homeToolPosition)
        );

        out.orientation=normalized(
            qmul(r,homeToolOrientation)
        );

        return finite(out.position) &&
               isfinite(out.orientation.w);
    }

    bool solve7(float a[7][8], float x[7])
    {
        for (int col=0; col<7; ++col)
        {
            int pivot=col;

            for (int row=col+1; row<7; ++row)
            {
                if (fabsf(a[row][col]) >
                    fabsf(a[pivot][col]))
                    pivot=row;
            }

            if (!isfinite(a[pivot][col]) ||
                fabsf(a[pivot][col])<1e-7f)
                return false;

            if (pivot!=col)
            {
                for (int k=col; k<8; ++k)
                {
                    float tmp=a[pivot][k];
                    a[pivot][k]=a[col][k];
                    a[col][k]=tmp;
                }
            }

            float inv=1.0f/a[col][col];

            for (int k=col; k<8; ++k)
                a[col][k]*=inv;

            for (int row=0; row<7; ++row)
            {
                if (row==col)
                    continue;

                float f=a[row][col];

                for (int k=col; k<8; ++k)
                    a[row][k]-=f*a[col][k];
            }
        }

        for (int i=0; i<7; ++i)
        {
            x[i]=a[i][7];

            if (!isfinite(x[i]))
                return false;
        }

        return true;
    }

    bool inverse(
        const TargetPose& target,
        const JointState& measured,
        JointGoal& goal
    )
    {
        goal={};

        if (!modelValid() || !finite(target.position))
            return false;

        float qnorm=
            target.orientation.w*target.orientation.w+
            target.orientation.x*target.orientation.x+
            target.orientation.y*target.orientation.y+
            target.orientation.z*target.orientation.z;

        if (!isfinite(qnorm) ||
            fabsf(qnorm-1.0f)>0.05f)
            return false;

        Quaternion wanted=
            normalized(target.orientation);

        float q[7],seed[7];

        for (int j=0; j<7; ++j)
        {
            float v=measured.positionRad[j];

            if (!isfinite(v) ||
                v<Config::JOINT_MIN_RAD[j] ||
                v>Config::JOINT_MAX_RAD[j])
                return false;

            q[j]=seed[j]=v;
        }

        constexpr float posWeight=2.0f;
        constexpr float damping=0.06f;
        constexpr float postureWeight=0.002f;

        for (int iter=0; iter<32; ++iter)
        {
            State s{};

            if (!forward(q,s))
                return false;

            Vector3 ep=sub(
                target.position,s.position
            );

            Vector3 er=rotationError(
                wanted,s.orientation
            );

            if (sqrtf(dot(ep,ep))<0.003f &&
                sqrtf(dot(er,er))<0.025f)
            {
                for (int j=0; j<7; ++j)
                {
                    goal.positionRad[j]=q[j];

                    goal.velocityLimitRadPerSecond[j]=
                        Config::JOINT_MAX_VELOCITY_RAD_S[j];
                }

                return true;
            }

            float error[6]={
                posWeight*ep.x,
                posWeight*ep.y,
                posWeight*ep.z,
                er.x,er.y,er.z
            };

            float J[6][7]{};

            for (int j=0; j<7; ++j)
            {
                Vector3 v=cross(
                    s.jointAxis[j],
                    sub(s.position,s.jointPoint[j])
                );

                J[0][j]=posWeight*v.x;
                J[1][j]=posWeight*v.y;
                J[2][j]=posWeight*v.z;

                J[3][j]=s.jointAxis[j].x;
                J[4][j]=s.jointAxis[j].y;
                J[5][j]=s.jointAxis[j].z;
            }

            float A[7][8]{};

            for (int i=0; i<7; ++i)
            {
                for (int j=0; j<7; ++j)
                {
                    for (int k=0; k<6; ++k)
                        A[i][j]+=J[k][i]*J[k][j];
                }

                A[i][i]+=
                    damping*damping+postureWeight;

                for (int k=0; k<6; ++k)
                    A[i][7]+=J[k][i]*error[k];

                A[i][7]+=
                    postureWeight*(seed[i]-q[i]);
            }

            float delta[7];

            if (!solve7(A,delta))
                return false;

            for (int j=0; j<7; ++j)
            {
                float step=fmaxf(
                    -0.12f,
                    fminf(0.12f,delta[j])
                );

                q[j]=fmaxf(
                    Config::JOINT_MIN_RAD[j],
                    fminf(
                        Config::JOINT_MAX_RAD[j],
                        q[j]+step
                    )
                );
            }
        }

        return false;
    }
}


namespace ArmBus
{
    struct MotorMap
    {
        uint8_t id;
        uint8_t protocol;
        int8_t direction;
        float reduction;
        float zeroDeg;
        float minimumMotorDeg;
        float maximumMotorDeg;
    };

    // Q1 through Q7 motor configurations.
    // All entries must be calibrated before use.
    //
    // Protocol: 1 or 2
    // Direction: -1 or +1
    // Reduction: motor rotations / joint rotation
    //
    // Empty mapping intentionally fails validation.

constexpr MotorMap mapping[7] = {
    // ID, Protocol, Direction, Reduction, Zero, Min, Max

    {1, 2, -1, 5.0f, 0.0f, 0.0f, 0.0f}, // Q1
    {2, 2, -1, 5.0f, 0.0f, 0.0f, 0.0f}, // Q2
    {3, 2, -1, 1.0f, 0.0f, 0.0f, 0.0f}, // Q3
    {4, 1, +1, 3.0f, 0.0f, 0.0f, 0.0f}, // Q4
    {5, 1, -1, 1.0f, 0.0f, 0.0f, 0.0f}, // Q5
    {6, 1, -1, 4.0f, 0.0f, 0.0f, 0.0f}, // Q6
    {7, 1, -1, 4.0f, 0.0f, 0.0f, 0.0f}  // Q7
};


    constexpr float MOTOR_DEG_TO_RAD =
    0.017453292519943295f;

constexpr float MOTOR_RAD_TO_DEG =
    57.29577951308232f;

    Dynamixel2Arduino dxl(
        Serial2,
        Config::DXL_DIR_PIN
    );

    bool initialized = false;

    bool configurationValid()
    {
        if (
            !Config::ARM_MOTOR_MAP_CONFIGURED ||
            Config::DXL_DIR_PIN < 0
        )
        {
            return false;
        }

        for (int j=0; j<7; ++j)
        {
            const MotorMap& m=mapping[j];

            if (
                m.id<1 ||
                m.id>252 ||
                (m.protocol!=1 && m.protocol!=2) ||
                (m.direction!=1 && m.direction!=-1) ||
                !isfinite(m.reduction) ||
                m.reduction<=0 ||
                !isfinite(m.zeroDeg) ||
                !isfinite(m.minimumMotorDeg) ||
                !isfinite(m.maximumMotorDeg) ||
                m.minimumMotorDeg>=m.maximumMotorDeg
            )
            {
                return false;
            }

            // Prevent duplicate motor addresses.
            for (int k=0; k<j; ++k)
            {
                if (mapping[k].id==m.id)
                    return false;
            }
        }

        return true;
    }

    bool initialize()
    {
        if (!configurationValid())
            return false;

        dxl.begin(Config::DXL_BAUD);

        for (int j=0; j<7; ++j)
        {
            dxl.setPortProtocolVersion(
                float(mapping[j].protocol)
            );

            if (!dxl.ping(mapping[j].id))
                return false;
        }

        initialized=true;
        return true;
    }

    bool readFeedback(JointState& state)
    {
        state={};

        if (!initialized)
            return false;

        for (int j=0; j<7; ++j)
        {
            const MotorMap& m=mapping[j];

            dxl.setPortProtocolVersion(
                float(m.protocol)
            );

            float pDeg=dxl.getPresentPosition(
                m.id,
                UNIT_DEGREE
            );

            bool positionOK =
                dxl.getLastLibErrCode()==DXL_LIB_OK;

            float vRPM=dxl.getPresentVelocity(
                m.id,
                UNIT_RPM
            );

            bool velocityOK =
                dxl.getLastLibErrCode()==DXL_LIB_OK;

            if (
                !positionOK ||
                !velocityOK ||
                !isfinite(pDeg) ||
                !isfinite(vRPM) ||
                pDeg<m.minimumMotorDeg ||
                pDeg>m.maximumMotorDeg
            )
            {
                return false;
            }

            const float factor =
                float(m.direction)*m.reduction;

            // Motor position -> robot joint position.
            state.positionRad[j] =
                ((pDeg - m.zeroDeg) / factor) * MOTOR_DEG_TO_RAD;

            // Motor RPM -> robot joint angular velocity.
            state.velocityRadPerSecond[j] =
                (vRPM/factor) *
                (2.0f*3.14159265358979323846f/60.0f);

            state.onlineMask |= uint8_t(1u<<j);
        }

        state.valid=true;
        return true;
    }

    bool writePositions(const JointCommand& command)
    {
        // Independent software transmission lock.
        if (
            !Config::ENABLE_MOTOR_TRANSMISSION ||
            !initialized ||
            !validateJointCommand(command)
        )
        {
            return false;
        }

        float motorDegrees[7];

        // Validate every target before transmitting.
        for (int j=0; j<7; ++j)
        {
            const MotorMap& m=mapping[j];

            motorDegrees[j] =
                m.zeroDeg +
                float(m.direction)*m.reduction*
                command.positionRad[j]*RAD_TO_DEG;

            if (
                !isfinite(motorDegrees[j]) ||
                motorDegrees[j]<m.minimumMotorDeg ||
                motorDegrees[j]>m.maximumMotorDeg
            )
            {
                return false;
            }
        }

        // Only the Motor task owns this bus.
        for (int j=0; j<7; ++j)
        {
            const MotorMap& m=mapping[j];

            dxl.setPortProtocolVersion(
                float(m.protocol)
            );

            if (!dxl.setGoalPosition(
                m.id,
                motorDegrees[j],
                UNIT_DEGREE
            ))
            {
                return false;
            }
        }

        return true;
    }
}



bool calculateInverseKinematics(
    const TargetPose& target,
    const JointState& measuredState,
    JointGoal& goal
)
{
    return ArmKinematics::inverse(
        target,
        measuredState,
        goal
    );
}



bool sendJointCommandToMotors(
    const JointCommand& command
)
{
    return ArmBus::writePositions(command);
}


// New trajectory calculation function
bool advanceAxisProfile(AxisProfile& axis, float goalPosition, float velocityLimit, float accelerationLimit, float dtSeconds);

bool sendJointCommandToMotors(const JointCommand& command);

void applyNonActiveMotorPolicy(RobotState state)
{
    (void)state;

    // Gravity-safe HOLD remains to be implemented.
    // Do not energize the motors in this build.

    forceMotorEnableDisabled();
}