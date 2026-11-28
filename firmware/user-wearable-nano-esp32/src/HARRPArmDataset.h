
#ifndef HARRP_ARM_DATASET_H
#define HARRP_ARM_DATASET_H

#include "HARRPProtocol.h"
#include <stdint.h>
#include <string.h>
#include <limits>

namespace HRP2Arm
{

// ============================================================
// ARM dataset definition
// ============================================================

constexpr size_t SESSION_OFFSET     = 0;
constexpr size_t SEQUENCE_OFFSET    = 4;
constexpr size_t TIMESTAMP_OFFSET   = 8;
constexpr size_t POSITION_OFFSET    = 12;
constexpr size_t ORIENTATION_OFFSET = 24;
constexpr size_t UPPER_ARM_OFFSET   = 40;
constexpr size_t FOREARM_OFFSET     = 56;
constexpr size_t PALM_OFFSET        = 72;

constexpr size_t PAYLOAD_SIZE = 88;

static_assert(
    PAYLOAD_SIZE == HRP2::ARM_PAYLOAD,
    "ARM payload size mismatch"
);

static_assert(
    sizeof(float) == 4 &&
    std::numeric_limits<float>::is_iec559,
    "ARM dataset requires IEEE-754 float32"
);

// ============================================================
// Application-level data structure
// ============================================================

struct ArmDataset
{
    uint32_t sessionToken;
    uint32_t sequence;
    uint32_t timestampMs;

    // Position in metres.
    float targetPosition[3];

    // Quaternion order: w, x, y, z.
    float targetOrientation[4];

    // Optional posture information.
    float upperArmOrientation[4];
    float forearmOrientation[4];
    float palmOrientation[4];
};

// ============================================================
// Float32 serialization
// ============================================================

inline void writeFloat(
    uint8_t* destination,
    float value
)
{
    uint32_t bits;

    memcpy(&bits, &value, sizeof(bits));

    HRP2::write32(destination, bits);
}

inline float readFloat(const uint8_t* source)
{
    uint32_t bits = HRP2::read32(source);

    float value;

    memcpy(&value, &bits, sizeof(value));

    return value;
}

// ============================================================
// Float array serialization
// ============================================================

inline void writeFloatArray(
    uint8_t* destination,
    const float* values,
    size_t count
)
{
    for (size_t i = 0; i < count; ++i)
    {
        writeFloat(destination + i * 4, values[i]);
    }
}

inline void readFloatArray(
    const uint8_t* source,
    float* values,
    size_t count
)
{
    for (size_t i = 0; i < count; ++i)
    {
        values[i] = readFloat(source + i * 4);
    }
}

// ============================================================
// ARM frame encoding
// ============================================================

inline bool encode(
    HRP2::Frame& frame,
    const ArmDataset& data
)
{
    uint8_t payload[PAYLOAD_SIZE]{};

    HRP2::write32(
        payload + SESSION_OFFSET,
        data.sessionToken
    );

    HRP2::write32(
        payload + SEQUENCE_OFFSET,
        data.sequence
    );

    HRP2::write32(
        payload + TIMESTAMP_OFFSET,
        data.timestampMs
    );

    writeFloatArray(
        payload + POSITION_OFFSET,
        data.targetPosition,
        3
    );

    writeFloatArray(
        payload + ORIENTATION_OFFSET,
        data.targetOrientation,
        4
    );

    writeFloatArray(
        payload + UPPER_ARM_OFFSET,
        data.upperArmOrientation,
        4
    );

    writeFloatArray(
        payload + FOREARM_OFFSET,
        data.forearmOrientation,
        4
    );

    writeFloatArray(
        payload + PALM_OFFSET,
        data.palmOrientation,
        4
    );

    return HRP2::encode(
        frame,
        HRP2::ARM,
        payload,
        PAYLOAD_SIZE
    );
}

// ============================================================
// ARM frame decoding
// ============================================================

inline bool decode(
    const HRP2::Frame& frame,
    ArmDataset& data
)
{
    if (
        HRP2::validate(frame.bytes, frame.length) !=
        HRP2::Validation::Valid
    )
    {
        return false;
    }

    if (frame.bytes[4] != HRP2::ARM)
    {
        return false;
    }

    const uint8_t* payload =
        frame.bytes + HRP2::HEADER_SIZE;

    data.sessionToken =
        HRP2::read32(payload + SESSION_OFFSET);

    data.sequence =
        HRP2::read32(payload + SEQUENCE_OFFSET);

    data.timestampMs =
        HRP2::read32(payload + TIMESTAMP_OFFSET);

    readFloatArray(
        payload + POSITION_OFFSET,
        data.targetPosition,
        3
    );

    readFloatArray(
        payload + ORIENTATION_OFFSET,
        data.targetOrientation,
        4
    );

    readFloatArray(
        payload + UPPER_ARM_OFFSET,
        data.upperArmOrientation,
        4
    );

    readFloatArray(
        payload + FOREARM_OFFSET,
        data.forearmOrientation,
        4
    );

    readFloatArray(
        payload + PALM_OFFSET,
        data.palmOrientation,
        4
    );

    return true;
}

} // namespace HRP2Arm

#endif
