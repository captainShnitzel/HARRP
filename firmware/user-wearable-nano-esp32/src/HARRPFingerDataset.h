
#ifndef HARRP_FINGER_DATASET_H
#define HARRP_FINGER_DATASET_H

#include "HARRPProtocol.h"

#include <stdint.h>
#include <string.h>
#include <math.h>
#include <limits>

namespace HRP2Finger
{

constexpr size_t SESSION_OFFSET   = 0;
constexpr size_t SEQUENCE_OFFSET  = 4;
constexpr size_t TIMESTAMP_OFFSET = 8;
constexpr size_t FINGER_OFFSET    = 12;

constexpr size_t FINGER_COUNT = 6;
constexpr size_t PAYLOAD_SIZE = 36;

static_assert(
    PAYLOAD_SIZE == HRP2::FINGER_PAYLOAD,
    "FINGER payload size mismatch"
);

static_assert(
    sizeof(float) == 4 &&
    std::numeric_limits<float>::is_iec559,
    "FINGER requires IEEE-754 float32"
);

enum FingerIndex : uint8_t
{
    THUMB_FLEX = 0,
    THUMB_ROTATION,
    INDEX,
    MIDDLE,
    RING,
    PINKIE
};

struct FingerDataset
{
    uint32_t sessionToken;
    uint32_t sequence;
    uint32_t timestampMs;

    float command[FINGER_COUNT];
};

inline bool validCommand(float value)
{
    return isfinite(value) &&
           value >= 0.0f &&
           value <= 1.0f;
}

inline void writeFloat(
    uint8_t* destination,
    float value
)
{
    uint32_t bits;

    memcpy(&bits, &value, sizeof(bits));

    HRP2::write32(destination, bits);
}

inline float readFloat(
    const uint8_t* source
)
{
    uint32_t bits = HRP2::read32(source);

    float value;

    memcpy(&value, &bits, sizeof(value));

    return value;
}

inline bool encode(
    HRP2::Frame& frame,
    const FingerDataset& data
)
{
    frame.length = 0;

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

    for (size_t i = 0; i < FINGER_COUNT; ++i)
    {
        if (!validCommand(data.command[i]))
        {
            return false;
        }

        writeFloat(
            payload + FINGER_OFFSET + i * 4,
            data.command[i]
        );
    }

    return HRP2::encode(
        frame,
        HRP2::FINGER,
        payload,
        PAYLOAD_SIZE
    );
}

inline bool decode(
    const HRP2::Frame& frame,
    FingerDataset& data
)
{
    if (
        HRP2::validate(frame.bytes, frame.length) !=
        HRP2::Validation::Valid
    )
    {
        return false;
    }

    if (frame.bytes[4] != HRP2::FINGER)
    {
        return false;
    }

    const uint8_t* payload =
        frame.bytes + HRP2::HEADER_SIZE;

    FingerDataset decoded{};

    decoded.sessionToken =
        HRP2::read32(payload + SESSION_OFFSET);

    decoded.sequence =
        HRP2::read32(payload + SEQUENCE_OFFSET);

    decoded.timestampMs =
        HRP2::read32(payload + TIMESTAMP_OFFSET);

    for (size_t i = 0; i < FINGER_COUNT; ++i)
    {
        decoded.command[i] = readFloat(
            payload + FINGER_OFFSET + i * 4
        );

        if (!validCommand(decoded.command[i]))
        {
            return false;
        }
    }

    data = decoded;

    return true;
}

} // namespace HRP2Finger

#endif
