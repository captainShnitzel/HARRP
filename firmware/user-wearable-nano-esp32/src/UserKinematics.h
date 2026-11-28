
#ifndef USER_KINEMATICS_H
#define USER_KINEMATICS_H

#include <stdint.h>

namespace UserKinematics
{

// ============================================================
// HARRP V2 mechanical geometry [metres]
// ============================================================

constexpr float SHOULDER_TO_ELBOW_M = 0.35360f;
constexpr float ELBOW_TO_Q7_M      = 0.28288f;
constexpr float Q6_TO_Q7_M         = 0.03500f;
constexpr float ELBOW_TO_TCP_M     = 0.43630f;

// Derived link dimensions.

constexpr float L1 = SHOULDER_TO_ELBOW_M;

constexpr float L2 =
    ELBOW_TO_Q7_M - Q6_TO_Q7_M;

constexpr float L3 = Q6_TO_Q7_M;

constexpr float L4 =
    ELBOW_TO_TCP_M - ELBOW_TO_Q7_M;

constexpr float MAX_REACH_M =
    L1 + L2 + L3 + L4;

static_assert(
    L1 > 0 && L2 > 0 && L3 > 0 && L4 > 0,
    "Invalid robot link dimensions"
);

// ============================================================
// Mathematical types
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

// ============================================================
// Wrist orientation
// All angles are expressed in radians.
// ============================================================

struct WristAngles
{
    float q5;
    float q6;
    float q7;
};

// ============================================================
// Forward kinematics result
// ============================================================

struct Pose
{
    Vector3 position;

    Quaternion orientation;

    // Measured segment orientations.
    Quaternion upperArm;
    Quaternion forearm;
    Quaternion palm;

    // Reconstructed mechanical orientations.
    Quaternion forearmReference;
    Quaternion wristIntermediate;

    // Intermediate positions for diagnostics.
    Vector3 elbowPosition;
    Vector3 q6Position;
    Vector3 q7Position;

    WristAngles wrist;
};

// ============================================================
// Vector mathematics
// ============================================================

Vector3 add(
    const Vector3& a,
    const Vector3& b
);

Vector3 scale(
    const Vector3& v,
    float factor
);

float dot(
    const Vector3& a,
    const Vector3& b
);

Vector3 cross(
    const Vector3& a,
    const Vector3& b
);

bool normalize(Vector3& v);

// ============================================================
// Quaternion mathematics
// ============================================================

bool normalize(Quaternion& q);

Quaternion conjugate(const Quaternion& q);

Quaternion multiply(
    const Quaternion& a,
    const Quaternion& b
);

Vector3 rotate(
    const Quaternion& q,
    const Vector3& v
);

Quaternion rotationX(float angle);
Quaternion rotationY(float angle);
Quaternion rotationZ(float angle);

// ============================================================
// Calibration
// ============================================================

bool calibrate(
    const Quaternion& upperArm,
    const Quaternion& forearm,
    const Quaternion& palm
);

void invalidateCalibration();

bool isCalibrated();

// ============================================================
// Wrist reconstruction
// ============================================================

bool reconstructForearmReference(
    const Quaternion& upperArm,
    const Quaternion& forearm,
    Quaternion& output
);

bool decomposeWristOrientation(
    const Quaternion& forearmReference,
    const Quaternion& palm,
    WristAngles& output
);

// ============================================================
// Forward kinematics
// ============================================================

bool calculate(
    const Quaternion& upperArm,
    const Quaternion& forearm,
    const Quaternion& palm,
    Pose& output
);

// ============================================================
// Diagnostics
// ============================================================

bool selfTest();

} // namespace UserKinematics

#endif
