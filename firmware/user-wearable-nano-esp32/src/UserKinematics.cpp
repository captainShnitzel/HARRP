
#include "UserKinematics.h"

#include <math.h>

namespace UserKinematics
{

// ============================================================
// Constants
// ============================================================

static constexpr float PI_F = 3.14159265358979323846f;

static constexpr float EPSILON = 1.0e-6f;

static constexpr float WRIST_SINGULARITY_THRESHOLD = 0.01f;

// ============================================================
// Robot link vectors
// ============================================================

static constexpr Vector3 LINK_1
{
    L1, 0.0f, 0.0f
};

static constexpr Vector3 LINK_2
{
    L2, 0.0f, 0.0f
};

static constexpr Vector3 LINK_3
{
    L3, 0.0f, 0.0f
};

static constexpr Vector3 LINK_4
{
    L4, 0.0f, 0.0f
};

// ============================================================
// Calibration state
// ============================================================

static bool calibrated = false;

static Quaternion upperArmZero{};
static Quaternion forearmZero{};
static Quaternion palmZero{};

static Quaternion baseReference{};

// ============================================================
// Vector mathematics
// ============================================================

Vector3 add(
    const Vector3& a,
    const Vector3& b
)
{
    return
    {
        a.x + b.x,
        a.y + b.y,
        a.z + b.z
    };
}

Vector3 scale(
    const Vector3& v,
    float factor
)
{
    return
    {
        v.x * factor,
        v.y * factor,
        v.z * factor
    };
}

float dot(
    const Vector3& a,
    const Vector3& b
)
{
    return
        a.x * b.x +
        a.y * b.y +
        a.z * b.z;
}

Vector3 cross(
    const Vector3& a,
    const Vector3& b
)
{
    return
    {
        a.y*b.z - a.z*b.y,

        a.z*b.x - a.x*b.z,

        a.x*b.y - a.y*b.x
    };
}

bool normalize(Vector3& v)
{
    float n = dot(v, v);

    if (!isfinite(n) || n < EPSILON)
    {
        return false;
    }

    float inverseNorm = 1.0f / sqrtf(n);

    v = scale(v, inverseNorm);

    return true;
}

// ============================================================
// Quaternion mathematics
// ============================================================

bool normalize(Quaternion& q)
{
    float n =
        q.w*q.w +
        q.x*q.x +
        q.y*q.y +
        q.z*q.z;

    if (!isfinite(n) || n < EPSILON)
    {
        return false;
    }

    float inverseNorm = 1.0f / sqrtf(n);

    q.w *= inverseNorm;
    q.x *= inverseNorm;
    q.y *= inverseNorm;
    q.z *= inverseNorm;

    return true;
}

// Validate measured quaternion before normalization.

static bool normalizeMeasurement(Quaternion& q)
{
    float n =
        q.w*q.w +
        q.x*q.x +
        q.y*q.y +
        q.z*q.z;

    if (
        !isfinite(n) ||
        n < 0.95f ||
        n > 1.05f
    )
    {
        return false;
    }

    return normalize(q);
}

Quaternion conjugate(const Quaternion& q)
{
    return
    {
         q.w,
        -q.x,
        -q.y,
        -q.z
    };
}

Quaternion multiply(
    const Quaternion& a,
    const Quaternion& b
)
{
    return
    {
        a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,

        a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,

        a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,

        a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w
    };
}

Vector3 rotate(
    const Quaternion& q,
    const Vector3& v
)
{
    Quaternion vectorQuaternion
    {
        0.0f,
        v.x,
        v.y,
        v.z
    };

    Quaternion result = multiply(
        multiply(q, vectorQuaternion),
        conjugate(q)
    );

    return
    {
        result.x,
        result.y,
        result.z
    };
}

Quaternion rotationX(float angle)
{
    float half = angle * 0.5f;

    return
    {
        cosf(half),
        sinf(half),
        0.0f,
        0.0f
    };
}

Quaternion rotationY(float angle)
{
    float half = angle * 0.5f;

    return
    {
        cosf(half),
        0.0f,
        sinf(half),
        0.0f
    };
}

Quaternion rotationZ(float angle)
{
    float half = angle * 0.5f;

    return
    {
        cosf(half),
        0.0f,
        0.0f,
        sinf(half)
    };
}

// ============================================================
// Shortest rotation between two directions
// ============================================================

static bool shortestRotation(
    Vector3 from,
    Vector3 to,
    Quaternion& output
)
{
    if (!normalize(from) || !normalize(to))
    {
        return false;
    }

    float cosine = dot(from, to);

    if (cosine > 1.0f)
    {
        cosine = 1.0f;
    }

    if (cosine < -1.0f)
    {
        cosine = -1.0f;
    }

    // Opposite directions do not uniquely determine
    // a rotation axis.

    if (cosine < -0.9999f)
    {
        return false;
    }

    Vector3 axis = cross(from, to);

    output =
    {
        1.0f + cosine,
        axis.x,
        axis.y,
        axis.z
    };

    return normalize(output);
}

// ============================================================
// Calibration
// ============================================================

bool calibrate(
    const Quaternion& upperArm,
    const Quaternion& forearm,
    const Quaternion& palm
)
{
    calibrated = false;

    Quaternion u = upperArm;
    Quaternion f = forearm;
    Quaternion p = palm;

    if (
        !normalizeMeasurement(u) ||
        !normalizeMeasurement(f) ||
        !normalizeMeasurement(p)
    )
    {
        return false;
    }

    upperArmZero = u;
    forearmZero  = f;
    palmZero     = p;

    // Startup upper-arm frame defines the provisional
    // robot base reference.

    baseReference = u;

    calibrated = true;

    return true;
}

void invalidateCalibration()
{
    calibrated = false;
}

bool isCalibrated()
{
    return calibrated;
}

// ============================================================
// Convert sensor orientation to calibrated robot base
// ============================================================

static Quaternion segmentOrientation(
    const Quaternion& current,
    const Quaternion& initial
)
{
    Quaternion worldDelta = multiply(
        current,
        conjugate(initial)
    );

    Quaternion result = multiply(
        multiply(
            conjugate(baseReference),
            worldDelta
        ),
        baseReference
    );

    return result;
}

// ============================================================
// Reconstruct forearm orientation before Q5
// ============================================================

bool reconstructForearmReference(
    const Quaternion& upperArm,
    const Quaternion& forearm,
    Quaternion& output
)
{
    // Upper-arm longitudinal direction.

    Vector3 upperDirection = rotate(
        upperArm,
        {1.0f, 0.0f, 0.0f}
    );

    // Measured forearm longitudinal direction.
    // Axial rotation does not change this direction.

    Vector3 forearmDirection = rotate(
        forearm,
        {1.0f, 0.0f, 0.0f}
    );

    // Obtain the shortest rotation that aligns the
    // upper-arm direction with the forearm direction.

    Quaternion elbowSwing{};

    if (
        !shortestRotation(
            upperDirection,
            forearmDirection,
            elbowSwing
        )
    )
    {
        return false;
    }

    // Carry the upper-arm frame through elbow flexion,
    // without inheriting measured forearm axial twist.

    output = multiply(
        elbowSwing,
        upperArm
    );

    return normalize(output);
}

// ============================================================
// Q5-Q7 orientation decomposition
//
// Relative rotation:
// R = Rx(q5) * Rz(q6) * Ry(q7)
//
// Q5: axial rotation around X
// Q6: first wrist rotation around Z
// Q7: second wrist rotation around Y
// ============================================================

bool decomposeWristOrientation(
    const Quaternion& forearmReference,
    const Quaternion& palm,
    WristAngles& output
)
{
    Quaternion relative = multiply(
        conjugate(forearmReference),
        palm
    );

    if (!normalize(relative))
    {
        return false;
    }

    // Rotation matrix columns.

    Vector3 xAxis = rotate(
        relative,
        {1.0f, 0.0f, 0.0f}
    );

    Vector3 yAxis = rotate(
        relative,
        {0.0f, 1.0f, 0.0f}
    );

    Vector3 zAxis = rotate(
        relative,
        {0.0f, 0.0f, 1.0f}
    );

    float cosQ6 = sqrtf(
        yAxis.y*yAxis.y +
        yAxis.z*yAxis.z
    );

    // Near +/-90 degrees of Q6, Q5 and Q7
    // cannot be uniquely separated.

    if (
        !isfinite(cosQ6) ||
        cosQ6 < WRIST_SINGULARITY_THRESHOLD
    )
    {
        return false;
    }

    WristAngles result{};

    // Q5 - axial rotation.

    result.q5 = atan2f(
        yAxis.z,
        yAxis.y
    );

    // Q6 - first wrist axis.

    result.q6 = atan2f(
        -yAxis.x,
        cosQ6
    );

    // Q7 - second wrist axis.

    result.q7 = atan2f(
        zAxis.x,
        xAxis.x
    );

    if (
        !isfinite(result.q5) ||
        !isfinite(result.q6) ||
        !isfinite(result.q7)
    )
    {
        return false;
    }

    output = result;

    return true;
}

// ============================================================
// Core forward kinematics
//
// Input orientations are already expressed in the
// calibrated robot base frame.
// ============================================================

static bool calculateFromSegments(
    const Quaternion& upper,
    const Quaternion& forearm,
    const Quaternion& palm,
    Pose& output
)
{
    Pose result{};

    // ========================================================
    // Reconstruct pre-Q5 forearm reference
    // ========================================================

    if (
        !reconstructForearmReference(
            upper,
            forearm,
            result.forearmReference
        )
    )
    {
        return false;
    }

    // ========================================================
    // Derive Q5, Q6 and Q7 from palm orientation
    // ========================================================

    if (
        !decomposeWristOrientation(
            result.forearmReference,
            palm,
            result.wrist
        )
    )
    {
        return false;
    }

    // ========================================================
    // Orientation after Q5
    // ========================================================

    Quaternion afterQ5 = multiply(
        result.forearmReference,
        rotationX(result.wrist.q5)
    );

    // ========================================================
    // Orientation after Q6, before Q7
    // ========================================================

    Quaternion afterQ6 = multiply(
        afterQ5,
        rotationZ(result.wrist.q6)
    );

    if (!normalize(afterQ6))
    {
        return false;
    }

    result.wristIntermediate = afterQ6;

    // ========================================================
    // Shoulder -> elbow
    // ========================================================

    result.elbowPosition = rotate(
        upper,
        LINK_1
    );

    // ========================================================
    // Elbow -> Q6
    // ========================================================

    Vector3 forearmVector = rotate(
        result.forearmReference,
        LINK_2
    );

    result.q6Position = add(
        result.elbowPosition,
        forearmVector
    );

    // ========================================================
    // Q6 -> Q7
    // ========================================================

    Vector3 wristVector = rotate(
        result.wristIntermediate,
        LINK_3
    );

    result.q7Position = add(
        result.q6Position,
        wristVector
    );

    // ========================================================
    // Q7 -> palm centre
    // ========================================================

    Vector3 palmVector = rotate(
        palm,
        LINK_4
    );

    result.position = add(
        result.q7Position,
        palmVector
    );

    // ========================================================
    // End-effector orientation and posture
    // ========================================================

    result.orientation = palm;

    result.upperArm = upper;
    result.forearm  = forearm;
    result.palm     = palm;

    // ========================================================
    // Result validation
    // ========================================================

    if (
        !isfinite(result.position.x) ||
        !isfinite(result.position.y) ||
        !isfinite(result.position.z)
    )
    {
        return false;
    }

    float distanceSquared = dot(
        result.position,
        result.position
    );

    float maximumReach = MAX_REACH_M + 0.0001f;

    if (distanceSquared > maximumReach * maximumReach)
    {
        return false;
    }

    output = result;

    return true;
}

// ============================================================
// Public FK function
// ============================================================

bool calculate(
    const Quaternion& upperArm,
    const Quaternion& forearm,
    const Quaternion& palm,
    Pose& output
)
{
    if (!calibrated)
    {
        return false;
    }

    Quaternion u = upperArm;
    Quaternion f = forearm;
    Quaternion p = palm;

    if (
        !normalizeMeasurement(u) ||
        !normalizeMeasurement(f) ||
        !normalizeMeasurement(p)
    )
    {
        return false;
    }

    Quaternion upperOrientation =
        segmentOrientation(u, upperArmZero);

    Quaternion forearmOrientation =
        segmentOrientation(f, forearmZero);

    Quaternion palmOrientation =
        segmentOrientation(p, palmZero);

    if (
        !normalize(upperOrientation) ||
        !normalize(forearmOrientation) ||
        !normalize(palmOrientation)
    )
    {
        return false;
    }

    return calculateFromSegments(
        upperOrientation,
        forearmOrientation,
        palmOrientation,
        output
    );
}

// ============================================================
// Mathematical self-test
// Does not modify calibration or transmit data.
// ============================================================

static bool near(
    float actual,
    float expected,
    float tolerance = 0.0001f
)
{
    return fabsf(actual - expected) <= tolerance;
}

bool selfTest()
{
    constexpr Quaternion identity
    {
        1.0f, 0.0f, 0.0f, 0.0f
    };

    constexpr float HALF_PI = PI_F * 0.5f;

    Pose pose{};

    // TEST 1: fully extended neutral arm.

    if (
        !calculateFromSegments(
            identity,
            identity,
            identity,
            pose
        )
    )
    {
        return false;
    }

    if (
        !near(pose.position.x, MAX_REACH_M) ||
        !near(pose.position.y, 0.0f) ||
        !near(pose.position.z, 0.0f)
    )
    {
        return false;
    }

    // TEST 2: pure Q5 rotation.
    // Forearm IMU also rotates axially.
    // The axial motion must still appear as Q5.

    Quaternion rolled = rotationX(HALF_PI);

    if (
        !calculateFromSegments(
            identity,
            rolled,
            rolled,
            pose
        )
    )
    {
        return false;
    }

    if (
        !near(pose.wrist.q5, HALF_PI) ||
        !near(pose.wrist.q6, 0.0f) ||
        !near(pose.wrist.q7, 0.0f) ||
        !near(pose.position.x, MAX_REACH_M) ||
        !near(pose.position.y, 0.0f) ||
        !near(pose.position.z, 0.0f)
    )
    {
        return false;
    }

    // TEST 3: isolated Q7 rotation.
    // Q6 -> Q7 link must remain stationary.

    Quaternion bentWrist = rotationY(-HALF_PI);

    if (
        !calculateFromSegments(
            identity,
            identity,
            bentWrist,
            pose
        )
    )
    {
        return false;
    }

    if (
        !near(pose.position.x, L1 + L2 + L3) ||
        !near(pose.position.y, 0.0f) ||
        !near(pose.position.z, L4) ||
        !near(pose.wrist.q7, -HALF_PI)
    )
    {
        return false;
    }

    // TEST 4: combined Q5 and Q6 rotation.

    Quaternion combined = multiply(
        rotationX(HALF_PI),
        rotationZ(PI_F / 6.0f)
    );

    if (
        !calculateFromSegments(
            identity,
            identity,
            combined,
            pose
        )
    )
    {
        return false;
    }

    if (
        !near(pose.wrist.q5, HALF_PI) ||
        !near(pose.wrist.q6, PI_F / 6.0f) ||
        !near(pose.wrist.q7, 0.0f) ||
        !near(
            pose.position.x,
            L1 + L2 +
            (L3 + L4)*cosf(PI_F / 6.0f)
        ) ||
        !near(pose.position.y, 0.0f) ||
        !near(
            pose.position.z,
            (L3 + L4)*sinf(PI_F / 6.0f)
        )
    )
    {
        return false;
    }

    // TEST 5: 90-degree elbow flexion around +Z.

    Quaternion bentElbow = rotationZ(HALF_PI);

    if (
        !calculateFromSegments(
            identity,
            bentElbow,
            bentElbow,
            pose
        )
    )
    {
        return false;
    }

    if (
        !near(pose.position.x, L1) ||
        !near(pose.position.y, L2 + L3 + L4) ||
        !near(pose.position.z, 0.0f) ||
        !near(pose.wrist.q5, 0.0f) ||
        !near(pose.wrist.q6, 0.0f) ||
        !near(pose.wrist.q7, 0.0f)
    )
    {
        return false;
    }

    return true;
}

} // namespace UserKinematics
