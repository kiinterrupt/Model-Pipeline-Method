#pragma once
// Minimal vector/matrix types the model pipeline needs.
//
// If you already have your own Vector3 / Vector4 / Matrix, delete this file
// and point the includes at yours instead.  The only requirements are:
//
//   Vector3   x, y, z          + operator- , operator* (float), Length,
//                                LengthSqr, empty()
//   Vector4   x, y, z, w       (quaternion, w last)
//   Matrix    float m[4][4]    row-vector convention, see below
//
// CONVENTION.  Everything here is ROW-VECTOR: a point is transformed as
//     clip = float4(p, 1) * M
// not M * p.  This matches Unity's own view/projection matrices, which is
// where the view matrix in this pipeline comes from, and it matches the
// row_major float4x4 declarations in the HLSL.  Mixing the two conventions
// gives you a model that is transposed — it will render, and it will be
// wrong in a way that looks like a posing bug rather than a math bug.

#include <cmath>

struct Vector2 {
    float x, y;
    Vector2() : x(0), y(0) {}
    Vector2(float x, float y) : x(x), y(y) {}
    bool empty() const { return x == 0.f && y == 0.f; }
};

struct Vector3 {
    float x, y, z;
    Vector3() : x(0), y(0), z(0) {}
    Vector3(float x, float y, float z) : x(x), y(y), z(z) {}

    Vector3 operator+ (const Vector3& o) const { return { x + o.x, y + o.y, z + o.z }; }
    Vector3 operator- (const Vector3& o) const { return { x - o.x, y - o.y, z - o.z }; }
    Vector3 operator* (float s)          const { return { x * s,   y * s,   z * s   }; }
    Vector3 operator- ()                 const { return { -x, -y, -z }; }

    float Dot(const Vector3& o) const { return x*o.x + y*o.y + z*o.z; }
    float Length()    const { return sqrtf(x*x + y*y + z*z); }
    float LengthSqr() const { return x*x + y*y + z*z; }

    Vector3 Normalized() const {
        const float l = Length();
        return (l > 1e-4f) ? Vector3{ x / l, y / l, z / l } : Vector3{};
    }

    // An all-zero position means "no sample this frame", not the world origin.
    // The solver relies on this to tell a missing joint from a real one.
    bool empty() const { return x == 0.f && y == 0.f && z == 0.f; }
};

// Quaternion, w last — matches the RPM1 on-disk bone rotation layout.
struct Vector4 {
    float x, y, z, w;
    Vector4() : x(0), y(0), z(0), w(1) {}
    Vector4(float x, float y, float z, float w) : x(x), y(y), z(z), w(w) {}

    float Magnitude() const { return sqrtf(x*x + y*y + z*z + w*w); }
    Vector4 Normalized() const {
        const float m = Magnitude();
        if (m < 1e-6f) return Vector4{ 0.f, 0.f, 0.f, 1.f };
        const float inv = 1.f / m;
        return Vector4{ x * inv, y * inv, z * inv, w * inv };
    }
};

// View-projection matrix, row-vector convention.  Row 3 is the translation.
struct Matrix { float m[4][4]; };
