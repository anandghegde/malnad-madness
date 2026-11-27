#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace mm::sim {

inline constexpr float kPi = 3.14159265358979323846f;
inline constexpr float kTwoPi = 6.28318530717958647692f;
inline constexpr float kDegToRad = kPi / 180.0f;
inline constexpr float kRadToDeg = 180.0f / kPi;
inline constexpr float kGravity = 9.81f;
inline constexpr float kSimDt = 1.0f / 240.0f;

inline float Clamp(float V, float Lo, float Hi) {
    return std::max(Lo, std::min(V, Hi));
}

inline float Lerp(float A, float B, float T) {
    return A + (B - A) * T;
}

struct Vec3 {
    float X = 0.0f;
    float Y = 0.0f;
    float Z = 0.0f;

    Vec3 operator+(const Vec3& O) const { return {X + O.X, Y + O.Y, Z + O.Z}; }
    Vec3 operator-(const Vec3& O) const { return {X - O.X, Y - O.Y, Z - O.Z}; }
    Vec3 operator-() const { return {-X, -Y, -Z}; }
    Vec3 operator*(float S) const { return {X * S, Y * S, Z * S}; }
    Vec3 operator/(float S) const { return {X / S, Y / S, Z / S}; }
    Vec3& operator+=(const Vec3& O) { X += O.X; Y += O.Y; Z += O.Z; return *this; }
    Vec3& operator-=(const Vec3& O) { X -= O.X; Y -= O.Y; Z -= O.Z; return *this; }
    Vec3& operator*=(float S) { X *= S; Y *= S; Z *= S; return *this; }
};

inline Vec3 operator*(float S, const Vec3& V) { return {V.X * S, V.Y * S, V.Z * S}; }

inline float Dot(const Vec3& A, const Vec3& B) {
    return A.X * B.X + A.Y * B.Y + A.Z * B.Z;
}

inline Vec3 Cross(const Vec3& A, const Vec3& B) {
    return {
        A.Y * B.Z - A.Z * B.Y,
        A.Z * B.X - A.X * B.Z,
        A.X * B.Y - A.Y * B.X
    };
}

inline float LengthSq(const Vec3& V) { return Dot(V, V); }
inline float Length(const Vec3& V) { return std::sqrt(LengthSq(V)); }

inline Vec3 Normalize(const Vec3& V, const Vec3& Fallback = {1.0f, 0.0f, 0.0f}) {
    const float L = Length(V);
    return (L > 1e-6f) ? (V / L) : Fallback;
}

inline Vec3 ClampMagnitude(const Vec3& V, float MaxLen) {
    const float L = Length(V);
    return (L > MaxLen && L > 1e-6f) ? (V * (MaxLen / L)) : V;
}

struct Quat {
    float X = 0.0f;
    float Y = 0.0f;
    float Z = 0.0f;
    float W = 1.0f;

    static Quat Identity() { return {0.0f, 0.0f, 0.0f, 1.0f}; }

    static Quat FromAxisAngle(const Vec3& Axis, float AngleRad) {
        const Vec3 N = Normalize(Axis, {0.0f, 0.0f, 1.0f});
        const float Half = AngleRad * 0.5f;
        const float S = std::sin(Half);
        return {N.X * S, N.Y * S, N.Z * S, std::cos(Half)};
    }

    Quat Normalized() const {
        const float L = std::sqrt(X * X + Y * Y + Z * Z + W * W);
        if (L <= 1e-6f) return Identity();
        const float Inv = 1.0f / L;
        return {X * Inv, Y * Inv, Z * Inv, W * Inv};
    }

    Quat Conjugate() const { return {-X, -Y, -Z, W}; }

    Quat operator*(const Quat& R) const {
        return {
            W * R.X + X * R.W + Y * R.Z - Z * R.Y,
            W * R.Y - X * R.Z + Y * R.W + Z * R.X,
            W * R.Z + X * R.Y - Y * R.X + Z * R.W,
            W * R.W - X * R.X - Y * R.Y - Z * R.Z
        };
    }

    Vec3 Rotate(const Vec3& V) const {
        const Vec3 U{X, Y, Z};
        const Vec3 T = Cross(U, V) * 2.0f;
        return V + T * W + Cross(U, T);
    }

    Vec3 Unrotate(const Vec3& V) const {
        return Conjugate().Rotate(V);
    }

    Vec3 Forward() const { return Rotate({1.0f, 0.0f, 0.0f}); }
    Vec3 Left() const { return Rotate({0.0f, 1.0f, 0.0f}); }
    Vec3 Up() const { return Rotate({0.0f, 0.0f, 1.0f}); }
};

inline float QuatDot(const Quat& A, const Quat& B) {
    return A.X * B.X + A.Y * B.Y + A.Z * B.Z + A.W * B.W;
}

inline Quat IntegrateQuatWorldAngVel(const Quat& Q, const Vec3& OmegaWorld, float Dt) {
    const Quat Spin{OmegaWorld.X, OmegaWorld.Y, OmegaWorld.Z, 0.0f};
    const Quat QDot = Spin * Q;
    Quat Next{
        Q.X + 0.5f * Dt * QDot.X,
        Q.Y + 0.5f * Dt * QDot.Y,
        Q.Z + 0.5f * Dt * QDot.Z,
        Q.W + 0.5f * Dt * QDot.W
    };
    return Next.Normalized();
}

struct Mat3 {
    float M[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};

    static Mat3 Diagonal(const Vec3& D) {
        Mat3 R{};
        R.M[0][0] = D.X; R.M[0][1] = 0.0f; R.M[0][2] = 0.0f;
        R.M[1][0] = 0.0f; R.M[1][1] = D.Y; R.M[1][2] = 0.0f;
        R.M[2][0] = 0.0f; R.M[2][1] = 0.0f; R.M[2][2] = D.Z;
        return R;
    }

    Vec3 Mul(const Vec3& V) const {
        return {
            M[0][0] * V.X + M[0][1] * V.Y + M[0][2] * V.Z,
            M[1][0] * V.X + M[1][1] * V.Y + M[1][2] * V.Z,
            M[2][0] * V.X + M[2][1] * V.Y + M[2][2] * V.Z
        };
    }

    Mat3 operator+(const Mat3& O) const {
        Mat3 R{};
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                R.M[r][c] = M[r][c] + O.M[r][c];
        return R;
    }

    Mat3 Inverse() const {
        const float C00 = M[1][1] * M[2][2] - M[1][2] * M[2][1];
        const float C01 = -(M[1][0] * M[2][2] - M[1][2] * M[2][0]);
        const float C02 = M[1][0] * M[2][1] - M[1][1] * M[2][0];
        const float Det = M[0][0] * C00 + M[0][1] * C01 + M[0][2] * C02;
        if (std::fabs(Det) < 1e-8f) {
            return Diagonal({1.0f, 1.0f, 1.0f});
        }
        const float InvDet = 1.0f / Det;
        Mat3 R{};
        R.M[0][0] = C00 * InvDet;
        R.M[0][1] = -(M[0][1] * M[2][2] - M[0][2] * M[2][1]) * InvDet;
        R.M[0][2] = (M[0][1] * M[1][2] - M[0][2] * M[1][1]) * InvDet;
        R.M[1][0] = C01 * InvDet;
        R.M[1][1] = (M[0][0] * M[2][2] - M[0][2] * M[2][0]) * InvDet;
        R.M[1][2] = -(M[0][0] * M[1][2] - M[0][2] * M[1][0]) * InvDet;
        R.M[2][0] = C02 * InvDet;
        R.M[2][1] = -(M[0][0] * M[2][1] - M[0][1] * M[2][0]) * InvDet;
        R.M[2][2] = (M[0][0] * M[1][1] - M[0][1] * M[1][0]) * InvDet;
        return R;
    }
};

inline Mat3 AddParallelAxisInertia(const Mat3& Base, float Mass, const Vec3& Offset) {
    const float R2 = Dot(Offset, Offset);
    Mat3 Shift{};
    Shift.M[0][0] = Mass * (R2 - Offset.X * Offset.X);
    Shift.M[0][1] = -Mass * (Offset.X * Offset.Y);
    Shift.M[0][2] = -Mass * (Offset.X * Offset.Z);
    Shift.M[1][0] = Shift.M[0][1];
    Shift.M[1][1] = Mass * (R2 - Offset.Y * Offset.Y);
    Shift.M[1][2] = -Mass * (Offset.Y * Offset.Z);
    Shift.M[2][0] = Shift.M[0][2];
    Shift.M[2][1] = Shift.M[1][2];
    Shift.M[2][2] = Mass * (R2 - Offset.Z * Offset.Z);
    return Base + Shift;
}

} // namespace mm::sim
