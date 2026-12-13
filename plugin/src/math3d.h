#pragma once
#include <math.h>
#include <stdint.h>

namespace rb {

constexpr float PI_F = 3.14159265358979323846f;
constexpr float DEG2RAD = PI_F / 180.f;

struct Vec3 {
    float x, y, z;
};

struct alignas(16) Vec4 {
    float x, y, z, w;
};

struct Quat {
    float x, y, z, w;
};

// Row-major 3x3 rotation matching LS3DF/Direct3D S_matrix upper-left 3x3:
// v_world = v.x * r0 + v.y * r1 + v.z * r2.
struct Mat3 {
    Vec3 r0, r1, r2;
};

inline float clampf(float x, float lo, float hi) {
    return x < lo ? lo : x > hi ? hi : x;
}

inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator-(Vec3 a) { return {-a.x, -a.y, -a.z}; }
inline Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline Vec3 operator*(float s, Vec3 a) { return {a.x * s, a.y * s, a.z * s}; }
inline Vec3& operator+=(Vec3& a, Vec3 b) { a = a + b; return a; }
inline Vec3& operator-=(Vec3& a, Vec3 b) { a = a - b; return a; }

inline float dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float lenSq(Vec3 a) { return dot(a, a); }
inline float len(Vec3 a) { return sqrtf(lenSq(a)); }

inline Vec3 lerpVec(Vec3 a, Vec3 b, float t) {
    return a + (b - a) * t;
}

inline bool finiteVec(Vec3 a) {
    return isfinite(a.x) && isfinite(a.y) && isfinite(a.z) &&
           fabsf(a.x) < 100000.f && fabsf(a.y) < 100000.f && fabsf(a.z) < 100000.f;
}

inline bool finiteQuat(Quat q) {
    return isfinite(q.x) && isfinite(q.y) && isfinite(q.z) && isfinite(q.w);
}

inline Vec3 normalizeSafe(Vec3 v, Vec3 fallback = {0.f, 1.f, 0.f}) {
    float q = lenSq(v);
    if (!(q > 1.e-12f)) return fallback;
    return v * (1.f / sqrtf(q));
}

inline Vec3 limitVec(Vec3 v, float maxLen) {
    float q = lenSq(v);
    if (q > maxLen * maxLen && q > 1.e-12f) return v * (maxLen / sqrtf(q));
    return v;
}

inline Quat quatIdentity() { return {0.f, 0.f, 0.f, 1.f}; }
inline Quat quatConj(Quat q) { return {-q.x, -q.y, -q.z, q.w}; }

inline Quat quatNormalize(Quat q) {
    if (!finiteQuat(q)) return quatIdentity();
    float n2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if (!(n2 > 1.e-12f)) return quatIdentity();
    float inv = 1.f / sqrtf(n2);
    return {q.x * inv, q.y * inv, q.z * inv, q.w * inv};
}

inline Quat quatMul(Quat a, Quat b) {
    return {
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z
    };
}

inline Vec3 quatRotate(Quat q, Vec3 v) {
    Vec3 u{q.x, q.y, q.z};
    Vec3 t = cross(u, v) * 2.f;
    return v + t * q.w + cross(u, t);
}

inline Vec3 quatInvRotate(Quat q, Vec3 v) {
    return quatRotate(quatConj(q), v);
}

inline Quat quatFromAxisAngle(Vec3 axis, float rad) {
    Vec3 u = normalizeSafe(axis, {0.f, 1.f, 0.f});
    float half = 0.5f * rad;
    float s = sinf(half);
    return quatNormalize({u.x * s, u.y * s, u.z * s, cosf(half)});
}

inline Quat quatFromRotVec(Vec3 rotVec) {
    float ang2 = lenSq(rotVec);
    if (ang2 < 1.e-12f) {
        return quatNormalize({0.5f * rotVec.x, 0.5f * rotVec.y, 0.5f * rotVec.z, 1.f});
    }
    float ang = sqrtf(ang2);
    float s = sinf(0.5f * ang) / ang;
    return quatNormalize({rotVec.x * s, rotVec.y * s, rotVec.z * s, cosf(0.5f * ang)});
}

inline Vec3 quatToRotVec(Quat q) {
    q = quatNormalize(q);
    if (q.w < 0.f) q = {-q.x, -q.y, -q.z, -q.w};
    float v2 = q.x * q.x + q.y * q.y + q.z * q.z;
    if (v2 < 1.e-12f) return {2.f * q.x, 2.f * q.y, 2.f * q.z};
    float v = sqrtf(v2);
    float ang = 2.f * atan2f(v, clampf(q.w, -1.f, 1.f));
    float s = ang / v;
    return {q.x * s, q.y * s, q.z * s};
}

inline Quat quatFromTo(Vec3 fromDir, Vec3 toDir) {
    Vec3 a = normalizeSafe(fromDir, {0.f, 1.f, 0.f});
    Vec3 b = normalizeSafe(toDir, {0.f, 1.f, 0.f});
    float d = clampf(dot(a, b), -1.f, 1.f);
    if (d > 0.99999f) return quatIdentity();
    if (d < -0.99999f) {
        Vec3 ortho = (fabsf(a.x) < 0.8f) ? cross(a, {1.f, 0.f, 0.f}) : cross(a, {0.f, 0.f, 1.f});
        return quatFromAxisAngle(ortho, PI_F);
    }
    Vec3 c = cross(a, b);
    return quatNormalize({c.x, c.y, c.z, 1.f + d});
}

inline Quat quatSlerp(Quat a, Quat b, float t) {
    a = quatNormalize(a);
    b = quatNormalize(b);
    float d = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    if (d < 0.f) {
        b = {-b.x, -b.y, -b.z, -b.w};
        d = -d;
    }
    d = clampf(d, 0.f, 1.f);
    if (d > 0.9995f) {
        return quatNormalize({
            a.x + (b.x - a.x) * t,
            a.y + (b.y - a.y) * t,
            a.z + (b.z - a.z) * t,
            a.w + (b.w - a.w) * t
        });
    }
    float theta0 = acosf(d);
    float sin0 = sinf(theta0);
    float theta = theta0 * t;
    float s1 = sinf(theta) / sin0;
    float s0 = cosf(theta) - d * s1;
    return quatNormalize({
        s0 * a.x + s1 * b.x,
        s0 * a.y + s1 * b.y,
        s0 * a.z + s1 * b.z,
        s0 * a.w + s1 * b.w
    });
}

inline Mat3 orthonormalizeMat3(Mat3 m) {
    // Match 0x7A2770 right-handed row-major orthogonalization: r2 = r0 x r1, r1 = r2 x r0.
    Vec3 r0 = normalizeSafe(m.r0, {1.f, 0.f, 0.f});
    Vec3 r2 = normalizeSafe(cross(r0, m.r1), {0.f, 0.f, 1.f});
    if (lenSq(cross(r0, m.r1)) < 1.e-10f) {
        Vec3 alt = (fabsf(r0.y) < 0.8f) ? Vec3{0.f, 1.f, 0.f} : Vec3{0.f, 0.f, 1.f};
        r2 = normalizeSafe(cross(r0, alt), {0.f, 0.f, 1.f});
    }
    Vec3 r1 = normalizeSafe(cross(r2, r0), {0.f, 1.f, 0.f});
    return {r0, r1, r2};
}

inline Mat3 mat3FromQuat(Quat q) {
    q = quatNormalize(q);
    return {
        quatRotate(q, {1.f, 0.f, 0.f}),
        quatRotate(q, {0.f, 1.f, 0.f}),
        quatRotate(q, {0.f, 0.f, 1.f})
    };
}

inline Mat3 mat3Transpose(Mat3 m) {
    return {
        {m.r0.x, m.r1.x, m.r2.x},
        {m.r0.y, m.r1.y, m.r2.y},
        {m.r0.z, m.r1.z, m.r2.z}
    };
}

inline Mat3 mat3Mul(Mat3 a, Mat3 b) {
    return {
        b.r0 * a.r0.x + b.r1 * a.r0.y + b.r2 * a.r0.z,
        b.r0 * a.r1.x + b.r1 * a.r1.y + b.r2 * a.r1.z,
        b.r0 * a.r2.x + b.r1 * a.r2.y + b.r2 * a.r2.z
    };
}

inline Quat quatFromMat3(Mat3 m) {
    m = orthonormalizeMat3(m);
    float tr = m.r0.x + m.r1.y + m.r2.z;
    Quat q{};
    if (tr > 0.f) {
        float s = 2.f * sqrtf(tr + 1.f);
        q.w = 0.25f * s;
        q.x = (m.r1.z - m.r2.y) / s;
        q.y = (m.r2.x - m.r0.z) / s;
        q.z = (m.r0.y - m.r1.x) / s;
    } else if (m.r0.x > m.r1.y && m.r0.x > m.r2.z) {
        float s = 2.f * sqrtf(clampf(1.f + m.r0.x - m.r1.y - m.r2.z, 1.e-6f, 10.f));
        q.x = 0.25f * s;
        q.w = (m.r1.z - m.r2.y) / s;
        q.y = (m.r0.y + m.r1.x) / s;
        q.z = (m.r0.z + m.r2.x) / s;
    } else if (m.r1.y > m.r2.z) {
        float s = 2.f * sqrtf(clampf(1.f + m.r1.y - m.r0.x - m.r2.z, 1.e-6f, 10.f));
        q.y = 0.25f * s;
        q.w = (m.r2.x - m.r0.z) / s;
        q.x = (m.r0.y + m.r1.x) / s;
        q.z = (m.r1.z + m.r2.y) / s;
    } else {
        float s = 2.f * sqrtf(clampf(1.f + m.r2.z - m.r0.x - m.r1.y, 1.e-6f, 10.f));
        q.z = 0.25f * s;
        q.w = (m.r0.y - m.r1.x) / s;
        q.x = (m.r0.z + m.r2.x) / s;
        q.y = (m.r1.z + m.r2.y) / s;
    }
    return quatNormalize(q);
}

// Decompose qRel = qSwing * qTwist where qTwist rotates purely around unit axis twistAxis.
inline void swingTwistDecompose(Quat qRel, Vec3 twistAxis, Quat& outSwing, Quat& outTwist) {
    qRel = quatNormalize(qRel);
    if (qRel.w < 0.f) qRel = {-qRel.x, -qRel.y, -qRel.z, -qRel.w};
    Vec3 a = normalizeSafe(twistAxis, {0.f, 1.f, 0.f});
    Vec3 p = a * dot({qRel.x, qRel.y, qRel.z}, a);
    float tw2 = dot(p, p) + qRel.w * qRel.w;
    if (tw2 < 1.e-10f) {
        outTwist = quatIdentity();
        outSwing = qRel;
        return;
    }
    outTwist = quatNormalize({p.x, p.y, p.z, qRel.w});
    outSwing = quatNormalize(quatMul(qRel, quatConj(outTwist)));
}

inline Vec3 worldInvInertiaVec(Quat q, Vec3 invILocal, Vec3 axis) {
    Vec3 loc = quatInvRotate(q, axis);
    Vec3 scaled{loc.x * invILocal.x, loc.y * invILocal.y, loc.z * invILocal.z};
    return quatRotate(q, scaled);
}

inline float generalizedInvInertia(Quat q, Vec3 invILocal, Vec3 unitAxis) {
    Vec3 loc = quatInvRotate(q, unitAxis);
    return loc.x * loc.x * invILocal.x +
           loc.y * loc.y * invILocal.y +
           loc.z * loc.z * invILocal.z;
}

// Segment p0..p1 vs q0..q1 closest points (Christer Ericson, Real-Time Collision Detection).
inline void closestPointsSegments(Vec3 p0, Vec3 p1, Vec3 q0, Vec3 q1,
                                  Vec3& outC0, Vec3& outC1) {
    Vec3 d1 = p1 - p0;
    Vec3 d2 = q1 - q0;
    Vec3 r = p0 - q0;
    float a = lenSq(d1);
    float e = lenSq(d2);
    float f = dot(d2, r);
    float s = 0.f, t = 0.f;
    if (a <= 1.e-10f && e <= 1.e-10f) {
        outC0 = p0;
        outC1 = q0;
        return;
    }
    if (a <= 1.e-10f) {
        s = 0.f;
        t = clampf(f / e, 0.f, 1.f);
    } else {
        float c = dot(d1, r);
        if (e <= 1.e-10f) {
            t = 0.f;
            s = clampf(-c / a, 0.f, 1.f);
        } else {
            float b = dot(d1, d2);
            float denom = a * e - b * b;
            if (denom > 1.e-10f) {
                s = clampf((b * f - c * e) / denom, 0.f, 1.f);
            } else {
                s = 0.f;
            }
            t = (b * s + f) / e;
            if (t < 0.f) {
                t = 0.f;
                s = clampf(-c / a, 0.f, 1.f);
            } else if (t > 1.f) {
                t = 1.f;
                s = clampf((b - c) / a, 0.f, 1.f);
            }
        }
    }
    outC0 = p0 + d1 * s;
    outC1 = q0 + d2 * t;
}

struct XorRng {
    uint32_t state;
    float signedUnit() {
        uint32_t x = state ? state : 1u;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        state = x;
        return float(x >> 8) * (1.f / 8388608.f) - 1.f;
    }
    float unit01() { return 0.5f * (signedUnit() + 1.f); }
};

} // namespace rb
