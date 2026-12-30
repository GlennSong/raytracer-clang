#ifndef RAYTRACER_MATH_H
#define RAYTRACER_MATH_H

#include <cmath>
#include <algorithm>
#include "proc_rng.h"
#include <random>   // random_device: the tracer's per-thread seed

namespace engine {

// Scalar precision for all engine math. Centralized here so float/double is a
// single switch point (see docs/decisions.md, ADR-0005). Defaults to double.
using Real = double;

constexpr Real PI = 3.14159265358979323846;
constexpr Real TAU = 2 * PI;                     // a whole turn
constexpr Real DEG_TO_RAD = PI / 180.0;          // (#184: one value, not a 15-digit pi written into a file)
constexpr Real RAD_TO_DEG = 180.0 / PI;

struct Vec3 {
    Real x, y, z;

    Vec3() : x(0), y(0), z(0) {}
    Vec3(Real x, Real y, Real z) : x(x), y(y), z(z) {}

    Vec3 operator+(const Vec3& v) const { return {x + v.x, y + v.y, z + v.z}; }
    Vec3 operator-(const Vec3& v) const { return {x - v.x, y - v.y, z - v.z}; }
    Vec3 operator*(Real t) const { return {x * t, y * t, z * t}; }
    Vec3 operator/(Real t) const { return {x / t, y / t, z / t}; }
    Vec3 operator*(const Vec3& v) const { return {x * v.x, y * v.y, z * v.z}; }
    Vec3 operator-() const { return {-x, -y, -z}; }

    Vec3& operator+=(const Vec3& v) { x += v.x; y += v.y; z += v.z; return *this; }
    Vec3& operator-=(const Vec3& v) { x -= v.x; y -= v.y; z -= v.z; return *this; }
    Vec3& operator*=(Real t) { x *= t; y *= t; z *= t; return *this; }
    Vec3& operator/=(Real t) { x /= t; y /= t; z /= t; return *this; }

    Real length() const { return std::sqrt(x * x + y * y + z * z); }
    Real lengthSquared() const { return x * x + y * y + z * z; }
};

inline Vec3 operator*(Real t, const Vec3& v) { return v * t; }

inline Real dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

inline Vec3 normalize(const Vec3& v) {
    Real len = v.length();
    if (len > 0) return v / len;
    return v;
}

inline Vec3 reflect(const Vec3& v, const Vec3& n) {
    return v - 2.0 * dot(v, n) * n;
}

inline Vec3 refract(const Vec3& uv, const Vec3& n, Real etaRatio) {
    Real cosTheta = std::min(dot(-uv, n), Real(1.0));
    Vec3 perpendicular = etaRatio * (uv + cosTheta * n);
    Vec3 parallel = -std::sqrt(std::abs(1.0 - perpendicular.lengthSquared())) * n;
    return perpendicular + parallel;
}

inline Real schlick(Real cosine, Real ior) {
    Real r0 = (1.0 - ior) / (1.0 + ior);
    r0 = r0 * r0;
    return r0 + (1.0 - r0) * std::pow(1.0 - cosine, 5.0);
}

inline Vec3 clampVec(const Vec3& v, Real lo, Real hi) {
    return {
        std::clamp(v.x, lo, hi),
        std::clamp(v.y, lo, hi),
        std::clamp(v.z, lo, hi)
    };
}

inline Vec3 lerp(const Vec3& a, const Vec3& b, Real t) {
    return a + (b - a) * t;
}

inline Real distance(const Vec3& a, const Vec3& b) { return (a - b).length(); }
inline Real distanceSquared(const Vec3& a, const Vec3& b) {
    return (a - b).lengthSquared();
}

inline Vec3 minVec(const Vec3& a, const Vec3& b) {
    return {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)};
}
inline Vec3 maxVec(const Vec3& a, const Vec3& b) {
    return {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)};
}

// ---- Comparing computed numbers ---------------------------------------------------------------------------------------
//
// Two numbers that were each worked out (a sum of lengths, a distance along a path, a point projected onto a line) are
// never compared with a bare ==, <= or <: the last bit of a sum decides the answer. (A stop placed AT a stretch's start
// came out 7.1e-15 m past it, and `stop <= start` said no: the cause of a collision, 2026-11-14.) They are compared by
// the questions below, with a NAMED tolerance that says how close counts as the same.
//
// THE FIVE QUESTIONS all read ONE number, d (comparedDifference below: a - b, or zero when a and b are equal), against
// ONE tolerance, so they can never disagree at the boundary:
//   strictlyBefore(a, b, eps)   a is before b by more than the tolerance      d < -eps
//   approxEqual(a, b, eps)      a and b are the same within the tolerance     |d| <= eps
//   strictlyPast(a, b, eps)     a is past b by more than the tolerance        d > eps
//   atOrBefore(a, b, eps)       a is before b, or the same                    d <= eps     (before or equal)
//   atOrPast(a, b, eps)         a is past b, or the same                      d >= -eps    (past or equal)
// For any a and b that are numbers (the infinities included) and eps >= 0, EXACTLY ONE of strictlyBefore, approxEqual,
// strictlyPast is true, atOrBefore is "not strictlyPast" and atOrPast is "not strictlyBefore" (tests/test_math.cpp
// checks it at the tolerance, one step of a double either side of it, and at the infinities). "Before" and "past" are
// along a number line: smaller and larger.
//
// WHAT IS NOT A NUMBER, AND THE INFINITIES (each is deliberate):
//   - EQUAL VALUES ARE THE SAME, ALWAYS, the infinities too: the code uses infinity for "never" and "no stop" (the
//     driving's kNever, kForever, kFar), and a bare `never <= never` is true. So two infinities of one sign are the same
//     (approxEqual, atOrBefore and atOrPast true; neither strictly before nor past), and swapping a bare `a <= b` for
//     atOrBefore(a, b, eps) never changes the answer when both are "never". (Their plain difference would not be a
//     number; that is why d is zero for equal values.)
//   - one side infinite, the other finite, or infinities of opposite signs: strictly before or strictly past, as the
//     signs say; never the same.
//   - a or b is NaN: every question answers false. Nothing is before, at or past a number that does not exist, so with a
//     NaN atOrBefore is NOT "not strictlyPast": a caller that must act on a NaN checks for it.
//   - eps must be zero or more. A NaN eps makes every question false; a negative one is a caller's fault (nothing is
//     the same, and "before" and "past" can both hold).
//
// approxEqual keeps its old default tolerance (1e-6, no unit) for the callers written before the named ones. NEW CODE
// PASSES A NAMED TOLERANCE; the ordered questions have no default for that reason.
//
// The Vec3 approxEqual asks each coordinate on its own (a box: two points up to eps * sqrt(3) apart pass). The plan-point
// (Vec2) one in engine/procgen/city/polygon.h asks the DISTANCE between the points instead, as the road code's
// same-point checks do; the two differ on purpose, and this one is kept as it is for its callers.
inline Real comparedDifference(Real a, Real b) { return a == b ? Real(0) : a - b; }
inline bool approxEqual(Real a, Real b, Real eps = 1e-6) {
    return std::abs(comparedDifference(a, b)) <= eps;
}
inline bool approxEqual(const Vec3& a, const Vec3& b, Real eps = 1e-6) {
    return approxEqual(a.x, b.x, eps) && approxEqual(a.y, b.y, eps) &&
           approxEqual(a.z, b.z, eps);
}
inline bool strictlyBefore(Real a, Real b, Real eps) { return comparedDifference(a, b) < -eps; }
inline bool strictlyPast(Real a, Real b, Real eps) { return comparedDifference(a, b) > eps; }
inline bool atOrBefore(Real a, Real b, Real eps) { return comparedDifference(a, b) <= eps; }
inline bool atOrPast(Real a, Real b, Real eps) { return comparedDifference(a, b) >= -eps; }

// THE NAMED TOLERANCES FOR LENGTHS (metres). Each is defined here once; a file that needs one uses it by name.
// THE EXISTING CODE DOES NOT AGREE EVERYWHERE, and these two are the values to converge on, not a summary of what is
// there: a "same point" is 1 cm in lanes/swept_body.h (kSweptSamePoint) and 1e-9 m in swept_body.cpp (kSameLinePoint).
// Each such place needs a DECISION when it is converted (does anything depend on the other value?), not a rename.
//   kSamePoint: two positions closer than this are one place: 1 mm. Anything the engine works out (a cut along a road, a
//     point projected onto a line, a sum of path lengths) is good to far better than this, and nothing drawn or driven
//     is smaller. The value the road builder uses for "two stations are one" (lanes/lane_level.cpp kCutTolerance,
//     kSliceGap, kJoinReported; lane_graph.cpp kLengthTolerance).
constexpr Real kSamePoint = 1e-3;
//   kWrittenStation: two stations along a road are one place when they are within this: three quarters of a centimetre.
//     The road file and the planner write stations to the centimetre. A number and its own written form are up to half a
//     centimetre apart (12.125 is written 12.13), and two different written numbers are at least a whole centimetre
//     apart, so the value must lie between the two: half a centimetre sits exactly on the first (the last bit of a sum
//     would decide) and a whole centimetre exactly on the second. The ONE value for every join made by station
//     (roads/road_model_parts.h sameWrittenStation; the ordered helpers above with this as their eps). Issue #292: it
//     was 1 cm here and in lanes/lane_expand.h, half a centimetre in the old street map and lanes/road_layout.cpp, and a
//     millionth of a metre in lanes/road_layout.cpp. The same value answers for two plan POINTS the planner wrote to the
//     centimetre (two road ends made from one point: lanes/road_layout.cpp, a planned city's junctions): the same point
//     written twice is the same text, and two different written points are a whole centimetre apart or more.
//     lanes/road_layout.h once had a value of its own for that, a whole centimetre (kPlannerSameEnd), on the boundary.
constexpr Real kWrittenStation = 7.5e-3;
// (No named tolerance for angles or for times yet: the existing code does not agree on one value for either.)

struct Ray {
    Vec3 origin;
    Vec3 direction;

    Ray() {}
    Ray(const Vec3& origin, const Vec3& direction)
        : origin(origin), direction(direction) {}

    Vec3 at(Real t) const { return origin + direction * t; }
};

struct Quat;

struct Mat4 {
    Real m[4][4];

    Mat4() {
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
                m[i][j] = (i == j) ? 1.0 : 0.0;
    }

    static Mat4 identity() { return Mat4(); }

    static Mat4 translate(Real tx, Real ty, Real tz) {
        Mat4 result;
        result.m[0][3] = tx;
        result.m[1][3] = ty;
        result.m[2][3] = tz;
        return result;
    }

    static Mat4 scale(Real sx, Real sy, Real sz) {
        Mat4 result;
        result.m[0][0] = sx;
        result.m[1][1] = sy;
        result.m[2][2] = sz;
        return result;
    }

    static Mat4 rotateX(Real radians) {
        Mat4 result;
        Real c = std::cos(radians);
        Real s = std::sin(radians);
        result.m[1][1] = c;  result.m[1][2] = -s;
        result.m[2][1] = s;  result.m[2][2] = c;
        return result;
    }

    static Mat4 rotateY(Real radians) {
        Mat4 result;
        Real c = std::cos(radians);
        Real s = std::sin(radians);
        result.m[0][0] = c;  result.m[0][2] = s;
        result.m[2][0] = -s; result.m[2][2] = c;
        return result;
    }

    static Mat4 rotateZ(Real radians) {
        Mat4 result;
        Real c = std::cos(radians);
        Real s = std::sin(radians);
        result.m[0][0] = c;  result.m[0][1] = -s;
        result.m[1][0] = s;  result.m[1][1] = c;
        return result;
    }

    // Right-handed perspective projection mapping clip-space depth to [0, 1]
    // (Metal/Vulkan/D3D convention), with the camera looking down -z. Built
    // engine-side so the math is backend-neutral and testable (see ADR-0009);
    // the backend transposes to its column-major layout when uploading.
    static Mat4 perspective(Real fovYRadians, Real aspect, Real nearPlane, Real farPlane) {
        Real yScale = 1.0 / std::tan(fovYRadians * 0.5);
        Real xScale = yScale / aspect;
        Real zRange = farPlane - nearPlane;

        Mat4 result;
        result.m[0][0] = xScale;
        result.m[1][1] = yScale;
        result.m[2][2] = -farPlane / zRange;
        result.m[2][3] = -(farPlane * nearPlane) / zRange;
        result.m[3][2] = -1.0;
        result.m[3][3] = 0.0;
        // Off-diagonal entries left from identity construction are all zero
        // except the ones set above; the remaining identity 1s we override here.
        return result;
    }

    // Orthographic projection (centered, given full height and aspect) mapping
    // clip-space depth to [0, 1]. Same conventions as perspective().
    static Mat4 orthographic(Real height, Real aspect, Real nearPlane, Real farPlane) {
        Real h = height;
        Real w = height * aspect;
        Real zRange = farPlane - nearPlane;

        Mat4 result;
        result.m[0][0] = 2.0 / w;
        result.m[1][1] = 2.0 / h;
        result.m[2][2] = -1.0 / zRange;
        result.m[2][3] = -nearPlane / zRange;
        return result;
    }

    // Reverse-Z clip-space flip: maps a [0,1] forward-depth clip vector to
    // reverse depth (near->1, far->0). Pre-multiply a projection by this
    // (reverseZ() * perspective(...)) to get a reverse-Z projection, which
    // spreads float depth-buffer precision near-uniformly across a wide far
    // plane (ADR-0034 Phase 0). Acts on clip coords before the perspective
    // divide: z' = w - z, w' = w, so z'/w' = 1 - z/w. Works for perspective
    // and orthographic alike. GPU-depth-path only; CPU frustum/picking keep the
    // forward projection (the view volume is identical either way).
    static Mat4 reverseZ() {
        Mat4 r;            // identity
        r.m[2][2] = -1.0;
        r.m[2][3] = 1.0;
        return r;
    }

    // Right-handed view matrix (world -> view), camera at eye looking toward
    // center; matches the renderer convention of looking down -z. Built engine-
    // side so it is backend-neutral and testable (companion to the projection
    // helpers; see ADR-0009).
    static Mat4 lookAt(const Vec3& eye, const Vec3& center, const Vec3& up) {
        Vec3 f = normalize(center - eye);
        Vec3 s = normalize(cross(f, up));
        Vec3 u = cross(s, f);

        Mat4 m;
        m.m[0][0] = s.x;  m.m[0][1] = s.y;  m.m[0][2] = s.z;  m.m[0][3] = -dot(s, eye);
        m.m[1][0] = u.x;  m.m[1][1] = u.y;  m.m[1][2] = u.z;  m.m[1][3] = -dot(u, eye);
        m.m[2][0] = -f.x; m.m[2][1] = -f.y; m.m[2][2] = -f.z; m.m[2][3] = dot(f, eye);
        return m;
    }

    // Compose translation * rotation * scale into a model matrix. Defined after
    // Quat below.
    static Mat4 trs(const Vec3& translation, const Quat& rotation,
                    const Vec3& scale);

    Mat4 operator*(const Mat4& b) const {
        Mat4 result;
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++) {
                result.m[i][j] = 0;
                for (int k = 0; k < 4; k++)
                    result.m[i][j] += m[i][k] * b.m[k][j];
            }
        return result;
    }

    Vec3 transformPoint(const Vec3& p) const {
        Real w = m[3][0] * p.x + m[3][1] * p.y + m[3][2] * p.z + m[3][3];
        return {
            (m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z + m[0][3]) / w,
            (m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z + m[1][3]) / w,
            (m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z + m[2][3]) / w
        };
    }

    Vec3 transformDirection(const Vec3& d) const {
        return {
            m[0][0] * d.x + m[0][1] * d.y + m[0][2] * d.z,
            m[1][0] * d.x + m[1][1] * d.y + m[1][2] * d.z,
            m[2][0] * d.x + m[2][1] * d.y + m[2][2] * d.z
        };
    }

    Mat4 transpose() const {
        Mat4 r;
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
                r.m[i][j] = m[j][i];
        return r;
    }

    // 4×4 matrix inverse via cofactor expansion. Returns identity if singular.
    Mat4 inverse() const {
        // Compute cofactors for each element of the result
        Real c[16]; // cofactors laid out row-major
        const Real* s = &m[0][0];

        c[0]  =  s[5]*(s[10]*s[15]-s[11]*s[14]) - s[9]*(s[6]*s[15]-s[7]*s[14]) + s[13]*(s[6]*s[11]-s[7]*s[10]);
        c[1]  = -(s[4]*(s[10]*s[15]-s[11]*s[14]) - s[8]*(s[6]*s[15]-s[7]*s[14]) + s[12]*(s[6]*s[11]-s[7]*s[10]));
        c[2]  =  s[4]*(s[9]*s[15]-s[11]*s[13]) - s[8]*(s[5]*s[15]-s[7]*s[13]) + s[12]*(s[5]*s[11]-s[7]*s[9]);
        c[3]  = -(s[4]*(s[9]*s[14]-s[10]*s[13]) - s[8]*(s[5]*s[14]-s[6]*s[13]) + s[12]*(s[5]*s[10]-s[6]*s[9]));

        c[4]  = -(s[1]*(s[10]*s[15]-s[11]*s[14]) - s[9]*(s[2]*s[15]-s[3]*s[14]) + s[13]*(s[2]*s[11]-s[3]*s[10]));
        c[5]  =  s[0]*(s[10]*s[15]-s[11]*s[14]) - s[8]*(s[2]*s[15]-s[3]*s[14]) + s[12]*(s[2]*s[11]-s[3]*s[10]);
        c[6]  = -(s[0]*(s[9]*s[15]-s[11]*s[13]) - s[8]*(s[1]*s[15]-s[3]*s[13]) + s[12]*(s[1]*s[11]-s[3]*s[9]));
        c[7]  =  s[0]*(s[9]*s[14]-s[10]*s[13]) - s[8]*(s[1]*s[14]-s[2]*s[13]) + s[12]*(s[1]*s[10]-s[2]*s[9]);

        c[8]  =  s[1]*(s[6]*s[15]-s[7]*s[14]) - s[5]*(s[2]*s[15]-s[3]*s[14]) + s[13]*(s[2]*s[7]-s[3]*s[6]);
        c[9]  = -(s[0]*(s[6]*s[15]-s[7]*s[14]) - s[4]*(s[2]*s[15]-s[3]*s[14]) + s[12]*(s[2]*s[7]-s[3]*s[6]));
        c[10] =  s[0]*(s[5]*s[15]-s[7]*s[13]) - s[4]*(s[1]*s[15]-s[3]*s[13]) + s[12]*(s[1]*s[7]-s[3]*s[5]);
        c[11] = -(s[0]*(s[5]*s[14]-s[6]*s[13]) - s[4]*(s[1]*s[14]-s[2]*s[13]) + s[12]*(s[1]*s[6]-s[2]*s[5]));

        c[12] = -(s[1]*(s[6]*s[11]-s[7]*s[10]) - s[5]*(s[2]*s[11]-s[3]*s[10]) + s[9]*(s[2]*s[7]-s[3]*s[6]));
        c[13] =  s[0]*(s[6]*s[11]-s[7]*s[10]) - s[4]*(s[2]*s[11]-s[3]*s[10]) + s[8]*(s[2]*s[7]-s[3]*s[6]);
        c[14] = -(s[0]*(s[5]*s[11]-s[7]*s[9]) - s[4]*(s[1]*s[11]-s[3]*s[9]) + s[8]*(s[1]*s[7]-s[3]*s[5]));
        c[15] =  s[0]*(s[5]*s[10]-s[6]*s[9]) - s[4]*(s[1]*s[10]-s[2]*s[9]) + s[8]*(s[1]*s[6]-s[2]*s[5]);

        Real det = s[0]*c[0] + s[1]*c[1] + s[2]*c[2] + s[3]*c[3];
        if (std::abs(det) < 1e-12) return Mat4(); // singular → identity

        Real invDet = 1.0 / det;
        Mat4 r;
        // Transpose of cofactor matrix divided by determinant
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
                r.m[j][i] = c[i * 4 + j] * invDet;
        return r;
    }
};

// Unit quaternion for rotations. Stored (x, y, z, w) with w the scalar part;
// identity is (0, 0, 0, 1). Preferred over Euler angles for orientation: no
// gimbal lock, clean composition, and slerp for wobble-free interpolation (the
// limitation ADR-0006 flagged). Bridges cleanly to physics quaternions.
struct Quat {
    Real x, y, z, w;

    Quat() : x(0), y(0), z(0), w(1) {}
    Quat(Real x, Real y, Real z, Real w) : x(x), y(y), z(z), w(w) {}

    static Quat identity() { return Quat(); }

    static Quat fromAxisAngle(const Vec3& axis, Real radians) {
        Vec3 n = normalize(axis);
        Real half = radians * 0.5;
        Real s = std::sin(half);
        return Quat(n.x * s, n.y * s, n.z * s, std::cos(half));
    }

    // The shortest turn that takes the direction `from` to the direction `to` (neither need be of length 1). Opposite
    // ones have no shortest: then it is half round about x, or about y when they lie along x.
    static Quat between(const Vec3& from, const Vec3& to) {
        const Vec3 a = normalize(from), b = normalize(to);
        const Real c = engine::dot(a, b);
        if (c > 0.99999) return identity();
        if (c < -0.99999) return fromAxisAngle(std::fabs(a.x) < 0.9 ? cross(a, cross(Vec3(1, 0, 0), a)) : Vec3(0, 1, 0), PI);
        return fromAxisAngle(cross(a, b), std::acos(std::clamp(c, Real(-1), Real(1))));
    }

    // Orientation from the (orthonormal) upper-3x3 of a column-vector-
    // convention matrix — e.g. a gizmo-manipulated transform with the scale
    // divided out. Shepperd's method: pick the largest diagonal pivot for
    // numerical stability.
    static Quat fromRotationMatrix(const Mat4& m) {
        Real trace = m.m[0][0] + m.m[1][1] + m.m[2][2];
        Quat q;
        if (trace > 0.0) {
            Real s = std::sqrt(trace + 1.0) * 2.0;
            q = Quat((m.m[2][1] - m.m[1][2]) / s, (m.m[0][2] - m.m[2][0]) / s,
                     (m.m[1][0] - m.m[0][1]) / s, 0.25 * s);
        } else if (m.m[0][0] > m.m[1][1] && m.m[0][0] > m.m[2][2]) {
            Real s = std::sqrt(1.0 + m.m[0][0] - m.m[1][1] - m.m[2][2]) * 2.0;
            q = Quat(0.25 * s, (m.m[0][1] + m.m[1][0]) / s,
                     (m.m[0][2] + m.m[2][0]) / s, (m.m[2][1] - m.m[1][2]) / s);
        } else if (m.m[1][1] > m.m[2][2]) {
            Real s = std::sqrt(1.0 + m.m[1][1] - m.m[0][0] - m.m[2][2]) * 2.0;
            q = Quat((m.m[0][1] + m.m[1][0]) / s, 0.25 * s,
                     (m.m[1][2] + m.m[2][1]) / s, (m.m[0][2] - m.m[2][0]) / s);
        } else {
            Real s = std::sqrt(1.0 + m.m[2][2] - m.m[0][0] - m.m[1][1]) * 2.0;
            q = Quat((m.m[0][2] + m.m[2][0]) / s, (m.m[1][2] + m.m[2][1]) / s,
                     0.25 * s, (m.m[1][0] - m.m[0][1]) / s);
        }
        return q.normalized();
    }

    // Inverse of fromAxisAngle (for serialization). Identity yields the +Y
    // axis with angle 0 so the output is always a valid axis.
    void toAxisAngle(Vec3& axis, Real& radians) const {
        Quat q = normalized();
        Real s = std::sqrt(std::max(1.0 - q.w * q.w, 0.0));
        if (s < 1e-9) {
            axis = Vec3(0, 1, 0);
            radians = 0.0;
            return;
        }
        axis = Vec3(q.x / s, q.y / s, q.z / s);
        radians = 2.0 * std::acos(std::clamp(q.w, Real(-1.0), Real(1.0)));
    }

    // Euler radians applied X then Y then Z, matching the old Transform matrix
    // order (rotateZ * rotateY * rotateX), so existing poses round-trip.
    static Quat fromEuler(Real ex, Real ey, Real ez) {
        return fromAxisAngle(Vec3(0, 0, 1), ez) *
               fromAxisAngle(Vec3(0, 1, 0), ey) *
               fromAxisAngle(Vec3(1, 0, 0), ex);
    }
    static Quat fromEuler(const Vec3& e) { return fromEuler(e.x, e.y, e.z); }

    // Hamilton product: composing rotations (this applied after b on a vector).
    Quat operator*(const Quat& b) const {
        return Quat(
            w * b.x + x * b.w + y * b.z - z * b.y,
            w * b.y - x * b.z + y * b.w + z * b.x,
            w * b.z + x * b.y - y * b.x + z * b.w,
            w * b.w - x * b.x - y * b.y - z * b.z);
    }

    Real dot(const Quat& b) const { return x * b.x + y * b.y + z * b.z + w * b.w; }
    Real length() const { return std::sqrt(x * x + y * y + z * z + w * w); }

    Quat normalized() const {
        Real len = length();
        if (len > 0) return Quat(x / len, y / len, z / len, w / len);
        return identity();
    }

    Quat conjugate() const { return Quat(-x, -y, -z, w); }

    Quat inverse() const {
        Real lenSq = x * x + y * y + z * z + w * w;
        if (lenSq <= 0) return identity();
        return Quat(-x / lenSq, -y / lenSq, -z / lenSq, w / lenSq);
    }

    // Rotate a vector by this (assumed unit) quaternion.
    Vec3 rotate(const Vec3& v) const {
        Vec3 u(x, y, z);
        return u * (2.0 * dot3(u, v)) + v * (w * w - dot3(u, u)) +
               cross(u, v) * (2.0 * w);
    }

    Vec3 toEuler() const;
    Mat4 toMat4() const;

    // Shortest-arc spherical interpolation, robust as the inputs become parallel.
    static Quat slerp(const Quat& a, Quat b, Real t) {
        Real d = a.dot(b);
        if (d < 0) {                       // take the shorter path
            b = Quat(-b.x, -b.y, -b.z, -b.w);
            d = -d;
        }
        if (d > 0.9995) {                  // nearly identical: lerp + normalize
            return Quat(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t,
                        a.z + (b.z - a.z) * t, a.w + (b.w - a.w) * t).normalized();
        }
        Real theta0 = std::acos(d);
        Real theta = theta0 * t;
        Real sinTheta0 = std::sin(theta0);
        Real s1 = std::sin(theta) / sinTheta0;
        Real s0 = std::cos(theta) - d * s1;
        return Quat(a.x * s0 + b.x * s1, a.y * s0 + b.y * s1,
                    a.z * s0 + b.z * s1, a.w * s0 + b.w * s1);
    }

private:
    static Real dot3(const Vec3& a, const Vec3& b) { return engine::dot(a, b); }
};

inline Mat4 Quat::toMat4() const {
    Real xx = x * x, yy = y * y, zz = z * z;
    Real xy = x * y, xz = x * z, yz = y * z;
    Real wx = w * x, wy = w * y, wz = w * z;

    Mat4 m;  // identity; fill the rotation 3x3 (column-vector convention)
    m.m[0][0] = 1 - 2 * (yy + zz); m.m[0][1] = 2 * (xy - wz);     m.m[0][2] = 2 * (xz + wy);
    m.m[1][0] = 2 * (xy + wz);     m.m[1][1] = 1 - 2 * (xx + zz); m.m[1][2] = 2 * (yz - wx);
    m.m[2][0] = 2 * (xz - wy);     m.m[2][1] = 2 * (yz + wx);     m.m[2][2] = 1 - 2 * (xx + yy);
    return m;
}

inline Vec3 Quat::toEuler() const {
    Mat4 r = toMat4();
    Real ex = std::atan2(r.m[2][1], r.m[2][2]);
    Real ey = std::asin(std::clamp(-r.m[2][0], Real(-1), Real(1)));
    Real ez = std::atan2(r.m[1][0], r.m[0][0]);
    return Vec3(ex, ey, ez);
}

inline Mat4 Mat4::trs(const Vec3& translation, const Quat& rotation,
                      const Vec3& scale) {
    Mat4 m = rotation.toMat4();
    // Scale the rotated basis columns, then set the translation column.
    m.m[0][0] *= scale.x; m.m[1][0] *= scale.x; m.m[2][0] *= scale.x;
    m.m[0][1] *= scale.y; m.m[1][1] *= scale.y; m.m[2][1] *= scale.y;
    m.m[0][2] *= scale.z; m.m[1][2] *= scale.z; m.m[2][2] *= scale.z;
    m.m[0][3] = translation.x;
    m.m[1][3] = translation.y;
    m.m[2][3] = translation.z;
    return m;
}

// Minimal bounding volume for frustum culling and editor picking. Center is
// in model space; radius is the max distance from center to any vertex. The
// axis-aligned box (also model space) gives pickers a tight slab test — a
// ground plane's sphere swallows half the scene, its box doesn't.
struct BoundingSphere {
    Vec3 center;
    Real radius = 0;
    Vec3 boxMin;
    Vec3 boxMax;
};

// THE SPHERE ROUND A MESH UNDER AN INSTANCE TRANSFORM (ADR-0284, #117 item 31): the model-space centre carried
// AFFINE, with no perspective divide (an instance matrix's bottom row can carry DATA -- the grass clump's thinning
// rank, a signal's state -- and a divide put a clump's sphere 4-140 m away from it: #50, "If I look down at the
// grass it disappears"), and the radius grown by the largest column scale. The camera's instance cull
// (frustumCullInstances) and the Vulkan draw's bounds share it.
inline Vec3 instanceCentre(const Mat4& m, const Vec3& p) {
    return Vec3(m.m[0][0] * p.x + m.m[0][1] * p.y + m.m[0][2] * p.z + m.m[0][3],
                m.m[1][0] * p.x + m.m[1][1] * p.y + m.m[1][2] * p.z + m.m[1][3],
                m.m[2][0] * p.x + m.m[2][1] * p.y + m.m[2][2] * p.z + m.m[2][3]);
}
inline Real instanceScale(const Mat4& m) {
    Real s = 0;
    for (int col = 0; col < 3; ++col)
        s = std::max(s, std::sqrt(m.m[0][col] * m.m[0][col] + m.m[1][col] * m.m[1][col] + m.m[2][col] * m.m[2][col]));
    return s;
}

struct Frustum {
    Vec3 normals[6];
    Real distances[6];

    static Frustum fromViewProjection(const Mat4& vp);
    bool containsSphere(const Vec3& center, Real radius) const;
    // Axis-aligned box test (world space). Tighter than the bounding sphere for
    // large/flat meshes — a terrain chunk's sphere swallows the sky, its box
    // doesn't (ADR-0034 Phase 1). Conservative: returns true if the box is at
    // least partially inside.
    bool containsAABB(const Vec3& boxMin, const Vec3& boxMax) const;
};

// World-space AABB of a model-space box transformed by `m`: transform all eight
// corners and take their min/max. Correct for any affine transform (translation,
// rotation, scale), so it works for the cull path's per-object world bounds.
// AFFINE, no divide (instanceCentre): an instance matrix's bottom row may carry data (a lamp mask, a person's
// wetness, ADR-0616), and a divide by it moved the box.
inline void transformedAABB(const Mat4& m, const Vec3& boxMin, const Vec3& boxMax,
                            Vec3& outMin, Vec3& outMax) {
    bool first = true;
    for (int i = 0; i < 8; i++) {
        Vec3 corner((i & 1) ? boxMax.x : boxMin.x,
                    (i & 2) ? boxMax.y : boxMin.y,
                    (i & 4) ? boxMax.z : boxMin.z);
        Vec3 p = instanceCentre(m, corner);
        if (first) { outMin = outMax = p; first = false; }
        else {
            outMin = Vec3(std::min(outMin.x, p.x), std::min(outMin.y, p.y),
                          std::min(outMin.z, p.z));
            outMax = Vec3(std::max(outMax.x, p.x), std::max(outMax.y, p.y),
                          std::max(outMax.z, p.z));
        }
    }
}

inline Real degreesToRadians(Real degrees) {
    return degrees * PI / 180.0;
}

inline Real radiansToDegrees(Real radians) {
    return radians * 180.0 / PI;
}

// AN ANGLE IN DEGREES wrapped to [-180, 180] (#184): the turn from one heading to another, the short way.
inline Real wrapDegrees(Real a) {
    while (a > 180.0) a -= 360.0;
    while (a < -180.0) a += 360.0;
    return a;
}

// MOLLER-TRUMBORE, two-sided (#184): where the ray o + d t meets triangle abc -- `t` along d (d need not be unit); false
// when it misses or lies in its plane. `edge` widens the barycentric bounds (a hit on a shared edge, rounded outside
// both triangles by an ulp, still counts). The caller bounds t.
inline bool rayTriangle(const Vec3& o, const Vec3& d, const Vec3& a, const Vec3& b, const Vec3& c, Real& t, Real edge = 0) {
    const Vec3 e1 = b - a, e2 = c - a, p = cross(d, e2);
    const Real det = dot(e1, p);
    if (std::fabs(det) < 1e-12) return false;
    const Real inv = 1.0 / det;
    const Vec3 s = o - a;
    const Real u = dot(s, p) * inv;
    if (u < -edge || u > 1 + edge) return false;
    const Vec3 q = cross(s, e1);
    const Real v = dot(d, q) * inv;
    if (v < -edge || u + v > 1 + edge) return false;
    t = dot(e2, q) * inv;
    return true;
}

// AN ANGLE IN RADIANS wrapped to [-pi, pi] (#184): the turn from one bearing to another, the short way.
inline Real wrapRadians(Real a) {
    while (a > PI) a -= 2 * PI;
    while (a < -PI) a += 2 * PI;
    return a;
}

// BILINEAR on a grid of nx by ny samples (#184: written five times): `gx`, `gy` in grid cells, clamped inside the grid (a
// hair short of the last sample, so the cell beyond exists); `at(i, j)` one sample.
template <class At>
inline Real bilinearGrid(int nx, int ny, Real gx, Real gy, At at) {
    gx = std::clamp(gx, Real(0), nx - Real(1.001));
    gy = std::clamp(gy, Real(0), ny - Real(1.001));
    const int i = static_cast<int>(gx), j = static_cast<int>(gy);
    const Real u = gx - i, v = gy - j;
    return (at(i, j) * (1 - u) + at(i + 1, j) * u) * (1 - v) + (at(i, j + 1) * (1 - u) + at(i + 1, j + 1) * u) * v;
}

// SMOOTHSTEP (#184: it had been written ~25 times): 0 at or below e0, 1 at or above e1, and the S t*t*(3-2t) between.
// Equal edges divide by zero (as every copy did): ease where the edges differ.
inline Real smoothstep(Real e0, Real e1, Real x) {
    const Real t = std::clamp((x - e0) / (e1 - e0), Real(0), Real(1));
    return t * t * (3 - 2 * t);
}
// ...of a fraction already: 0 at 0, 1 at 1, clamped.
inline Real smoothstep01(Real t) {
    t = std::clamp(t, Real(0), Real(1));
    return t * t * (3 - 2 * t);
}

// A colour as picture files store it (sRGB, 0..1: small steps in the darks, big ones in the lights) as an amount of light.
inline Real srgbToLinear(Real c) {
    return c <= Real(0.04045) ? c / Real(12.92) : std::pow((c + Real(0.055)) / Real(1.055), Real(2.4));
}

inline double randomDouble() {
    thread_local ProcRng gen(std::random_device{}());
    thread_local ProcUniform<double> dist(0.0, 1.0);
    return dist(gen);
}

inline double randomDouble(double min, double max) {
    return min + (max - min) * randomDouble();
}

inline Vec3 randomInUnitSphere() {
    while (true) {
        Vec3 p(randomDouble(-1, 1), randomDouble(-1, 1), randomDouble(-1, 1));
        if (p.lengthSquared() < 1.0) return p;
    }
}

inline Vec3 randomHemisphere(const Vec3& normal) {
    Vec3 inSphere = randomInUnitSphere();
    if (dot(inSphere, normal) > 0.0)
        return normalize(inSphere);
    else
        return normalize(-inSphere);
}

inline Vec3 randomCosineHemisphere(const Vec3& normal) {
    Vec3 dir = normalize(randomInUnitSphere() + normal);
    return dir;
}

// Gribb-Hartmann frustum plane extraction from a view-projection matrix.
// Each plane's normal points inward; a point is inside when dot(n,p)+d >= 0.
inline Frustum Frustum::fromViewProjection(const Mat4& vp) {
    Frustum f;
    // Row accessors: vp.m[row][col] (row-major)
    auto extractPlane = [&](int index, Real r0, Real r1, Real r2, Real r3) {
        Real len = Vec3(r0, r1, r2).length();
        if (len > 0) {
            f.normals[index] = Vec3(r0, r1, r2) / len;
            f.distances[index] = r3 / len;
        }
    };
    // Left:   row3 + row0
    extractPlane(0,
        vp.m[3][0] + vp.m[0][0], vp.m[3][1] + vp.m[0][1],
        vp.m[3][2] + vp.m[0][2], vp.m[3][3] + vp.m[0][3]);
    // Right:  row3 - row0
    extractPlane(1,
        vp.m[3][0] - vp.m[0][0], vp.m[3][1] - vp.m[0][1],
        vp.m[3][2] - vp.m[0][2], vp.m[3][3] - vp.m[0][3]);
    // Bottom: row3 + row1
    extractPlane(2,
        vp.m[3][0] + vp.m[1][0], vp.m[3][1] + vp.m[1][1],
        vp.m[3][2] + vp.m[1][2], vp.m[3][3] + vp.m[1][3]);
    // Top:    row3 - row1
    extractPlane(3,
        vp.m[3][0] - vp.m[1][0], vp.m[3][1] - vp.m[1][1],
        vp.m[3][2] - vp.m[1][2], vp.m[3][3] - vp.m[1][3]);
    // Near:   row3 + row2
    extractPlane(4,
        vp.m[3][0] + vp.m[2][0], vp.m[3][1] + vp.m[2][1],
        vp.m[3][2] + vp.m[2][2], vp.m[3][3] + vp.m[2][3]);
    // Far:    row3 - row2
    extractPlane(5,
        vp.m[3][0] - vp.m[2][0], vp.m[3][1] - vp.m[2][1],
        vp.m[3][2] - vp.m[2][2], vp.m[3][3] - vp.m[2][3]);
    return f;
}

inline bool Frustum::containsSphere(const Vec3& center, Real radius) const {
    for (int i = 0; i < 6; i++) {
        Real dist = dot(normals[i], center) + distances[i];
        if (dist < -radius) return false;
    }
    return true;
}

inline bool Frustum::containsAABB(const Vec3& boxMin, const Vec3& boxMax) const {
    for (int i = 0; i < 6; i++) {
        const Vec3& n = normals[i];
        // p-vertex: the box corner farthest along this plane's normal. If even it
        // is behind the plane, the whole box is outside.
        Vec3 p(n.x >= 0 ? boxMax.x : boxMin.x,
               n.y >= 0 ? boxMax.y : boxMin.y,
               n.z >= 0 ? boxMax.z : boxMin.z);
        if (dot(n, p) + distances[i] < 0) return false;
    }
    return true;
}

}  // namespace engine

#endif
