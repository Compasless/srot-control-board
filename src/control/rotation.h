#pragma once

#include <cmath>

namespace rotation {
struct Vector {
    float x = 0, y = 0, z = 0;
    Vector() = default;
    Vector(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
    Vector operator+(Vector b) const { return {x+b.x, y+b.y, z+b.z}; }
    Vector operator-(Vector b) const { return {x-b.x, y-b.y, z-b.z}; }
    Vector operator*(float s) const { return {x*s, y*s, z*s}; }
    float dot(Vector b) const { return x*b.x + y*b.y + z*b.z; }
    float norm() const { return std::sqrt(dot(*this)); }
    Vector cross(Vector b) const { return {y*b.z-z*b.y, z*b.x-x*b.z, x*b.y-y*b.x}; }
};

// Unit quaternion rotates body vectors into the local reference frame.
struct Quaternion {
    float w = 1;
    Vector v;
    Quaternion() = default;
    Quaternion(float w_, Vector v_) : w(w_), v(v_) {}
    Quaternion inverse() const { return {w, v*(-1)}; }
    Quaternion operator*(Quaternion b) const {
        return {w*b.w-v.dot(b.v), b.v*w+v*b.w+v.cross(b.v)};
    }
    Quaternion normalized() const {
        const float n = std::sqrt(w*w+v.dot(v));
        return {w/n, v*(1/n)};
    }
    Vector rotate(Vector x) const {
        const Vector t = v.cross(x)*2;
        return x+t*w+v.cross(t);
    }
    static Quaternion fromVector(Vector angle) {
        const float n = angle.norm(), h = n*.5f;
        return {std::cos(h), angle*(n > 1e-6f ? std::sin(h)/n : .5f)};
    }
    static Quaternion fromEuler(float r, float p, float y) {
        return fromVector({0,0,y}) * fromVector({0,p,0}) * fromVector({r,0,0});
    }
    Vector euler() const {
        const float s = 2*(w*v.y-v.z*v.x);
        return {std::atan2(2*(w*v.x+v.y*v.z), 1-2*(v.x*v.x+v.y*v.y)),
                std::asin(s > 1 ? 1 : s < -1 ? -1 : s),
                std::atan2(2*(w*v.z+v.x*v.y), 1-2*(v.y*v.y+v.z*v.z))};
    }
    Vector shortestVector() const {
        const float sign = w < 0 || (w == 0 && (v.x < 0 ||
            (v.x == 0 && (v.y < 0 || (v.y == 0 && v.z < 0))))) ? -1 : 1;
        const float n = v.norm();
        return v * (n > 1e-6f ? sign*2*std::atan2(n,std::fabs(w))/n : sign*2);
    }
};

inline float moveToward(float value, float target, float limit) {
    const float diff = target-value;
    return value + (diff > limit ? limit : diff < -limit ? -limit : diff);
}

// Shortest rotation taking one unit direction to the other.
inline Vector directionError(Vector from, Vector to) {
    const Vector axis = from.cross(to);
    const float n = axis.norm(), dot = from.dot(to);
    if (n > 1e-6f) return axis*(std::atan2(n,dot)/n);
    if (dot >= 0) return {};
    const Vector reference = std::fabs(to.x) < .8f ? Vector{1,0,0} : Vector{0,1,0};
    const Vector orthogonal = reference.cross(to);
    return orthogonal*(3.14159265359f/orthogonal.norm());
}

// Tilt error expressed in the current body. World yaw cancels from both down vectors.
inline Vector tiltError(Quaternion attitude, Quaternion target) {
    const Vector down{0,0,1};
    return directionError(target.inverse().rotate(down), attitude.inverse().rotate(down));
}
} // namespace rotation
