#pragma once
#include <cmath>
#include <algorithm>
#include <array>
namespace aether {
struct Vec3 {
    double x{}, y{}, z{};
    constexpr double operator[](int i) const {return i==0?x:i==1?y:z;}
    constexpr Vec3 operator+(Vec3 b) const {return {x+b.x,y+b.y,z+b.z};}
    constexpr Vec3 operator-(Vec3 b) const {return {x-b.x,y-b.y,z-b.z};}
    constexpr Vec3 operator-() const {return {-x,-y,-z};}
    constexpr Vec3 operator*(double s) const {return {x*s,y*s,z*s};}
    constexpr Vec3 operator/(double s) const {return *this*(1.0/s);}
    constexpr Vec3& operator+=(Vec3 b) {return *this=*this+b;}
    constexpr Vec3& operator-=(Vec3 b) {return *this=*this-b;}
};
constexpr double dot(Vec3 a, Vec3 b) {return a.x*b.x+a.y*b.y+a.z*b.z;}
constexpr Vec3 cross(Vec3 a,Vec3 b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
constexpr Vec3 hadamard(Vec3 a,Vec3 b){return {a.x*b.x,a.y*b.y,a.z*b.z};}
inline double length(Vec3 a) {return std::sqrt(dot(a,a));}
inline Vec3 unit(Vec3 v){double d=length(v);return d>1e-12?v/d:Vec3{};}
inline Vec3 abs(Vec3 v){return {std::abs(v.x),std::abs(v.y),std::abs(v.z)};}
inline bool finite(Vec3 a) {return std::isfinite(a.x)&&std::isfinite(a.y)&&std::isfinite(a.z);}
struct Quat {
    double w{1},x{},y{},z{};
    constexpr Quat operator*(Quat b) const {
        return {w*b.w-x*b.x-y*b.y-z*b.z,w*b.x+x*b.w+y*b.z-z*b.y,
                w*b.y-x*b.z+y*b.w+z*b.x,w*b.z+x*b.y-y*b.x+z*b.w};
    }
    constexpr Quat conjugate() const{return {w,-x,-y,-z};}
    double norm() const{return std::sqrt(w*w+x*x+y*y+z*z);}
    Quat normalized() const{double n=norm();return n>1e-12?Quat{w/n,x/n,y/n,z/n}:Quat{};}
    Vec3 rotate(Vec3 v) const{Vec3 q{x,y,z};Vec3 t=cross(q,v)*2;return v+t*w+cross(q,t);}
    static Quat axis_angle(Vec3 axis,double theta){axis=unit(axis);if(length(axis)==0)return {};double s=std::sin(theta/2);return {std::cos(theta/2),axis.x*s,axis.y*s,axis.z*s};}
};
inline bool finite(Quat q){return std::isfinite(q.w)&&std::isfinite(q.x)&&std::isfinite(q.y)&&std::isfinite(q.z);}
struct Aabb {Vec3 min,max;};
}
