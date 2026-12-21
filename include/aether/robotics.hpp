#pragma once
#include "aether/world.hpp"
#include <vector>
#include <optional>
namespace aether::robotics {
struct ArmAngles {double yaw{},shoulder{},elbow{};};
struct ArmPose {Vec3 base,elbow,tip;};
struct IkResult {ArmAngles angles;bool reachable;};
class Arm {
public:
    Arm(Vec3 base={0,1.3,0},double first=2.6,double second=2.2);
    ArmPose forward(ArmAngles angles) const;
    IkResult inverse(Vec3 target) const;
    void track(Vec3 target,double dt,double max_rate=2);
    ArmPose pose()const{return forward(angles_);}
    ArmAngles angles()const{return angles_;}
private:
    Vec3 base_;double first_,second_;ArmAngles angles_{};
};
struct DrivePose {Vec3 position{};double heading{};};
struct ScanRay {Vec3 end;double range;bool hit;};
class DifferentialDrive {
public:
    DrivePose pose{};
    double wheel_base{.7};
    void step(double left,double right,double dt);
    std::vector<ScanRay> scan(const World& world,std::size_t count=72,double range=6,double height=.65)const;
};
struct Cell {int x{},z{};bool operator==(const Cell&)const=default;};
class Grid {
public:
    Grid(int width,int depth,double resolution,Vec3 origin);
    std::optional<Cell> locate(Vec3 world)const;
    Vec3 center(Cell c)const;
    bool free(Cell c)const;
    void block(Cell c);
    void add_obstacles(const World& world,double inflation);
    std::vector<Vec3> plan(Vec3 start,Vec3 goal)const;
    int width()const{return width_;}int depth()const{return depth_;}
    double resolution()const{return resolution_;}
private:
    int width_,depth_;double resolution_;Vec3 origin_;std::vector<unsigned char> blocked_;
    int index(Cell c)const{return c.z*width_+c.x;}
};
class Navigator {
public:
    DifferentialDrive drive;
    bool set_goal(const Grid& grid,Vec3 goal);
    void update(const Grid& grid,double dt);
    const std::vector<Vec3>& path()const{return path_;}
    std::size_t waypoint()const{return waypoint_;}
    bool arrived()const{return !path_.empty()&&waypoint_>=path_.size();}
    bool blocked()const{return blocked_;}
private:
    std::vector<Vec3> path_;std::size_t waypoint_{};bool blocked_{};
};
}
