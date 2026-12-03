// =============================================================================
// A 区任务状态机：循迹 / 避障 / A→B L 型转弯。
//
// 状态转移：
//   LineFollow --看到近距离障碍物--> AvoidObstacle
//   AvoidObstacle --完成绕行--> LineFollow
//   LineFollow --丢线/到达 A 区终点--> LTurn
//   LTurn --完成 90° 转弯--> Finished
// =============================================================================
#pragma once

#include "obstacle.hpp"

// A 区状态。
enum class AreaState
{
    LineFollow,     // 8 路寻迹
    AvoidObstacle,  // 红/黄避障
    LTurn,          // A 区到 B 区 L 型 90° 转角
    Finished        // 已进入 B 区
};

class AreaStateMachine
{
public:
    // trigger_distance_mm：障碍物进入该距离内才触发避障。
    explicit AreaStateMachine(double trigger_distance_mm = 1500.0);

    // 输入当前障碍物和是否丢线，返回当前状态。
    // 只在 LineFollow 状态做自动转移；Avoid/LTurn 由动作完成后调用 finish*。
    AreaState update(const Obstacle &obs, bool line_lost);

    // 避障动作完成，回到循迹。
    void finishAvoid();

    // L 型转弯完成，进入 B 区。
    void finishTurn();

    AreaState state() const { return state_; }

    // 状态名，用于日志。
    const char *stateName() const;

    // 避障方向：+1 左绕（红），-1 右绕（黄）。
    int avoidDirection() const { return avoid_dir_; }

    // L 型转角方向：+1 左转 90°。
    int turnDirection() const { return turn_dir_; }

private:
    AreaState state_ = AreaState::LineFollow;
    double trigger_distance_mm_;
    int avoid_dir_ = 0;
    int turn_dir_ = +1; // A→B 采用左转 90°
    bool obstacle_handled_ = false;
};
