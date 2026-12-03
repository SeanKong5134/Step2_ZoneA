#include "area_state_machine.hpp"

AreaStateMachine::AreaStateMachine(double trigger_distance_mm)
    : trigger_distance_mm_(trigger_distance_mm)
{
}

AreaState AreaStateMachine::update(const Obstacle &obs, bool line_lost)
{
    switch (state_)
    {
        case AreaState::LineFollow:
            // 同一个障碍物只触发一次；离开视野后允许下一次触发
            if (!obs.found) obstacle_handled_ = false;

            if (obs.found && !obstacle_handled_ && obs.distance_mm <= trigger_distance_mm_)
            {
                avoid_dir_ = (obs.color == 2) ? -1 : +1; // 红左、黄右
                obstacle_handled_ = false;
                state_ = AreaState::AvoidObstacle;
            }
            else if (line_lost)
            {
                state_ = AreaState::LTurn;
            }
            break;

        case AreaState::AvoidObstacle:
        case AreaState::LTurn:
        case AreaState::Finished:
        default:
            break;
    }
    return state_;
}

void AreaStateMachine::finishAvoid()
{
    if (state_ != AreaState::AvoidObstacle) return;
    obstacle_handled_ = true;
    state_ = AreaState::LineFollow;
}

void AreaStateMachine::finishTurn()
{
    if (state_ != AreaState::LTurn) return;
    state_ = AreaState::Finished;
}

const char *AreaStateMachine::stateName() const
{
    switch (state_)
    {
        case AreaState::LineFollow: return "LINE_FOLLOW";
        case AreaState::AvoidObstacle: return "AVOID_OBSTACLE";
        case AreaState::LTurn: return "L_TURN";
        case AreaState::Finished: return "FINISHED";
        default: return "UNKNOWN";
    }
}
