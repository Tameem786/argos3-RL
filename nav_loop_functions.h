#ifndef NAV_LOOP_FUNCTIONS_H
#define NAV_LOOP_FUNCTIONS_H

#include <argos3/core/simulator/loop_functions.h>
#include <argos3/core/utility/math/rng.h>
#include <argos3/core/simulator/entity/embodied_entity.h>
#include <argos3/plugins/simulator/entities/led_equipped_entity.h>

using namespace argos;

class CNavLoopFunctions : public CLoopFunctions {
public:
    CNavLoopFunctions() : m_cGoalPosition(2.0f, 2.0f, 0.0f), m_fGoalRadius(0.3f) {}
    virtual ~CNavLoopFunctions() {}

    virtual void Init(TConfigurationNode& t_node) {
        try {
            GetNodeAttribute(t_node, "goal_position", m_cGoalPosition);
            GetNodeAttribute(t_node, "goal_radius", m_fGoalRadius);
        }
        catch(CARGoSException& ex) {
            THROW_ARGOSEXCEPTION_NESTED("Error initializing loop functions", ex);
        }
    }

    virtual void Reset() {
        CLoopFunctions::Reset();
    }

    virtual void Draw(const CDrawUtils& c_du) {
        CLoopFunctions::Draw(c_du);
        
        // Draw goal circle
        c_du.DrawCircle(m_cGoalPosition, m_fGoalRadius, CColor::GRAY);
    }

    virtual Real GetReward() {
        CSpace& cSpace = GetSpace();
        CEmbodiedEntity& cRobot = *cSpace.GetEmbodiedEntity("foot-bot_0");
        
        // Calculate distance to goal
        CVector3 cRobotPos = cRobot.GetOriginAnchor().Position;
        Real fDistance = (m_cGoalPosition - cRobotPos).Length();
        
        // Reward is negative of distance (closer to goal = higher reward)
        return -fDistance;
    }

private:
    CVector3 m_cGoalPosition;
    Real m_fGoalRadius;
};

ARGOS_REGISTER_LOOP_FUNCTIONS(CNavLoopFunctions, "nav_loop_functions");

#endif
