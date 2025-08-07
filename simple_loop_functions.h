#ifndef SIMPLE_LOOP_FUNCTIONS_H
#define SIMPLE_LOOP_FUNCTIONS_H

#include <argos3/core/simulator/loop_functions.h>
#include <argos3/core/utility/math/vector3.h>
#include "simple_rl_controller.h"

using namespace argos;

class CSimpleLoopFunctions : public CLoopFunctions {
public:
   CSimpleLoopFunctions();
   virtual ~CSimpleLoopFunctions() {}
   void Init(TConfigurationNode& t_tree) override;
   void Reset() override;
   void PreStep() override;

   float GetDistanceToTarget();
   argos::CVector3 GetRobotPosition();
   void SetRobotVelocities(float left, float right);
   float* GetProximityReadings();

private:
   CVector3 m_cTargetPos;
   CSimpleRLController* m_pcController;
   CCI_FootBotProximitySensor* m_pcProximity;
};

#endif