#include "simple_loop_functions.h"
#include <argos3/core/simulator/simulator.h>
#include <argos3/plugins/robots/foot-bot/simulator/footbot_entity.h>
#include </home/tameem/Tameem-Work/argos3-RL/simple_rl_controller.h>
#include <argos3/core/utility/configuration/argos_configuration.h>

CSimpleLoopFunctions::CSimpleLoopFunctions() :
   m_pcController(nullptr),
   m_pcProximity(nullptr) {}

void CSimpleLoopFunctions::Init(argos::TConfigurationNode& t_tree) {
   m_cTargetPos = argos::CVector3(1.0, 1.0, 0.5); // Target position
   CSpace::TMapPerType& footbots = GetSpace().GetEntitiesByType("foot-bot");
   CSpace::TMapPerType::iterator it;
   for(it = footbots.begin(); it != footbots.end(); it++) {
      CFootBotEntity& footBot = *any_cast<CFootBotEntity*>(it->second);
      CForagingNNController& c = (CForagingNNController&)(footBot.GetControllableEntity().GetController());
      c.SetLoopFunctions(this);
   }
   m_pcController = &dynamic_cast<CSimpleRLController&>(footbot.GetControllableEntity().GetController());
   m_pcProximity = footbot.GetSensor<argos::CCI_FootBotProximitySensor>("footbot_proximity");
}

void CSimpleLoopFunctions::Reset() {
   auto& footbot = GetSpace().GetEntitiesByType("foot-bot");
   argos::CFootBotEntity& cFootBot = *any_cast<argos::CFootBotEntity*>(footbot.begin());
   footbot.GetEmbodiedEntity().MoveTo(argos::CVector3(0,0,0), argos::CQuaternion());
}

void CSimpleLoopFunctions::PreStep() {
   // Called before each simulation step
}

float CSimpleLoopFunctions::GetDistanceToTarget() {
   argos::CVector3 robotPos = GetRobotPosition();
   return (robotPos - m_cTargetPos).Length();
}

argos::CVector3 CSimpleLoopFunctions::GetRobotPosition() {
   auto& footbot = GetSpace().GetEntity<argos::CFootBotEntity>("footbot");
   return footbot.GetEmbodiedEntity().GetOriginAnchor().Position;
}

void CSimpleLoopFunctions::SetRobotVelocities(float left, float right) {
   m_pcController->SetVelocities(left, right);
}

float* CSimpleLoopFunctions::GetProximityReadings() {
   const argos::CCI_FootBotProximitySensor::TReadings& readings = m_pcProximity->GetReadings();
   static float proximity[24]; // Foot-bot has 24 proximity sensors
   for(size_t i = 0; i < 24; ++i) {
      proximity[i] = readings[i].Value;
   }
   return proximity;
}

REGISTER_LOOP_FUNCTIONS(CSimpleLoopFunctions, "simple_loop_functions")