//---------------------------------------------------------------------------
//
// Autonomous_01.h - Autonomous Routine #1 State Machine Class Definition
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 28-Feb-26    JJB     Initial Version.
//
//---------------------------------------------------------------------------

#pragma once

#include <frc/Timer.h>

#include "RobotIO.h"                   // Controlled hardware class definition

#include "Drivetrain.h"

namespace auton01
{
   // *-------------------------------*
   // * State Machine Enumerated Type *
   // *-------------------------------*

   enum eState
   {
      STATE_START = 0,
      STATE_MOVE_01 = 1,
      STATE_DONE = 2
   };

   // Operation Speed Percentage Setpoints.

   static constexpr double SETPOINT_MOVE_SPEED = 0.4;           // Move Speed

   // Timeout timer setpoints.

   static constexpr units::time::second_t AUTON_MOVE_TIME = 1.5_s;
}

class Autonomous_01
{
   public:

      // Constructor/Destructor.

      Autonomous_01();
      ~Autonomous_01()
         { }

      // Class Methods.

      void Initialize( RobotIO *p_pRobotIO );
      void UpdateStatus();
      void Execute();

   private:

      auton01::eState m_eState;        // Current auton state
      RobotIO *m_pRobotIO;             // Pointer to Robot I/O Class Instance

      // State Machine Object Instances.

      Drivetrain m_Drivetrain;

      frc::Timer *m_pMoveTimer;
};
