//---------------------------------------------------------------------------
//
// Autonomous_05.h - Autonomous Routine #5 State Machine Class Definition
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 27-Mar-25    GMS     Initial Version.
//
//---------------------------------------------------------------------------

#pragma once

#include <frc/Timer.h>

#include "RobotIO.h"                   // Controlled hardware class definition

#include "Drivetrain.h"
#include "LimelightAlign.h"
#include "Elevator.h"
#include "Intake.h"

namespace auton05
{
   // *-------------------------------*
   // * State Machine Enumerated Type *
   // *-------------------------------*

   enum eState
   {
      STATE_START = 0,
      STATE_MOVE_01 = 1,
      STATE_ALIGN = 2,
      STATE_REMOVE_ALGAE = 3,
      STATE_DROP_AT_LEVEL_4 = 4,
      STATE_DONE = 5
   };

   // Operation Speed Percentage Setpoints.

   static constexpr double SETPOINT_MOVE_X_SPEED = 1.22;           // Move X Speed
   static constexpr double SETPOINT_MOVE_Y_SPEED = 0.05;           // Move X Speed

   // Timeout timer setpoints.

   static constexpr units::time::second_t AUTON_MOVE_TIME = 2.0_s;
   static constexpr units::time::second_t AUTON_ALIGN_TIME = 3.0_s;
   static constexpr units::time::second_t AUTON_ALGAE_REMOVE_TIME = 0.5_s;
}

class Autonomous_05
{
   public:

      // Constructor/Destructor.

      Autonomous_05();
      ~Autonomous_05()
         { }

      // Class Methods.

      void Initialize( RobotIO *p_pRobotIO );
      void UpdateStatus();
      void Execute();

   private:

      auton05::eState m_eState;        // Current auton state
      RobotIO *m_pRobotIO;             // Pointer to Robot I/O Class Instance

      // State Machine Object Instances.

      Drivetrain m_Drivetrain;
      Elevator m_Elevator;
      LimelightAlign m_LimelightAlign;
      Intake m_Intake;

      frc::Timer *m_pMoveTimer;
      frc::Timer *m_pAlignTimer;
      frc::Timer *m_pAlgaeTimer;
};