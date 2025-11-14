//---------------------------------------------------------------------------
//
// Autonomous_01.h - Autonomous Routine #1 State Machine Class Definition
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 25-Feb-24  JJB       Initial Version.
//
//---------------------------------------------------------------------------

#pragma once

#include <frc/Timer.h>

#include "RobotIO.h"                   // Controlled hardware class definition

#include "DriveTrain4810.h"            // Drivetrain state machine class definition
#include "Arm.h"                       // Arm state machine class definition
#include "AutoShooter.h"               // Automatic Shooter state machine class definition

namespace auton01
{
   static constexpr double SETPOINT_FIRST_MOVE_SPEED = 0.4;
                                       // First Move speed percentage
                                       //    setpoint

   // Timeout timer setpoints.

   static constexpr units::time::second_t AUTON_MOVE_TIMEOUT = 5.5_s;

   // *-------------------------------*
   // * State Machine Enumerated Type *
   // *-------------------------------*

   enum eState
   {
      STATE_START = 0,
      STATE_HOMING,
      STATE_FIRST_SHOT,
      STATE_MOVE_01,
      STATE_DONE
   };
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

      Drivetrain4810 m_DrivetrainStateMachine;
      AutoShooter m_AutoShooter;
      Arm m_Arm;

      frc::Timer *m_pMoveTimer;        // Homing timer
};
