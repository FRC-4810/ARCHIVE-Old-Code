//---------------------------------------------------------------------------
//
// Autonomous4810.h
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 26-Feb-22  SAN       Added file header with revision log.
//                      Eliminated unused solenoid support.
//                      Removed RackandPin and associated hardware.
//
//---------------------------------------------------------------------------
#pragma once

#include <frc/Timer.h>

#include "RobotIO.h"                   // Controlled hardware class definition

#include "DriveTrain4810.h"            // Drivetrain state machine class definition
#include "Shooter4810.h"               // Shooter state machine class definition

namespace Auton
{
   // *-------------------------------*
   // * State Machine Enumerated Type *
   // *-------------------------------*

   enum eState
   {
      STATE_START = 0,
      STATE_START_MOVE = 1,
      STATE_MOVING = 2,
      STATE_START_SHOOTING = 3,
      STATE_SHOOTING = 4,
      STATE_START_MOVE_2 = 5,
      STATE_MOVING_2 = 6,
      STATE_DONE = 7
   };
}

#define FIRST_MOVE_MOTOR_SPEED  ( 0.4 )

// Timeout timer setpoints.

#define AUTON_MOVE_TIMEOUT        3.5       // Maximum autonomous move operation timeout
#define AUTON_SHOOT_TIMEOUT       5.0       // Maximum autonomous shoot operation timeout
#define AUTON_MOVE_2_TIMEOUT      1.0       // Maximum autonomous move operation timeout

class Autonomous
{
   public:

      // Constructor/Destructor.

      Autonomous();
      ~Autonomous()
         { }

      // Class Methods.

      void Initialize( RobotIO *p_pRobotIO );
      void Execute();

   private:

      Auton::eState m_eState;          // Current state
      RobotIO *m_pRobotIO;             // Pointer to Robot I/O Class Instance

      // State Machine Object Instances.

      Drivetrain4810 m_DrivetrainStateMachine;
      Shooter4810 m_ShooterStateMachine;

      frc::Timer m_MoveTimer;          // Move timeout timer
      frc::Timer m_Move2Timer;         // Move 2 timeout timer
};
