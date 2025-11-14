//---------------------------------------------------------------------------
//
// MainStateMachine.h - Main State Machine Class Definition
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 16-Feb-22  JJB       Class created.
//
//---------------------------------------------------------------------------

#ifndef MAIN_STATE_MACHINE_H_
#define MAIN_STATE_MACHINE_H_

#include <frc/XboxController.h>

#include "RobotIO.h"                   // Controlled hardware class definition

#include "DriveTrain4810.h"            // Drivetrain state machine class definition
#include "Intake4810.h"                // Intake state machine class definition
#include "Magazine4810.h"              // Magazine state machine class definition
#include "Shooter4810.h"               // Shooter state machine class definition
#include "Climb4810.h"                 // Climb state machine class definition

// *------------------------------------------------*
// * Top Level (Main) State Machine Enumerated Type *
// *------------------------------------------------*

namespace RobotMain
{
   enum eState
   {
      STATE_START = 0,
      STATE_IDLE = 1,
      STATE_INTAKE_ON = 2,
      STATE_MAGAZINE_ON = 3,
      STATE_SHOOTING = 4,
      STATE_CLIMB_ON = 5,
      STATE_CLIMB_CYCLE_ON = 6,
      STATE_ERROR = 99
   };
}

class MainStateMachine
{
   public:

      // Constructor/Destructor.

      MainStateMachine();
      ~MainStateMachine()
         { }

      // Class Methods.

      void Initialize( RobotIO *p_pRobotIO );
      void Execute();

   private:
      bool isTurbo;

      RobotMain::eState m_eState;      // Current main state
      RobotIO *m_pRobotIO;             // Pointer to Robot I/O Class Instance

      // State Machine Object Instances.

      Drivetrain4810 m_DrivetrainStateMachine;
      Intake4810 m_IntakeStateMachine;
      Magazine4810 m_MagazineStateMachine;
      Shooter4810 m_ShooterStateMachine;
      Climb4810 m_ClimbStateMachine;
};

#endif // MAIN_STATE_MACHINE_H_
