//---------------------------------------------------------------------------
//
// MainStateMachine.h - Main State Machine Class Definition
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 10-Jan-24  JJB       Initial Version.
//
//---------------------------------------------------------------------------

#ifndef MAIN_STATE_MACHINE_H_
#define MAIN_STATE_MACHINE_H_

#include <frc/XboxController.h>

#include "RobotIO.h"                   // Controlled hardware class definition

#include "DriveTrain4810.h"            // Drivetrain state machine class
                                       //    definition
#include "Arm.h"                       // Arm state machine class definition
#include "Intake.h"                    // Intake state machine class definition
#include "Shooter.h"                   // Shooter state machine class definition

#include "AutoShooter.h"               // Automatic Shooter state machine class definition


// *------------------------------------------------*
// * Top Level (Main) State Machine Enumerated Type *
// *------------------------------------------------*

namespace RobotMain
{
   enum eState
   {
      STATE_START = 0,
      STATE_IDLE = 1,
      STATE_ARM_LOWERING = 2,
      STATE_ARM_RAISING = 3,
      STATE_INTAKE_RUNNING_INBOUND = 4,
      STATE_INTAKE_RUNNING_OUTBOUND = 5,
      STATE_MANUAL_SHOOTING = 6,
      STATE_AUTO_SHOOTING = 7,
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
      void UpdateStatus();
      void Execute();

   private:

      RobotMain::eState m_eState;      // Current main state
      RobotIO *m_pRobotIO;             // Pointer to Robot I/O Class Instance

      // State Machine Object Instances.

      Drivetrain4810 m_DrivetrainStateMachine;
      Arm m_Arm;
      Intake m_Intake;
      Shooter m_Shooter;

      AutoShooter m_AutoShooter;
};

#endif // MAIN_STATE_MACHINE_H_
