//---------------------------------------------------------------------------
//
// MainStateMachine.h - Main State Machine Class Definition
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 10-Jan-24    JJB     Initial Version.
// 03-Mar-24    GMS     Added Homing State
//
//---------------------------------------------------------------------------

#ifndef MAIN_STATE_MACHINE_H_
#define MAIN_STATE_MACHINE_H_

#include <frc/XboxController.h>

#include "RobotIO.h"                   // Controlled hardware class definition

#include "Drivetrain.h"                // Drivetrain state machine class
                                       //    definition

#include "Elevator.h"                  // Elevator state machine class
                                       //    definition
#include "Intake.h"                    // Algae intake state machine class
                                       //    definition
#include "Climb.h"                     // Climb state machine class
                                       //    definition
#include "LimelightAlign.h"

// *------------------------------------------------*
// * Top Level (Main) State Machine Enumerated Type *
// *------------------------------------------------*

namespace RobotMain
{
   enum eState
   {
      STATE_START = 0,
      STATE_IDLE = 1,
      STATE_MANUAL_ELEVATOR_RAISING = 2,
      STATE_MANUAL_ELEVATOR_LOWERING = 3,
      STATE_MANUAL_ELEVATOR_RELEASING = 4,
      STATE_MANUAL_INTAKE_RAISING = 5,
      STATE_MANUAL_INTAKE_LOWERING = 6,
      STATE_ELEVATOR_HOMING = 7,
      STATE_ELEVATOR_AUTO_DROPPING_AT_LEVEL = 8,
      STATE_MANUAL_CLIMB_RAISING = 9,
      STATE_MANUAL_CLIMB_LOWERING = 10,
      STATE_ERROR = 99
   };

   // Different states for the drivetrain. Independent to avoid locking
   // driver out of drive controls.  Normal state is regular, states 1
   // & 2 are for reef, states 3 & 4 are for source stations.

   enum eDriveState  
   {
      STATE_NORMAL = 0,
      STATE_LIMELIGHT_ALIGN_LEFT = 1,
      STATE_LIMELIGHT_ALIGN_RIGHT = 2,
      STATE_LIMELIGHT_ALIGN_LOADING_LEFT = 3,
      STATE_LIMELIGHT_ALIGN_LOADING_RIGHT = 4
   };

   // Joystick Threshold Values. Defines the value at which the forward
   // push of the joystick triggers an event when a joystick is being
   // used as a button trigger 

   static constexpr double SETPOINT_RIGHT_JOYSTICK_FORWARD_UPPER_THRESHOLD = -0.8;
   static constexpr double SETPOINT_RIGHT_JOYSTICK_FORWARD_LOWER_THRESHOLD = -0.4;
   static constexpr double SETPOINT_RIGHT_JOYSTICK_BACKWARD_LOWER_THRESHOLD = 0.4;
   static constexpr double SETPOINT_RIGHT_JOYSTICK_BACKWARD_UPPER_THRESHOLD = 0.8;

   static constexpr double SETPOINT_LEFT_JOYSTICK_FORWARD_UPPER_THRESHOLD = -0.8;
   static constexpr double SETPOINT_LEFT_JOYSTICK_FORWARD_LOWER_THRESHOLD = -0.4;
   static constexpr double SETPOINT_LEFT_JOYSTICK_BACKWARD_LOWER_THRESHOLD = 0.4;
   static constexpr double SETPOINT_LEFT_JOYSTICK_BACKWARD_UPPER_THRESHOLD = 0.8;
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
      RobotMain::eDriveState m_eDriveState;      // Current Drive state

      // State Machine Object Instances.
      Drivetrain m_Drivetrain;

      Elevator m_Elevator;
      Intake m_Intake;
      Climb m_Climb;
      LimelightAlign m_LimelightAlign;
};

#endif // MAIN_STATE_MACHINE_H_
