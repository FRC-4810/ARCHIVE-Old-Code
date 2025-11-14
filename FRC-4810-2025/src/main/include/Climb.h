//---------------------------------------------------------------------------
//
// Climb.h - Robot Climb Class Definition.
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 26-Feb-25    JJB     Initial Version.
//
//---------------------------------------------------------------------------

#pragma once

#include <frc/Timer.h>

#include "RobotIO.h"                   // Controlled hardware class definition

namespace climb
{
   // *-------------------------------*
   // * State Machine Enumerated Type *
   // *-------------------------------*

   // The set of internal states in the state machine implemented by this
   // class.

   enum eState
   {
      STATE_START = 0,
      STATE_IDLE = 1,
      STATE_MANUAL_RAISING = 2,
      STATE_MANUAL_LOWERING = 3,
      STATE_ERROR = 99
   };

   // *-------------------------*
   // * Command Enumerated Type *
   // *-------------------------*

   // The set of external commands that this class supports.

   enum eCommand
   {
      COMMAND_NONE = 0,
      COMMAND_MANUAL_RAISE,
      COMMAND_MANUAL_LOWER,
      COMMAND_STOP
   };

   // Operation Timeout Timer Setpoints.

   static constexpr units::time::second_t MANUAL_RAISE_TIMEOUT = 15.0_s;    // Maximum time to manual raise
   static constexpr units::time::second_t MANUAL_LOWER_TIMEOUT = 15.0_s;    // Maximum time to manual lower

   // Operation Speed Percentage Setpoints.

   static constexpr double SETPOINT_RAISE_SPEED = -0.50;              // Raise Speed
   static constexpr double SETPOINT_LOWER_SPEED = 0.50;             // Lower Speed
}

class Climb
{
   public:

      // Constructor/Destructor.

      Climb();
      ~Climb()
         { }

      // Accessor Methods.

      inline void ManualRaise()
         { m_eCommand = climb::COMMAND_MANUAL_RAISE; }

      inline void ManualLower()
         { m_eCommand = climb::COMMAND_MANUAL_LOWER; }

      inline void Stop()
         { m_eCommand = climb::COMMAND_STOP; }

      // Status Accessor Methods.

      inline bool IsIdle()
         { return( m_eState == climb::STATE_IDLE ); }

      inline bool IsRaising()
         { return( m_eState == climb::STATE_MANUAL_RAISING ); }

      inline bool IsLowering()
         { return( m_eState == climb::STATE_MANUAL_LOWERING ); }

      // Class Methods.

      void Initialize( RobotIO *p_pRobotIO );
      void UpdateStatus();
      void Execute();

   private:

      climb::eState m_eState;          // Current state
      RobotIO *m_pRobotIO;             // Pointer to Robot I/O Class Instance

      climb::eCommand m_eCommand;      // Command to perform

      frc::Timer *m_pTimeoutTimer;     // Timeout timer

      configs::MotorOutputConfigs m_motorConfigs;
                                       // Climb Motor configs. Used for
                                       // new method of brake/coast toggle
};
