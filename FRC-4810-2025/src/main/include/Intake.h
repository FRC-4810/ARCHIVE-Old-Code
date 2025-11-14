//---------------------------------------------------------------------------
//
// Intake.h - Algae Intake Class Definition.
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 16-Feb-25    JJB     Initial Version.
// 24-Mar-25    JJB     Revised for new Algae Arm.
//
//---------------------------------------------------------------------------

#pragma once

#include <frc/Timer.h>

#include "RobotIO.h"                   // Controlled hardware class definition

namespace intake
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
      STATE_MANUAL_RAISING = 4,
      STATE_MANUAL_LOWERING = 5,
      STATE_ERROR = 99
   };

   // *-------------------------*
   // * Command Enumerated Type *
   // *-------------------------*

   // The set of external commands that this class supports.

   enum eCommand
   {
      COMMAND_NONE = 0,
      COMMAND_HOME,
      COMMAND_MANUAL_RAISE,
      COMMAND_MANUAL_LOWER,
      COMMAND_STOP
   };

   // Operation Timeout Timer Setpoints.

   static constexpr units::time::second_t MANUAL_RAISE_TIMEOUT = 10.0_s;    // Maximum time to manual raise
   static constexpr units::time::second_t MANUAL_LOWER_TIMEOUT = 10.0_s;    // Maximum time to manual lower

   // Operation Speed Percentage Setpoints.

//-JJB - 25-Mar-25 - New Arm - Wrong direction
//-JJB    static constexpr double SETPOINT_RAISE_SPEED = 0.40;              // Raise Speed
//-JJB    static constexpr double SETPOINT_LOWER_SPEED = -0.20;             // Lower Speed
//-GMS - Too Slow, Can't remove lower level Algae
//-GMS   static constexpr double SETPOINT_RAISE_SPEED = -0.40;              // Raise Speed
   static constexpr double SETPOINT_RAISE_SPEED = -0.50;              // Raise Speed
   static constexpr double SETPOINT_LOWER_SPEED = 0.20;             // Lower Speed
}

class Intake
{
   public:

      // Constructor/Destructor.

      Intake();
      ~Intake()
         { }

      // Accessor Methods.

      inline void ManualRaise()
         { m_eCommand = intake::COMMAND_MANUAL_RAISE; }

      inline void ManualLower()
         { m_eCommand = intake::COMMAND_MANUAL_LOWER; }

      inline void Stop()
         { m_eCommand = intake::COMMAND_STOP; }

      // Status Accessor Methods.

      inline bool IsIdle()
         { return( m_eState == intake::STATE_IDLE ); }

      inline bool IsRaising()
         { return( m_eState == intake::STATE_MANUAL_RAISING ); }

      inline bool IsLowering()
         { return( m_eState == intake::STATE_MANUAL_LOWERING ); }

      // Class Methods.

      void Initialize( RobotIO *p_pRobotIO );
      void UpdateStatus();
      void Execute();

   private:

      intake::eState m_eState;         // Current state
      RobotIO *m_pRobotIO;             // Pointer to Robot I/O Class Instance

      intake::eCommand m_eCommand;     // Command to perform

      frc::Timer *m_pTimeoutTimer;     // Timeout timer
};
