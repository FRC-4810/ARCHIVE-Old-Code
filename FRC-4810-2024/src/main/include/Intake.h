//---------------------------------------------------------------------------
//
// Intake.h - Intake Class Definition.
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 09-Feb-24  JJB       Initial Version.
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
      STATE_RUNNING_INBOUND = 2,
      STATE_RUNNING_OUTBOUND = 3,
      STATE_ERROR = 99
   };

   // *-------------------------*
   // * Command Enumerated Type *
   // *-------------------------*

   // The set of external commands that this class supports.

   enum eCommand
   {
      COMMAND_NONE = 0,
      COMMAND_RUN_INBOUND,
      COMMAND_RUN_OUTBOUND,
      COMMAND_STOP
   };

   // Operation Timeout Timer Setpoints.

   static constexpr units::time::second_t RUN_INBOUND_TIMEOUT = 10.0_s;    // Maximum run inbound time
   static constexpr units::time::second_t RUN_OUTBOUND_TIMEOUT = 10.0_s;   // Maximum run outbound time

   // Operation Speed Percentage Setpoints.

   static constexpr double SETPOINT_STOP_SPEED = 0.0;                      // Stop
//-JJB - 12-Feb-24 - Starting Values
//-JJB - 12-Feb-24 - Too Fast - Overshoots the internal PE
//-GMS - 2-March-24 - Too slow - Not able to index
//-JJB    static constexpr double SETPOINT_RUN_IN_SPEED = -0.65;                  // Run In Speed
//-GMS   static constexpr double SETPOINT_RUN_IN_SPEED = -0.50;                  // Run In Speed
//-GMS   static constexpr double SETPOINT_RUN_OUT_SPEED = 0.50;                  // Run Out Speed
   static constexpr double SETPOINT_RUN_IN_SPEED = -0.55;                  // Run In Speed
   static constexpr double SETPOINT_RUN_OUT_SPEED = 0.55;                  // Run Out Speed

}

class Intake
{
   public:

      // Constructor/Destructor.

      Intake();
      ~Intake()
         { }

      inline void RunInbound()
         { m_eCommand = intake::COMMAND_RUN_INBOUND; }

      inline void RunOutbound()
         { m_eCommand = intake::COMMAND_RUN_OUTBOUND; }

      inline void Stop()
         { m_eCommand = intake::COMMAND_STOP; }

      // Status Accessor Methods.

      inline bool IsIdle()
         { return( m_eState == intake::STATE_IDLE ); }

      inline bool IsRunningInbound()
         { return( m_eState == intake::STATE_RUNNING_INBOUND ); }

      inline bool IsRunningOutbound()
         { return( m_eState == intake::STATE_RUNNING_OUTBOUND ); }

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
