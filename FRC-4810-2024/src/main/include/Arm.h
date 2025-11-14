//---------------------------------------------------------------------------
//
// Arm.h - Arm Class Definition.
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 06-Feb-24  JJB       Initial Version.
//
//---------------------------------------------------------------------------

#pragma once

#include <frc/Timer.h>

#include "RobotIO.h"                   // Controlled hardware class definition

namespace arm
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
      STATE_HOMING = 2,
      STATE_DEBOUNCE = 3,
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

   static constexpr units::time::second_t HOMING_TIMEOUT = 10.0_s;          // Maximum homing time
   static constexpr units::time::second_t DEBOUNCE_TIMEOUT = 0.200_s;       // Maximum debounce time
   static constexpr units::time::second_t MANUAL_RAISE_TIMEOUT = 10.0_s;    // Maximum manual raising time
   static constexpr units::time::second_t MANUAL_LOWER_TIMEOUT = 10.0_s;    // Maximum maunal lowering time

   // Operation Speed Percentage Setpoints.

   static constexpr double SETPOINT_STOP_SPEED = 0.0;                      // Stop
   static constexpr double SETPOINT_HOMING_SPEED = 0.55;                   // Homing
//-JJB - 28-Feb-24 - Raising these
//-JJB    static constexpr double SETPOINT_MANUAL_LOWER_SPEED = 0.20;             // Manual lower
//-JJB    static constexpr double SETPOINT_MANUAL_RAISE_SPEED = -0.35;            // Manual raise
   static constexpr double SETPOINT_MANUAL_LOWER_SPEED = 0.30;             // Manual lower
   static constexpr double SETPOINT_MANUAL_RAISE_SPEED = -0.45;            // Manual raise
}

class Arm
{
   public:

      // Constructor/Destructor.

      Arm();
      ~Arm()
         { }

      inline void Home()
         { m_eCommand = arm::COMMAND_HOME; }

      inline void ManualRaise()
         { m_eCommand = arm::COMMAND_MANUAL_RAISE; }

      inline void ManualLower()
         { m_eCommand = arm::COMMAND_MANUAL_LOWER; }

      inline void Stop()
         { m_eCommand = arm::COMMAND_STOP; }

      // Status Accessor Methods.

      inline bool IsIdle()
         { return( m_eState == arm::STATE_IDLE ); }

      inline bool IsHoming()
         { return( m_eState == arm::STATE_HOMING ); }

      inline bool IsRaising()
         { return( m_eState == arm::STATE_MANUAL_RAISING ); }

      inline bool IsLowering()
         { return( m_eState == arm::STATE_MANUAL_LOWERING ); }

      // Class Methods.

      void Initialize( RobotIO *p_pRobotIO );
      void UpdateStatus();
      void Execute();

   private:

      arm::eState m_eState;            // Current state
      RobotIO *m_pRobotIO;             // Pointer to Robot I/O Class Instance

      arm::eCommand m_eCommand;        // Command to perform

      frc::Timer *m_pHomingTimer;      // Homing timer
      frc::Timer *m_pDebounceTimer;    // Debounce timer
      frc::Timer *m_pTimeoutTimer;     // Timeout timer
};
