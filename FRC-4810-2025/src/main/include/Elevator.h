//---------------------------------------------------------------------------
//
// Elevator.h - Elevator Class Definition.
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 11-Feb-25    JJB     Initial Version.
//
//---------------------------------------------------------------------------

#pragma once

#include <frc/Timer.h>

#include "RobotIO.h"                   // Controlled hardware class definition

namespace elevator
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
      STATE_MANUAL_RELEASING = 6,
      STATE_AUTO_MOVING_TO_DROP_LEVEL = 7,
      STATE_AUTO_DROP_DELAY = 8,
      STATE_AUTO_RELEASING = 9,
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
      COMMAND_MANUAL_RELEASE,
      COMMAND_AUTO_DROP_AT_LEVEL_2,
      COMMAND_AUTO_DROP_AT_LEVEL_3,
      COMMAND_AUTO_DROP_AT_LEVEL_4,
      COMMAND_STOP
   };

   enum eLevel
   {
      LEVEL_2 = 2,
      LEVEL_3 = 3,
      LEVEL_4 = 4
   };

   // Operation Timeout Timer Setpoints.

   static constexpr units::time::second_t HOME_TIMEOUT = 5.0_s;             // Maximum time to home
   static constexpr units::time::second_t DEBOUNCE_TIMEOUT = 1.0_s;         // Maximum debounce time
   static constexpr units::time::second_t MANUAL_RAISE_TIMEOUT = 10.0_s;    // Maximum time to manual raise
   static constexpr units::time::second_t MANUAL_LOWER_TIMEOUT = 10.0_s;    // Maximum time to manual lower
   static constexpr units::time::second_t RELEASE_TIMEOUT = 10.0_s;         // Maximum chute release time
   static constexpr units::time::second_t LEVEL_2_MOVE_TIMEOUT = 4.0_s;     // Maximum time to move to level 2
   static constexpr units::time::second_t LEVEL_3_MOVE_TIMEOUT = 6.0_s;     // Maximum time to move to level 3
   static constexpr units::time::second_t LEVEL_4_MOVE_TIMEOUT = 6.0_s;     // Maximum time to move to level 4
   static constexpr units::time::second_t AUTO_DROP_DELAY_TIMEOUT = 0.2_s;  // Maximum time to wait before dropping

   static constexpr units::time::second_t AUTO_DROP_RELEASE_TIMEOUT = 1.0_s; // Maximum auto chute release (drop) time

   // Operation Speed Percentage Setpoints.
   // Note: Negative values turn clockwise when looking at shaft with motor behind.

   static constexpr double SETPOINT_RAISE_SPEED = 0.20;                    // Raise Speed
   static constexpr double SETPOINT_LOWER_SPEED = -0.40;                   // Lower Speed

   static constexpr double SETPOINT_CHUTE_RELEASE_SPEED = 0.30;            // Release Speed
   static constexpr double SETPOINT_HOME_SPEED = -0.20;                    // Home Speed

   static constexpr double SETPOINT_RAISE_TO_LEVEL_2_SPEED = 0.20;
   static constexpr double SETPOINT_RAISE_TO_LEVEL_3_SPEED = 0.40;
   static constexpr double SETPOINT_RAISE_TO_LEVEL_4_SPEED = 0.40;

   // Drop Operation Position Setpoints (From home position).

   // These release setpoints are based on the raise speeds specified
   // above.  If those speeds should change, the drop points will
   // likely need to change as well.

//-JJB - 20-Mar-25 - Just a little high. dropping it a bit.
//-JJB    static constexpr double SETPOINT_LEVEL_2_RELEASE_POSITION = 34000;
   static constexpr double SETPOINT_LEVEL_2_RELEASE_POSITION = 33700;
   static constexpr double SETPOINT_LEVEL_3_RELEASE_POSITION = 52500;
//-GMS - too low with new elevator
//-GMS   static constexpr double SETPOINT_LEVEL_4_RELEASE_POSITION = 85000;
//-   static constexpr double SETPOINT_LEVEL_4_RELEASE_POSITION = 87000;
   static constexpr double SETPOINT_LEVEL_4_RELEASE_POSITION = 84800;
}

class Elevator
{
   public:

      // Constructor/Destructor.

      Elevator();
      ~Elevator()
         { }

      // Accessor Methods.
//-JJB - Need to lock out commands unless in the Idle State?
      inline void Home()
         { m_eCommand = elevator::COMMAND_HOME; }

      inline void ManualRaise()
         { m_eCommand = elevator::COMMAND_MANUAL_RAISE; }

      inline void ManualLower()
         { m_eCommand = elevator::COMMAND_MANUAL_LOWER; }

      inline void ChuteRelease()
         { m_eCommand = elevator::COMMAND_MANUAL_RELEASE; }

      inline void AutoDropAtLevel2()
         { m_eCommand = elevator::COMMAND_AUTO_DROP_AT_LEVEL_2; }

      inline void AutoDropAtLevel3()
         { m_eCommand = elevator::COMMAND_AUTO_DROP_AT_LEVEL_3; }

      inline void AutoDropAtLevel4()
         { m_eCommand = elevator::COMMAND_AUTO_DROP_AT_LEVEL_4; }

      inline void Stop()
         { m_eCommand = elevator::COMMAND_STOP; }

      // Status Accessor Methods.

      inline bool IsIdle()
         { return( m_eState == elevator::STATE_IDLE ); }

      inline bool IsHoming()
         { return( m_eState == elevator::STATE_HOMING); }

      inline bool IsRaising()
         { return( m_eState == elevator::STATE_MANUAL_RAISING ); }

      inline bool IsLowering()
         { return( m_eState == elevator::STATE_MANUAL_LOWERING ); }

      inline bool IsReleasing()
         { return( m_eState == elevator::STATE_MANUAL_RELEASING ); }

      // Class Methods.

      void Initialize( RobotIO *p_pRobotIO );
      void UpdateStatus();
      void Execute();

   private:

      elevator::eState m_eState;       // Current state
      RobotIO *m_pRobotIO;             // Pointer to Robot I/O Class Instance

      elevator::eCommand m_eCommand;   // Command to perform

      frc::Timer *m_pHomingTimer;      // Homing timer
      frc::Timer *m_pDebounceTimer;    // Debounce timer
      frc::Timer *m_pTimeoutTimer;     // Timeout timer
      frc::Timer *m_pDropDelayTimer;   // Drop Delay timer

      configs::MotorOutputConfigs m_motorConfigs;
                                       // Elevator Motors' configs. Used for
                                       // new method of brake/coast toggle

      // Drop member Variables.

      elevator::eLevel m_eDropLevel;   // Current Drop Level
      double m_dDropPosition;          // Current Drop Position
      units::time::second_t m_sMoveToDropPositionTimeout;
                                       // Current Drop Position Timeout
};
