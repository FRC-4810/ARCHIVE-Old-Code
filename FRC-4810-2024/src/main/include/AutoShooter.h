//---------------------------------------------------------------------------
//
// AutoShooter.h - Shooter Class Definition.
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 19-Feb-24  JJB       Initial Version.
//
//---------------------------------------------------------------------------

#pragma once

#include <frc/Timer.h>

#include "RobotIO.h"                   // Controlled hardware class definition

namespace autoshooter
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
      STATE_RAMP_UP_SPEED = 2,
      STATE_SHOOTING = 3,
      STATE_ERROR = 99
   };

   // *-------------------------*
   // * Command Enumerated Type *
   // *-------------------------*

   // The set of external commands that this class supports.

   enum eCommand
   {
      COMMAND_NONE = 0,
      COMMAND_SHOOT_AMP,
      COMMAND_SHOOT_SPEAKER,
      COMMAND_STOP
   };

   // *------------------------*
   // * Arm Movement Direction *
   // *------------------------*

   enum eArmDirection
   {
      ARM_IN_POSITION = 0,
      ARM_RAISE,
      ARM_LOWER
   };

   // Operation Timeout Timer Setpoints.

   static constexpr units::time::second_t POSITION_TIMEOUT = 5.0_s;        // Position shoot time
   static constexpr units::time::second_t SHOOT_TIMEOUT = 5.0_s;           // Maximum shoot time

   // Operation Speed Percentage Setpoints.

   static constexpr double SETPOINT_STOP_SPEED = 0.0;                      // Stop

   static constexpr double SETPOINT_ARM_LOWER_SPEED = 0.20;                // Arm lower motor speed
   static constexpr double SETPOINT_ARM_RAISE_SPEED = -0.35;               // Arm raise motor speed

   static constexpr double SETPOINT_SHOOT_AMP = 0.30;                      // Shoot to Amp motor speed
   static constexpr double SETPOINT_SHOOT_SPEAKER = 0.60;                  // Shoot to Speaker motor speed

   static constexpr double SETPOINT_FEED_SHOOTER_SPEED = -0.40;            // Feed Shooter Speed

   // Operation Velocity Setpoints.

   static constexpr double SETPOINT_AMP_METERS_PER_SECOND = 7.0;           // Shoot to Amp velocity
   static constexpr double SETPOINT_SPEAKER_METERS_PER_SECOND = 20.0;      // Shoot to Speaker velocity

   // Amp Shooting Setpoints.

//-JJB - Eliminated...
//-JJB    static constexpr double SETPOINT_AMP_SHOOT_WINDOW_HIGH = -76000.0;     // High Point of Window
//-JJB    static constexpr double SETPOINT_AMP_SHOOT_WINDOW_LOW = -70000.0;      // Low Point of Window
//-JJB - 28-Feb-24 - Counts based on old method.
//-JJB    static constexpr double SETPOINT_AMP_SHOOT_POSITION = -73000.0;         // Amp shoot setpoint
   static constexpr double SETPOINT_AMP_SHOOT_POSITION = -278000.0;         // Amp shoot setpoint

   // Speaker Shooting Setpoints.

//-JJB - Eliminated...
//-JJB    static constexpr double SETPOINT_SPEAKER_SHOOT_WINDOW_HIGH = 120000.0; // High Point of Window
//-JJB    static constexpr double SETPOINT_SPEAKER_SHOOT_WINDOW_LOW = 130000.0;  // Low Point of Window
//-JJB - 28-Feb-24 - Counts based on old method.
//-JJB    static constexpr double SETPOINT_SPEAKER_SHOOT_POSITION = 125000.0;     // Speaker shoot position
   static constexpr double SETPOINT_SPEAKER_SHOOT_POSITION = -46000.0;     // Speaker shoot position

   static constexpr double SETPOINT_SHOOT_POSITION_OFFSET = 2000.0;        // Shooting position offset
}

class AutoShooter
{
   public:

      // Constructor/Destructor.

      AutoShooter();
      ~AutoShooter()
         { }

      inline void ShootAtAmp()
         { m_eCommand = autoshooter::COMMAND_SHOOT_AMP; }

      inline void ShootAtSpeaker()
         { m_eCommand = autoshooter::COMMAND_SHOOT_SPEAKER; }

      inline void Stop()
         { m_eCommand = autoshooter::COMMAND_STOP; }

      // Status Accessor Methods.

      inline bool IsIdle()
         { return( m_eState == autoshooter::STATE_IDLE ); }

      inline bool IsShooting()
         { return( m_eState == autoshooter::STATE_SHOOTING ); }

      // Arm Accessor Methods.

      inline void SetArmRaising()
         { m_eArmMoveDirection = autoshooter::ARM_RAISE; }

      inline void SetArmLowering()
         { m_eArmMoveDirection = autoshooter::ARM_LOWER; }

      inline void SetArmInShootingPosition()
         { m_eArmMoveDirection = autoshooter::ARM_IN_POSITION; }

      inline bool ArmRaising()
         { return( m_eArmMoveDirection == autoshooter::ARM_RAISE ); }

      inline bool ArmLowering()
         { return( m_eArmMoveDirection == autoshooter::ARM_LOWER ); }

      inline bool ArmInShootingPosition()
         { return( m_eArmMoveDirection == autoshooter::ARM_IN_POSITION ); }

      // Class Methods.

      void Initialize( RobotIO *p_pRobotIO );
      void UpdateStatus();
      void Execute();

   private:

      autoshooter::eState m_eState;    // Current state
      RobotIO *m_pRobotIO;             // Pointer to Robot I/O Class Instance

      autoshooter::eCommand m_eCommand;// Command to perform

      double m_dShooterMotorSpeed;     // Shooter motor speed
      double m_dShooterVelocity;       // Shooter velocity (meters per second)
      double m_dShootPosition;         // Shooting position

      autoshooter::eArmDirection m_eArmMoveDirection;
                                       // Arm direction
      double m_dArmMotorSpeed;         // Arm speed

      frc::Timer *m_pPositionTimer;    // Position timeout timer
      frc::Timer *m_pRampUpTimer;      // Ramp-up timeout timer
      frc::Timer *m_pShootTimer;       // Shoot timeout timer
};
