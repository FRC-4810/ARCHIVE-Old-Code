//---------------------------------------------------------------------------
//
// Shooter.h - Shooter Class Definition.
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 11-Feb-24  JJB       Initial Version.
//
//---------------------------------------------------------------------------

#pragma once

#include <frc/Timer.h>

#include "RobotIO.h"                   // Controlled hardware class definition

namespace shooter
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

   // Operation Timeout Timer Setpoints.

   static constexpr units::time::second_t SHOOT_TIMEOUT = 5.0_s;     // Maximum shoot time

   // Operation Speed Percentage Setpoints.

   static constexpr double SETPOINT_STOP_SPEED = 0.0;                      // Stop
//-JJB    static constexpr double SETPOINT_SHOOT_AMP = 0.35;                      // Shoot to Amp Speed
//-JJB    static constexpr double SETPOINT_SHOOT_SPEAKER = -0.35;                 // Shoot to Speaker Speed
//-JJB - 13-Feb-24 - Too Low
//-JJB    static constexpr double SETPOINT_SHOOT_AMP = 0.20;                      // Shoot to Amp Speed
//-JJB    static constexpr double SETPOINT_SHOOT_SPEAKER = -0.20;                 // Shoot to Speaker Speed
//-JJB - Max 16 m/sec
//-JJB    static constexpr double SETPOINT_SHOOT_AMP = 0.40;                      // Shoot to Amp Speed
//-JJB    static constexpr double SETPOINT_SHOOT_SPEAKER = -0.40;                 // Shoot to Speaker Speed
//-JJB - 19-Feb-24 - The initial standard settings
//-JJB    static constexpr double SETPOINT_SHOOT_AMP = 0.60;                      // Shoot to Amp Speed
//-JJB    static constexpr double SETPOINT_SHOOT_SPEAKER = -0.60;                 // Shoot to Speaker Speed
//-JJB    static constexpr double SETPOINT_SHOOT_AMP = 0.40;                      // Shoot to Amp Speed
   static constexpr double SETPOINT_SHOOT_AMP = 0.90;                      // Shoot to Amp motor peed
   static constexpr double SETPOINT_SHOOT_SPEAKER = 0.60;                  // Shoot to Speaker motor speed

//-JJB - 19-Feb-24 - The initial standard settings
//-JJB    static constexpr double SETPOINT_AMP_METERS_PER_SECOND = 20.0;
//-JJB    static constexpr double SETPOINT_AMP_METERS_PER_SECOND = 10.0;
   static constexpr double SETPOINT_AMP_METERS_PER_SECOND = 40.0;           // Shoot to Amp velocity
   static constexpr double SETPOINT_SPEAKER_METERS_PER_SECOND = 20.0;      // Shoot to Speaker velocity

   static constexpr double SETPOINT_FEED_SHOOTER_SPEED = -0.40;            // Feed Shooter Speed
}

class Shooter
{
   public:

      // Constructor/Destructor.

      Shooter();
      ~Shooter()
         { }

      inline void ShootAtAmp()
         { m_eCommand = shooter::COMMAND_SHOOT_AMP; }

      inline void ShootAtSpeaker()
         { m_eCommand = shooter::COMMAND_SHOOT_SPEAKER; }

      inline void Stop()
         { m_eCommand = shooter::COMMAND_STOP; }

      // Status Accessor Methods.

      inline bool IsIdle()
         { return( m_eState == shooter::STATE_IDLE ); }

      inline bool IsShooting()
         { return( m_eState == shooter::STATE_SHOOTING ); }

      // Class Methods.

      void Initialize( RobotIO *p_pRobotIO );
      void UpdateStatus();
      void Execute();

   private:

      shooter::eState m_eState;        // Current state
      RobotIO *m_pRobotIO;             // Pointer to Robot I/O Class Instance

      shooter::eCommand m_eCommand;    // Command to perform

      frc::Timer *m_pTimeoutTimer;     // Timeout timer

      double m_dShooterMotorSpeed;     // Shooter motor speed
      double m_dShooterVelocity;       // Shooter velocity (meters per second)
};
