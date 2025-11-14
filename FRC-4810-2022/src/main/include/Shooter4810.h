//---------------------------------------------------------------------------
//
// Shooter4810.h
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
//                      Removed Robot.h include to eliminate circular
//                      dependency issues.
//                      Added the XboxController.h header include.
//                      Eliminated obsolete autoShoot method.
//                      Eliminated the _shooterFollower motor.
//
//---------------------------------------------------------------------------

#pragma once

#include <frc/Timer.h>

#include "RobotIO.h"                   // Controlled hardware class definition

namespace Shooter
{
   // *-------------------------------*
   // * State Machine Enumerated Type *
   // *-------------------------------*

   enum eState
   {
      STATE_START = 0,
      STATE_IDLE = 1,
      STATE_RAMP_UP_SPEED = 2,
      STATE_MAGAZINE_DELAY = 3,
      STATE_SHOOT = 4
   };

   // *-----------------------------------*
   // * Shooter Operation Enumerated Type *
   // *-----------------------------------*

   enum eOperation
   {
      SHOOT_OFF = 0,
      HSHOOT,
      LSHOOT
   };
}

//-JJB - 23-Mar-22 - Reduced to 50%
//-JJB #define HSHOOT_MOTOR_SPEED             ( 0.67 )
//-JJB #define LSHOOT_MOTOR_SPEED             ( 0.42 )
//-JJB - Too high - lowering slightly.
//-JJB #define HSHOOT_MOTOR_SPEED             ( 0.50 )
//-JJB - Not good.  Going back.
//-JJB #define HSHOOT_MOTOR_SPEED             ( 0.48 )
//-JJB - 20-Sep-22 - Raised speed to 60%
//-JJB #define HSHOOT_MOTOR_SPEED             ( 0.50 )
#define HSHOOT_MOTOR_SPEED             ( 0.60 )
#define LSHOOT_MOTOR_SPEED             ( 0.25 )

//-JJB - Is this correct?  Is it actually 50%?
//-JJB #define MAGAZINE_POS_2_MOTOR_SPEED     ( 50 )
#define MAGAZINE_POS_2_MOTOR_SPEED     ( 1.0 )
//-JJB #define MAGAZINE_POS_1_MOTOR_SPEED     ( 50 )
#define MAGAZINE_POS_1_MOTOR_SPEED     ( 1.0 )
//-JJB #define SHOOTER_INTAKE_MOTOR_SPEED     ( 0.50 )
#define SHOOTER_INTAKE_MOTOR_SPEED     ( 0.70 )

// Number of seconds to wait for the motor to come up to speed.

#define SHOOT_RAMP_UP_TIME             2.0
//-JJB #define SHOOT_MAGAZINE_DELAY_TIME      0.3
#define SHOOT_MAGAZINE_DELAY_TIME      0.8
//-JJB #define SHOOT_TIMEOUT                  3.0
#define SHOOT_TIMEOUT                  1.5

class Shooter4810
{
   public:

      // Constructor/Destructor.

      Shooter4810();
      ~Shooter4810()
         { }

      // Accessor Methods

      inline void ShootLow()
         { m_eOperation = Shooter::LSHOOT; }

      inline void ShootHigh()
         { m_eOperation = Shooter::HSHOOT; }

      inline bool IsOff()
         { return( m_eOperation == Shooter::SHOOT_OFF ); }

      // Class Methods.

      void Initialize( RobotIO *p_pRobotIO );
      void Execute();

   private:

      Shooter::eState m_eState;        // Current state
      RobotIO *m_pRobotIO;             // Pointer to Robot I/O Class Instance
      Shooter::eOperation m_eOperation; 

      double m_dSpeed;                 // Shooter motor speed

      frc::Timer *m_pRampupTimer;
      frc::Timer *m_pMagazineDelayTimer;
      frc::Timer *m_pShootTimer;
};