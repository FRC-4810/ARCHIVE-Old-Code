//---------------------------------------------------------------------------
//
// Shooter4810.cpp
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 3/5/22      SN        added new shooter state
//
//---------------------------------------------------------------------------

#include "Shooter4810.h"
#include <wpi/Logger.h>

Shooter4810::Shooter4810()
{
  // printf( "Enter Shooter Constructor\n" );

	// Initialize Class Member Variables

   m_pRobotIO = nullptr;
   m_eState = Shooter::eState::STATE_START;
   m_eOperation = Shooter::SHOOT_OFF;
   m_dSpeed = 0.0;
}

//-------------------------------------------------------------------

void Shooter4810::Initialize(
   RobotIO *p_pRobotIO )
{
   m_pRobotIO = p_pRobotIO;

   // Initialize Timers.

   m_pRampupTimer = new frc::Timer();
   m_pRampupTimer->Reset();

   m_pMagazineDelayTimer = new frc::Timer();
   m_pMagazineDelayTimer->Reset();

   m_pShootTimer = new frc::Timer();
   m_pShootTimer->Reset();
}

//-------------------------------------------------------------------

void Shooter4810::Execute()
{
   // Verify that the pointer to the robot I/O instance is not null.
   // Attempting to use the pointer if it is null will crash the program.

   if ( m_pRobotIO != nullptr )
   {
      // *-------------*
      // * Start State *
      // *-------------*

      if ( m_eState == Shooter::eState::STATE_START )
      {
        // printf( ">>> Shooter - Enter Start State\n" );
         m_eState = Shooter::eState::STATE_IDLE;
      }

      // *------------*
      // * Idle State *
      // *------------*

      else if ( m_eState == Shooter::eState::STATE_IDLE )
      {
         // printf( ">>> Shooter - Enter Idle State Operation: [%d]\n", m_eOperation );

         if ( ( m_eOperation == Shooter::HSHOOT ) ||
              ( m_eOperation == Shooter::LSHOOT ) )
         {
            if ( m_eOperation == Shooter::HSHOOT )
            {
               m_dSpeed = HSHOOT_MOTOR_SPEED;

               // printf(
               //    "Shooting High At [%f] for [%f] seconds.\n",
               //    m_dSpeed,
               //    SHOOT_TIMEOUT );
            }

            else
            {
               m_dSpeed = LSHOOT_MOTOR_SPEED;

               // printf(
               //    "Shooting Low At [%f] for [%f] seconds.\n",
               //    m_dSpeed,
               //    SHOOT_TIMEOUT );
            }

            m_pRampupTimer->Reset();
            m_pRampupTimer->Start();

            m_pRobotIO->m_ShooterMotor.Set( ControlMode::PercentOutput, m_dSpeed );

            m_eState = Shooter::eState::STATE_RAMP_UP_SPEED;
         }
      }

      // *------------------------*
      // * Ramp Up To Speed State *
      // *------------------------*

      // Delay here for the configured amount of time so the shooter motor
      // can get up to speed.

      else if ( m_eState == Shooter::eState::STATE_RAMP_UP_SPEED )
      {
         // printf( ">>> Shooter - Enter Ramp-Up Speed State\n" );

         units::time::second_t dCurrentTime = m_pRampupTimer->Get();
         // printf( ">>> Ramp-Up Timer Value: [%f]\n", (double)dCurrentTime  );

         // Once the motor is up to speed, turn on the magazine motor to feed
         // the ball to the shooter.

         if ( dCurrentTime >= (units::time::second_t)SHOOT_RAMP_UP_TIME )
         {
            // printf( ">>> Wait For Speed Timeout: [%f]\n", (double)dCurrentTime );

            m_pRampupTimer->Stop();

            m_pShootTimer->Reset();
            m_pShootTimer->Start();

            m_pRobotIO->m_MagazinePosition2Motor.Set(
               ControlMode::PercentOutput,
               MAGAZINE_POS_2_MOTOR_SPEED );

            // If there are two balls in the magazine (the photoeye in
            // position 1 of the magazine is blocked), then the magazine
            // position motor needs to be run to shoot the second ball.
            // To avoid having the two balls interfere with each other, it
            // is necessary to delay the release of the second ball for a
            // brief time.

            if ( m_pRobotIO->BallPresentPosition1() == true )
//-JJB - For now, simply assume a 2 ball shooting operation.
//-JJB - The photoeye is simply for efficiency.
//-JJB             if ( true )
            {
               m_pMagazineDelayTimer->Reset();
               m_pMagazineDelayTimer->Start();

               m_eState = Shooter::eState::STATE_MAGAZINE_DELAY;
            }

            else
            {
               m_eState = Shooter::eState::STATE_SHOOT;
            }
         }
      }

      // *---------------------------------*
      // * Magazine Position 1 Delay State *
      // *---------------------------------*

      else if ( m_eState == Shooter::eState::STATE_MAGAZINE_DELAY )
      {
         // printf( ">>> Shooter - Enter Magazine Delay State\n" );

         units::time::second_t dCurrentTime = m_pMagazineDelayTimer->Get();
         // printf( ">>> Magazine Delay Timer Value: [%f]\n", (double)dCurrentTime  );

         // Once the delay time has elapsed, turn on the magazine position 1 motor to feed
         // the second ball into the shooter.

         if ( dCurrentTime >= (units::time::second_t)SHOOT_MAGAZINE_DELAY_TIME )
         {
            // printf( ">>> Magazine Delay Timeout: [%f]\n", (double)dCurrentTime );

            m_pMagazineDelayTimer->Stop();

            m_pRobotIO->m_MagazinePosition1Motor.Set(
               ControlMode::PercentOutput,
               MAGAZINE_POS_1_MOTOR_SPEED );

            m_pRobotIO->m_IntakeMotor.Set(
               ControlMode::PercentOutput,
               SHOOTER_INTAKE_MOTOR_SPEED );

            m_eState = Shooter::eState::STATE_SHOOT;
         }
      }

      // *-------------*
      // * Shoot State *
      // *-------------*

       else if ( m_eState == Shooter::eState::STATE_SHOOT )
       {
         // printf( ">>> Shooter - Enter Shoot State\n" );

         units::time::second_t dCurrentTime = m_pShootTimer->Get();
         // printf( ">>> Shooting Timer Value: [%f]\n", (double)dCurrentTime );

         // If the operation timeout has been exceeded, then turn off the
         // motor, clear the operation, and return to the Idle State.

         if ( dCurrentTime >= (units::time::second_t)SHOOT_TIMEOUT )
         {
            // printf( ">>> Shoot Timeout: [%f]\n", (double)dCurrentTime );

            m_pRobotIO->m_IntakeMotor.Set( ControlMode::PercentOutput, 0 );
            m_pRobotIO->m_MagazinePosition1Motor.Set( ControlMode::PercentOutput, 0 );
            m_pRobotIO->m_MagazinePosition2Motor.Set( ControlMode::PercentOutput, 0 );
            m_pRobotIO->m_ShooterMotor.Set( ControlMode::PercentOutput, 0 );

            m_pShootTimer->Stop();
            m_dSpeed = 0.0;
            m_eOperation = Shooter::SHOOT_OFF;
            m_eState = Shooter::eState::STATE_IDLE;
         }
      }
   }
}
