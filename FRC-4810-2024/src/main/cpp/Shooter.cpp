//---------------------------------------------------------------------------
//
// Shooter.cpp - Shooter Class Implementation.
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 11-Feb-24  JJB       Initial Version.
//
//---------------------------------------------------------------------------

#include "Shooter.h"

#include <frc/smartdashboard/SmartDashboard.h>

Shooter::Shooter()
{
   // printf( "Enter Shooter Constructor\n" );

   // Initialize Class Member Variables

   m_pRobotIO = nullptr;
   m_eState = shooter::eState::STATE_START;
   m_eCommand = shooter::COMMAND_NONE;
}

//-------------------------------------------------------------------

void Shooter::Initialize(
   RobotIO *p_pRobotIO )
{
   // printf( ">>> Enter - Shooter::Initialize\n" );

   m_pRobotIO = p_pRobotIO;

   m_pTimeoutTimer = new frc::Timer();
   m_pTimeoutTimer->Reset();
}

//-------------------------------------------------------------------

// Update all status values associated with this class.

void Shooter::UpdateStatus()
{
}

//-------------------------------------------------------------------

void Shooter::Execute()
{
   // printf( ">>> Enter - Shooter::Execute\n" );

   // Verify that the pointer to the robot I/O instance is not null.
   // Attempting to use the pointer if it is null will crash the program.

   if ( m_pRobotIO != nullptr )
   {
      // *-------------*
      // * Start State *
      // *-------------*

      // There is currently nothing to be done to transition from the
      // Start State, so immediately transition to the Idle State.

      if ( m_eState == shooter::eState::STATE_START )
      {
         // printf( ">>> Shooter - Enter Start State\n" );

         // printf( ">>> Shooter - Advancing To Idle State\n" );
         m_eState = shooter::eState::STATE_IDLE;
      }

      // *------------*
      // * Idle State *
      // *------------*

      // Note: The transition from the Start State to Idle will not occur
      // until a call to the class Execute Method.  Because the Execute
      // method is called selectively based on commands from the
      // Autonomous Routine or the Driver/Operator, the transition from
      // Start to Idle States does not occur until first command is
      // received.  This imposes a 20ms delay in servicing the command in
      // the Idle State.  To eliminate the delay, the "else if" statement
      // below has been changed so that the transition from Start to Idle
      // happens immediately on the first call to the Execute method
      // before the processing of the first command.

      if ( m_eState == shooter::eState::STATE_IDLE )
      {
         // printf( ">>> Shooter - Enter Idle State\n" );

         // *----------------------*
         // * Shoot At Amp Command *
         // *----------------------*

         // Command to shoot at the amplifier when the associated button
         // is pressed.

         if ( m_eCommand == shooter::COMMAND_SHOOT_AMP )
         {
            // printf( ">>> Shooter - Shoot At Amplifier Command\n" );

            // If there is not a note stored in the robot, then don't
            // bother shooting.

            if ( m_pRobotIO->NotePresentPosition() == false )
            {
               // printf( ">>> Shooter - Note Not Loaded\n" );
               m_eCommand = shooter::COMMAND_NONE;
               m_eState = shooter::eState::STATE_IDLE;
            }

            else
            {
               m_dShooterMotorSpeed = shooter::SETPOINT_SHOOT_AMP;
               m_dShooterVelocity = shooter::SETPOINT_AMP_METERS_PER_SECOND;
               // printf( ">>> Shooter - Shoot At Amplifier Motor Speed [%f]\n", m_dShooterMotorSpeed );

               // Set the timeout timer to the current time so that all
               // timer reads are relative to the time right now.

               m_pTimeoutTimer->Reset();
               m_pTimeoutTimer->Start();

               // MotorControllerGroup allows multiple MotorController
               // objects to be linked together. Set the speed of the
               // motor controllers in the motor controller group. The
               // value of the speed to set should be between -1.0 and
               // 1.0.

               m_pRobotIO->m_ShooterMotortCtrlGroup.Set( m_dShooterMotorSpeed );

               // printf( ">>> Shooter - Advancing To Ramp Up State\n" );
               m_eState = shooter::eState::STATE_RAMP_UP_SPEED;
            }
         }

         // *--------------------------*
         // * Shoot To Speaker Command *
         // *--------------------------*

         // Command to shoot at the speaker when the associated button
         // is pressed.

         if ( m_eCommand == shooter::COMMAND_SHOOT_SPEAKER )
         {
            // printf( ">>> Shooter - Shoot At Speaker Command\n" );

            // If there is not a note stored in the robot, then don't
            // bother shooting.

            if ( m_pRobotIO->NotePresentPosition() == false )
            {
               // printf( ">>> Shooter - Note Not Loaded\n" );
               m_eCommand = shooter::COMMAND_NONE;
               m_eState = shooter::eState::STATE_IDLE;
            }

            else
            {
               m_dShooterMotorSpeed = shooter::SETPOINT_SHOOT_SPEAKER;
               m_dShooterVelocity = shooter::SETPOINT_SPEAKER_METERS_PER_SECOND;
               // printf( ">>> Shooter - Shoot At Speaker Motor Speed [%f]\n", m_dShooterMotorSpeed );

               // Set the timeout timer to the current time so that all
               // timer reads are relative to the time right now.

               m_pTimeoutTimer->Reset();
               m_pTimeoutTimer->Start();

               // MotorControllerGroup allows multiple MotorController
               // objects to be linked together. Set the speed of the
               // motor controllers in the motor controller group. The
               // value of the speed to set should be between -1.0 and
               // 1.0.

               m_pRobotIO->m_ShooterMotortCtrlGroup.Set( m_dShooterMotorSpeed );

               // printf( ">>> Shooter - Advancing To Ramp Up State\n" );
               m_eState = shooter::eState::STATE_RAMP_UP_SPEED;
            }
         }

         // *-----------------*
         // * Invalid Command *
         // *-----------------*

         else
         {
            // printf( ">>> Shooter - Invalid Command\n" );
         }
      }

      // *------------------------------*
      // * Ramp Up To Shoot Speed State *
      // *------------------------------*

      // Delay here for the configured amount of time so the shooter motor
      // can get up to speed.

      else if ( m_eState == shooter::eState::STATE_RAMP_UP_SPEED )
      {
         // printf( ">>> Shooter - Enter Ramp-Up To Shoot Speed State\n" );

         bool bRampUpTimeout = false;
         units::time::second_t dCurrentTime = m_pTimeoutTimer->Get();

         if ( dCurrentTime >= (units::time::second_t)shooter::SHOOT_TIMEOUT )
         {
            bRampUpTimeout = true;
            // printf( ">>> Shooter - Shooting Rampup Timeout: [%f]\n", (double)dCurrentTime );
         }

         // If the current shooter velocity has reached or exceeded the
         // setpoint, then allow the shoot operation to proceed.  If the
         // rump up timeout timer has expired, and the shooter has not
         // yet reached the setpoint, then there is an issue with either
         // the setpoint or the hardware that is keeping it from reaching
         // the desired speed.  In that case, allow the shoot operation
         // to proceed anyway, as not shooting will not gain anything.
         // We should probably trigger a fault of some kind here such that
         // the driver knows that the shooter did not reach the desired
         // speed.

         double CurrentVelocityMetersPerSecond = m_pRobotIO->GetShooterVelocityMetersPerSecond();

         if ( ( CurrentVelocityMetersPerSecond >= m_dShooterVelocity ) ||
              ( bRampUpTimeout ) )
         {
            double dIntakeIndexSpeed = shooter::SETPOINT_FEED_SHOOTER_SPEED;

            // printf( ">>> Shooter - Starting Intake Motor.  Speed [%f]\n",
            //    dIntakeIndexSpeed );

            m_pRobotIO->m_IntakeMotor.Set(
               ControlMode::PercentOutput,
               dIntakeIndexSpeed );

            // printf( ">>> Shooter - Advancing To Shooting State\n" );

            m_pTimeoutTimer->Stop();
            m_pTimeoutTimer->Reset();
            m_pTimeoutTimer->Start();
            m_eState = shooter::eState::STATE_SHOOTING;
         }
      }

      // *----------------*
      // * Shooting State *
      // *----------------*

      else if ( m_eState == shooter::eState::STATE_SHOOTING )
      {
         // printf( ">>> Shooter - Enter Shooting State\n" );

         // Note: The shooter can be stopped either by a Stop command issued
         // to the shooter by the main state machine, or by the shooter because
         // of some condition (reached limit, timeout, etc.).  Therefore, check
         // the termination criteria before continuing with the command.

         bool bCompleteTimeout = false;
         units::time::second_t dCurrentTime = m_pTimeoutTimer->Get();
         // printf( ">>> Shooter - Shooting Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)shooter::SHOOT_TIMEOUT )
         {
            bCompleteTimeout = true;
            // printf( ">>> Shooter - Shooting Timeout: [%f]\n", (double)dCurrentTime );
         }

         // If the shooter has received a stop command, the command
         // complete timeout has been exceeded, or the note is no longer
         // present in the intake, then turn off the motor, stop the
         // timer, clear the command, and return to the Idle State.

         if ( ( m_eCommand == shooter::COMMAND_STOP ) ||
              ( bCompleteTimeout ) ||
              ( m_pRobotIO->NotePresentPosition() == false ) )
         {
            // printf( ">>> Shooter - Stopping Shooting\n" );

            m_pRobotIO->m_IntakeMotor.Set(
               ControlMode::PercentOutput,
               shooter::SETPOINT_STOP_SPEED );

            // Stop the motor until Set is called again.

            m_pRobotIO->m_ShooterMotortCtrlGroup.StopMotor();

            // Stop the timer, clear the command, and return to the Idle
            // State.

            m_pTimeoutTimer->Stop();
            m_eCommand = shooter::COMMAND_NONE;
            // printf( ">>> Shooter - Returning To Idle State\n" );
            m_eState = shooter::eState::STATE_IDLE;
         }
      }

      // *---------------*
      // * Invalid State *
      // *---------------*

      // An undefined state was encountered.  Typically this indicates that
      // there is a error with the state machine that needs to be corrected

      else
      {
         printf( "Shooter - Invalid State Encountered\n" );

//         // Logic for the state goes here.
//         // Transition to the error state.
//         m_eState = shooter::eState::STATE_ERROR;
      }
   }

   else
   {
      printf( "Shooter - Null Robot I/O Pointer Encountered\n" );
   }
}
