//---------------------------------------------------------------------------
//
// AutoShooter.cpp - Shooter Class Implementation.
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 19-Feb-24  JJB       Initial Version.
//
//---------------------------------------------------------------------------

#include "AutoShooter.h"

AutoShooter::AutoShooter()
{
   // printf( "Enter AutoShooter Constructor\n" );

   // Initialize Class Member Variables

   m_pRobotIO = nullptr;
   m_eState = autoshooter::eState::STATE_START;
   m_eCommand = autoshooter::COMMAND_NONE;
}

//-------------------------------------------------------------------

void AutoShooter::Initialize(
   RobotIO *p_pRobotIO )
{
   // printf( ">>> Enter - AutoShooter::Initialize\n" );

   m_pRobotIO = p_pRobotIO;

   m_pPositionTimer = new frc::Timer();
   m_pPositionTimer->Reset();

   m_pRampUpTimer = new frc::Timer();
   m_pRampUpTimer->Reset();

   m_pShootTimer = new frc::Timer();
   m_pShootTimer->Reset();
}

//-------------------------------------------------------------------

// Update all status values associated with this class.

void AutoShooter::UpdateStatus()
{
}

//-------------------------------------------------------------------

void AutoShooter::Execute()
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

      if ( m_eState == autoshooter::eState::STATE_START )
      {
         // printf( ">>> AutoShooter - Enter Start State\n" );

         // printf( ">>> AutoShooter - Advancing To Idle State\n" );
         m_eState = autoshooter::eState::STATE_IDLE;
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

      if ( m_eState == autoshooter::eState::STATE_IDLE )
      {
         // printf( ">>> AutoShooter - Enter Idle State\n" );

         // *----------------------*
         // * Shoot To Amp Command *
         // *----------------------*

         // Command to shoot at the amplifier when the associated button
         // is pressed.

         if ( m_eCommand == autoshooter::COMMAND_SHOOT_AMP )
         {
            // printf( ">>> AutoShooter - Shoot At Amplifier Command\n" );

            // If there is not a note stored in the robot, then don't
            // bother shooting.

            if ( m_pRobotIO->NotePresentPosition() == false )
            {
               // printf( ">>> AutoShooter - Note Not Loaded\n" );
               m_eCommand = autoshooter::COMMAND_NONE;
               m_eState = autoshooter::eState::STATE_IDLE;
            }

            else
            {
               // For the Amp shoot the window positions are negative
               // (High negative and Low less negative).
               // Therefore, if the current position is LESS THAN the
               // high window position, the arm will be lowering.  If
               // the current position is GREATER THAN the low window
               // position, the arm will be raising.

               double dCurrentArmPosition = m_pRobotIO->GetCurrentArmPosition();
               m_dShootPosition = autoshooter::SETPOINT_AMP_SHOOT_POSITION;
               m_dShooterMotorSpeed = autoshooter::SETPOINT_SHOOT_AMP;
               m_dShooterVelocity = autoshooter::SETPOINT_AMP_METERS_PER_SECOND;

               // printf( ">>> AutoShooter - Shooting At Amplifier - Position: [%f] Low: [%f] High:[%f]\n",
               //     dCurrentArmPosition,
               //     ( m_dShootPosition + autoshooter::SETPOINT_SHOOT_POSITION_OFFSET ),
               //     ( m_dShootPosition - autoshooter::SETPOINT_SHOOT_POSITION_OFFSET ) );

               // printf( ">>> JJB - Position 1\n" );

               // Arm within shooting window.

               if ( ( dCurrentArmPosition >=
                      ( m_dShootPosition - autoshooter::SETPOINT_SHOOT_POSITION_OFFSET ) ) &&
                    ( dCurrentArmPosition <=
                      ( m_dShootPosition + autoshooter::SETPOINT_SHOOT_POSITION_OFFSET ) ) )
               {
                  // printf( ">>> AutoShooter - Arm In Amp Shooting Window\n" );
                  SetArmInShootingPosition();
                  m_dArmMotorSpeed = autoshooter::SETPOINT_STOP_SPEED;
               }

               // Arm above shooting window.

               else if ( dCurrentArmPosition < m_dShootPosition )
               {
                  // printf( ">>> AutoShooter - Arm Above Shooting Window." );
                  SetArmLowering();
                  m_dArmMotorSpeed = autoshooter::SETPOINT_ARM_LOWER_SPEED;
               }

               // Arm below shooting window.

               else if ( dCurrentArmPosition > m_dShootPosition )
               {
                  // printf( ">>> AutoShooter - Arm Below Shooting Window." );
                  SetArmRaising();
                  m_dArmMotorSpeed = autoshooter::SETPOINT_ARM_RAISE_SPEED;
               }

               // printf( ">>> AutoShooter - Arm Current Position: [%f]\n", dCurrentArmPosition );
               // printf( ">>> AutoShooter - Shooting Position: [%f]\n", m_dShootPosition );
               // printf( ">>> AutoShooter - Shooter Motor Speed [%f]\n", m_dShooterMotorSpeed );
               // printf( ">>> AutoShooter - Arm Motor Speed [%f]\n", m_dArmMotorSpeed );

               // if ( m_eArmMoveDirection == autoshooter::ARM_RAISE )
               // {
               //    printf( ">>> AutoShooter - Arm Direction: [Raise]\n" );
               // }
               // else if ( m_eArmMoveDirection == autoshooter::ARM_LOWER )
               // {
               //    printf( ">>> AutoShooter - Arm Direction: [Lower]\n" );
               // }
               // else // if ( m_eArmMoveDirection == autoshooter::ARM_IN_WINDOW )
               // {
               //    printf( ">>> AutoShooter - Arm Direction: [In Window]\n" );
               // }

               // If the arm is not already in the shooting window, then
               // remove the breaks and turn on the arm motor.

               if ( ! ArmInShootingPosition() )
               {
                  m_pRobotIO->m_RightArmMotor_Master.SetNeutralMode( NeutralMode::Coast );
                  m_pRobotIO->m_LeftArmMotor_Follower.SetNeutralMode( NeutralMode::Coast );

                  // MotorControllerGroup allows multiple MotorController
                  // objects to be linked together. Set the speed of the
                  // motor controllers in the motor controller group. The
                  // value of the speed to set should be between -1.0 and
                  // 1.0.

                  // Raising - Motors should be blinking Red
                  // Lowering - Motors should be blinking Green

                  // Set the timeout timer to the current time so that all
                  // timer reads are relative to the time right now.

                  m_pPositionTimer->Reset();
                  m_pPositionTimer->Start();

                  m_pRobotIO->m_ArmMotortCtrlGroup.Set( m_dArmMotorSpeed );
               }

               // Set the timeout timer to the current time so that all
               // timer reads are relative to the time right now.

               m_pRampUpTimer->Reset();
               m_pRampUpTimer->Start();

               // MotorControllerGroup allows multiple MotorController
               // objects to be linked together. Set the speed of the
               // motor controllers in the motor controller group. The
               // value of the speed to set should be between -1.0 and
               // 1.0.

               m_pRobotIO->m_ShooterMotortCtrlGroup.Set( m_dShooterMotorSpeed );

               // printf( ">>> AutoShooter - Advancing To Ramp Up State\n" );
               m_eState = autoshooter::eState::STATE_RAMP_UP_SPEED;
            }
         }

         // *--------------------------*
         // * Shoot To Speaker Command *
         // *--------------------------*

         // Command to shoot at the speaker when the associated button
         // is pressed.

         if ( m_eCommand == autoshooter::COMMAND_SHOOT_SPEAKER )
         {
            // printf( ">>> AutoShooter - Shoot At Speaker Command\n" );

            // If there is not a note stored in the robot, then don't
            // bother shooting.

            if ( m_pRobotIO->NotePresentPosition() == false )
            {
               // printf( ">>> AutoShooter - Note Not Loaded\n" );
               m_eCommand = autoshooter::COMMAND_NONE;
               m_eState = autoshooter::eState::STATE_IDLE;
            }

            else
            {
               // For the Speaker shoot the window positions are positive
               // (High positive and Low more positive).
               // Therefore, if the current position is LESS THAN the
               // high window position, the arm will be lowering.  If
               // the current position is GREATER THAN the low window
               // position, the arm will be raising.

               double dCurrentArmPosition = m_pRobotIO->GetCurrentArmPosition();
               m_dShootPosition = autoshooter::SETPOINT_SPEAKER_SHOOT_POSITION;
               m_dShooterMotorSpeed = autoshooter::SETPOINT_SHOOT_SPEAKER;
               m_dShooterVelocity = autoshooter::SETPOINT_SPEAKER_METERS_PER_SECOND;

               // printf( ">>> AutoShooter - Shooting At Speaker - Position: [%f] Low: [%f] High:[%f]\n",
               //     dCurrentArmPosition,
               //     ( m_dShootPosition + autoshooter::SETPOINT_SHOOT_POSITION_OFFSET ),
               //     ( m_dShootPosition - autoshooter::SETPOINT_SHOOT_POSITION_OFFSET ) );

               // Arm within shooting window.

               if ( ( dCurrentArmPosition >=
                      ( m_dShootPosition - autoshooter::SETPOINT_SHOOT_POSITION_OFFSET ) ) &&
                    ( dCurrentArmPosition <=
                      ( m_dShootPosition + autoshooter::SETPOINT_SHOOT_POSITION_OFFSET ) ) )
               {
                  // printf( ">>> AutoShooter - Arm In Speaker Shooting Window\n" );
                  SetArmInShootingPosition();
                  m_dArmMotorSpeed = autoshooter::SETPOINT_STOP_SPEED;
               }

               // Arm above shooting window.

               else if ( dCurrentArmPosition < m_dShootPosition )
               {
                  // printf( ">>> AutoShooter - Arm Above Shooting Window\n" );
                  SetArmLowering();
                  m_dArmMotorSpeed = autoshooter::SETPOINT_ARM_LOWER_SPEED;
               }

               // Arm below shooting window.

               else if ( dCurrentArmPosition > m_dShootPosition )
               {
                  // printf( ">>> AutoShooter - Arm Below Shooting Window\n" );
                  SetArmRaising();
                  m_dArmMotorSpeed = autoshooter::SETPOINT_ARM_RAISE_SPEED;
               }

               // printf( ">>> AutoShooter - Arm Current Position: [%f]\n", dCurrentArmPosition );
               // printf( ">>> AutoShooter - Shooting Position: [%f]\n", m_dShootPosition );
               // printf( ">>> AutoShooter - Shooter Motor Speed [%f]\n", m_dShooterMotorSpeed );
               // printf( ">>> AutoShooter - Arm Motor Speed [%f]\n", m_dArmMotorSpeed );

               // if ( m_eArmMoveDirection == autoshooter::ARM_RAISE )
               // {
               //    printf( ">>> AutoShooter - Arm Direction: [Raise]\n" );
               // }
               // else if ( m_eArmMoveDirection == autoshooter::ARM_LOWER )
               // {
               //    printf( ">>> AutoShooter - Arm Direction: [Lower]\n" );
               // }
               // else // if ( m_eArmMoveDirection == autoshooter::ARM_IN_WINDOW )
               // {
               //    printf( ">>> AutoShooter - Arm Direction: [In Window]\n" );
               // }

               // If the arm is not already in the shooting window, then
               // remove the breaks and turn on the arm motor.

               if ( ! ArmInShootingPosition() )
               {
                  m_pRobotIO->m_RightArmMotor_Master.SetNeutralMode( NeutralMode::Coast );
                  m_pRobotIO->m_LeftArmMotor_Follower.SetNeutralMode( NeutralMode::Coast );

                  // MotorControllerGroup allows multiple MotorController
                  // objects to be linked together. Set the speed of the
                  // motor controllers in the motor controller group. The
                  // value of the speed to set should be between -1.0 and
                  // 1.0.

                  // Raising - Motors should be blinking Red
                  // Lowering - Motors should be blinking Green

                  // Set the timeout timer to the current time so that all
                  // timer reads are relative to the time right now.

                  m_pPositionTimer->Reset();
                  m_pPositionTimer->Start();

                  m_pRobotIO->m_ArmMotortCtrlGroup.Set( m_dArmMotorSpeed );
               }

               // Set the timeout timer to the current time so that all
               // timer reads are relative to the time right now.

               m_pRampUpTimer->Reset();
               m_pRampUpTimer->Start();

               // MotorControllerGroup allows multiple MotorController
               // objects to be linked together. Set the speed of the
               // motor controllers in the motor controller group. The
               // value of the speed to set should be between -1.0 and
               // 1.0.

               m_pRobotIO->m_ShooterMotortCtrlGroup.Set( m_dShooterMotorSpeed );

               // printf( ">>> AutoShooter - Advancing To Ramp Up State\n" );
               m_eState = autoshooter::eState::STATE_RAMP_UP_SPEED;
            }
         }

         // *-----------------*
         // * Invalid Command *
         // *-----------------*

         else
         {
            // printf( ">>> AutoShooter - Invalid Command\n" );
         }
      }

      // *------------------------------*
      // * Ramp Up To Shoot Speed State *
      // *------------------------------*

      // Delay here for the configured amount of time so the shooter motor
      // can get up to speed.

      else if ( m_eState == autoshooter::eState::STATE_RAMP_UP_SPEED )
      {
         // printf( ">>> AutoShooter - Enter Ramp-Up To Shoot Speed State\n" );

         // *----------------------------*
         // * Arm Position Timer Control *
         // *----------------------------*

         bool bPositionTimeout = false;
         units::time::second_t dPositionCurrentTime = m_pPositionTimer->Get();

         if ( dPositionCurrentTime >= (units::time::second_t)autoshooter::POSITION_TIMEOUT )
         {
            bPositionTimeout = true;
            // printf( ">>> AutoShooter - Shooting Position Timeout: [%f]\n", (double)dPositionCurrentTime );
         }

         // *-----------------------*
         // * Ramp Up Timer Control *
         // *-----------------------*

         bool bRampUpTimeout = false;
         units::time::second_t dCurrentTime = m_pRampUpTimer->Get();

         if ( dCurrentTime >= (units::time::second_t)autoshooter::SHOOT_TIMEOUT )
         {
            bRampUpTimeout = true;
            // printf( ">>> AutoShooter - Shooting Rampup Timeout: [%f]\n", (double)dCurrentTime );
         }

         // *-------------------*
         // * Arm Motor Control *
         // *-------------------*

         double dCurrentArmPosition = m_pRobotIO->GetCurrentArmPosition();

         // printf( ">>> AutoShooter - Arm Current Position: [%f]\n", dCurrentArmPosition );
         // printf( ">>> AutoShooter - Shooting Position: [%f]\n", m_dShootPosition );

         // If the Arm is within the shooting window, or has reached the
         // upper or lower limit (based on the direction of travel), then
         // set the arm in shooting window.

         if ( ( ( ArmRaising() ) &&
                ( ( m_pRobotIO->ArmAtUpperLimit() ) ||
                  ( dCurrentArmPosition <= m_dShootPosition ) ) ) ||

              ( ( ArmLowering() ) &&
                ( ( m_pRobotIO->ArmAtLowerLimit() ) ||
                  ( dCurrentArmPosition >= m_dShootPosition ) ) ) )
         {
            // printf( ">>> AutoShooter - Arm Current Position: [%f]\n", dCurrentArmPosition );
            // printf( ">>> AutoShooter - Shooting Position: [%f]\n", m_dShootPosition );
            SetArmInShootingPosition();
         }

         // *-------------------*
         // * Arm Motor Shutoff *
         // *-------------------*

         // If the arm is within the shooting window, or the ramp-up timer
         // has expired, then shut off the arm motor.

         if ( ( ArmInShootingPosition() ) || ( bPositionTimeout) )
         {
            // printf( ">>> AutoShooter - Stopping Arm Raising - In Position: [%d] Timeout: [%d]\n",
            //    ArmInShootingPosition(), bRampUpTimeout );

            m_pPositionTimer->Stop();
            m_pPositionTimer->Reset();

            // Stop the motor until Set is called again.

            m_pRobotIO->m_ArmMotortCtrlGroup.StopMotor();

            // Apply the motor brake to hold the position.

            m_pRobotIO->m_RightArmMotor_Master.SetNeutralMode( NeutralMode::Brake );
            m_pRobotIO->m_LeftArmMotor_Follower.SetNeutralMode( NeutralMode::Brake );
         }

         // *-----------------*
         // * Shooter Control *
         // *-----------------*

         // If the current shooter velocity has reached or exceeded the
         // setpoint, and the arm is within the shooting window, then allow
         // the shoot operation to proceed.  If the ramp up timeout timer
         // has expired, and the shooter has not yet reached the setpoint
         // or the arm is outside the window, then there is an issue with
         // either the setpoint or the hardware that is keeping it from
         // reaching the desired position or speed.  In that case, allow
         // the shoot operation to proceed anyway, as not shooting will
         // not gain anything.

         // We should probably trigger a fault of some kind here such that
         // the driver knows that the shooter did not reach the desired
         // speed.

         double CurrentVelocityMetersPerSecond =
            m_pRobotIO->GetShooterVelocityMetersPerSecond();

         if ( ( bRampUpTimeout ) ||
              ( ( CurrentVelocityMetersPerSecond >= m_dShooterVelocity ) &&
                ( ArmInShootingPosition() ) ) )
         {
            double dIntakeIndexSpeed = autoshooter::SETPOINT_FEED_SHOOTER_SPEED;

            // printf( ">>> Shooter - Starting Intake Motor.  Speed [%f]\n",
            //    dIntakeIndexSpeed );

            m_pRobotIO->m_IntakeMotor.Set(
               ControlMode::PercentOutput,
               dIntakeIndexSpeed );

            // printf( ">>> Shooter - Advancing To Shooting State\n" );

            m_pRampUpTimer->Stop();
            m_pRampUpTimer->Reset();

            m_pShootTimer->Reset();
            m_pShootTimer->Start();
            m_eState = autoshooter::eState::STATE_SHOOTING;
         }
      }

      // *----------------*
      // * Shooting State *
      // *----------------*

      else if ( m_eState == autoshooter::eState::STATE_SHOOTING )
      {
         // printf( ">>> Shooter - Enter Shooting State\n" );

         // Note: The shooter can be stopped either by a Stop command issued
         // to the shooter by the main state machine, or by the shooter because
         // of some condition (reached limit, timeout, etc.).  Therefore, check
         // the termination criteria before continuing with the command.

         bool bCompleteTimeout = false;
         units::time::second_t dCurrentTime = m_pShootTimer->Get();
         // printf( ">>> Shooter - Shooting Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)autoshooter::SHOOT_TIMEOUT )
         {
            bCompleteTimeout = true;
            // printf( ">>> Shooter - Shooting Timeout: [%f]\n", (double)dCurrentTime );
         }

         // If the shooter has received a stop command, the command
         // complete timeout has been exceeded, or the note is no longer
         // present in the intake, then turn off the motor, stop the
         // timer, clear the command, and return to the Idle State.

         if ( ( bCompleteTimeout ) ||
              ( m_pRobotIO->NotePresentPosition() == false ) )
         {
            // printf( ">>> Shooter - Stopping Shooting\n" );

            m_pRobotIO->m_IntakeMotor.Set(
               ControlMode::PercentOutput,
               autoshooter::SETPOINT_STOP_SPEED );

            // Stop the motor until Set is called again.

            m_pRobotIO->m_ShooterMotortCtrlGroup.StopMotor();

            // Stop the timer, clear the command, and return to the Idle
            // State.

            m_pShootTimer->Stop();
            m_pShootTimer->Reset();
            m_eCommand = autoshooter::COMMAND_NONE;
            // printf( ">>> Shooter - Returning To Idle State\n" );
            m_eState = autoshooter::eState::STATE_IDLE;
         }
      }

      // *---------------*
      // * Invalid State *
      // *---------------*

      // An undefined state was encountered.  Typically this indicates that
      // there is a error with the state machine that needs to be corrected

      else
      {
         printf( "AutoShooter - Invalid State Encountered\n" );

//         // Logic for the state goes here.
//         // Transition to the error state.
//         m_eState = shooter::eState::STATE_ERROR;
      }
   }

   else
   {
      printf( "AutoShooter - Null Robot I/O Pointer Encountered\n" );
   }
}
