//---------------------------------------------------------------------------
//
// Elevator.h - Elevator Class Implementation.
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 11-Feb-25    JJB     Initial Version.
//
//---------------------------------------------------------------------------

#include "Elevator.h"

#include <frc/smartdashboard/SmartDashboard.h>
#include <frc/shuffleboard/Shuffleboard.h>

Elevator::Elevator()
{
   // printf( "Enter Elevator Constructor\n" );

   // Initialize Class Member Variables

   m_pRobotIO = nullptr;
   m_eState = elevator::eState::STATE_START;
   m_eCommand = elevator::COMMAND_NONE;
}

//-------------------------------------------------------------------

void Elevator::Initialize(
   RobotIO *p_pRobotIO )
{
   // printf( "Enter - Elevator::Initialize\n" );

   // Save a pointer to the robot I/O object, and pass the pointer to
   // the individual state machines so they can save it as well.

   m_pRobotIO = p_pRobotIO;

   m_pHomingTimer = new frc::Timer();
   m_pHomingTimer->Reset();

   m_pDebounceTimer = new frc::Timer();
   m_pDebounceTimer->Reset();

   m_pTimeoutTimer = new frc::Timer();
   m_pTimeoutTimer->Reset();

   m_pDropDelayTimer = new frc::Timer();
   m_pDropDelayTimer->Reset();

   // Set m_motorConfigs to the starting configuration of the master motor.
//-JJB - They are telling me not to do this.  Can fail and cause all settings to be reset.
   m_pRobotIO->m_LeftElevatorMotor_Master.GetConfigurator().Refresh( m_motorConfigs );
}

//-------------------------------------------------------------------

// Update all status values associated with this class.

void Elevator::UpdateStatus()
{
}

//-------------------------------------------------------------------

void Elevator::Execute()
{
   // printf( "Enter - Elevator::Execute\n" );

   // Verify that the pointer to the robot I/O instance is not null.
   // Attempting to use the pointer if it is null will crash the program.

   if ( m_pRobotIO != nullptr )
   {
      // *-------------*
      // * Start State *
      // *-------------*

      // There is currently nothing to be done to transition from the
      // Start State, so immediately transition to the Idle State.

      if ( m_eState == elevator::eState::STATE_START )
      {
         // printf( "Elevator - Enter Start State\n" );

         // printf( "Elevator - Advancing To Idle State\n" );
         m_eState = elevator::eState::STATE_IDLE;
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

      if ( m_eState == elevator::eState::STATE_IDLE )
      {
         // printf( "Elevator - Enter Idle State\n" );

         // *--------------*
         // * Home Command *
         // *--------------*

         // Command to Home the elevator until it reaches the lower limit.
         // Once this is reached, the encoder will be reset and the elevator 
         // will return to the idle state.

         if ( m_eCommand == elevator::COMMAND_HOME )
         {
            // printf( "Elevator - Home Command\n" );

            // The homing command will always continue on to the homing
            // state, as we always want to zero out the encoder,
            // regardless of if the elevator is already in the lowered
            // position.  Therefore, only turn the motor on if the elevator
            // is not in the lowered position, and advance to the homing
            // state.

            if ( ! m_pRobotIO->ElevatorAtLowerLimit() )
            {
               double dHomeSpeed = elevator::SETPOINT_HOME_SPEED;
               // printf( "Elevator - Homing Speed: [%f]\n", dHomeSpeed );

               // Set the homing timer to the current time so that all
               // timer reads are relative to the time right now.

               m_pHomingTimer->Reset();
               m_pHomingTimer->Start();

               m_motorConfigs.NeutralMode = NeutralMode::Coast;
               m_pRobotIO->m_LeftElevatorMotor_Master.GetConfigurator().Apply(m_motorConfigs);
               m_pRobotIO->m_RightElevatorMotor_Follower.GetConfigurator().Apply(m_motorConfigs);

               m_pRobotIO->m_LeftElevatorMotor_Master.Set( dHomeSpeed );

               // printf( "Elevator - Entering Homing State\n" );
               m_eState = elevator::eState::STATE_HOMING;
            }
         }

         // *----------------------*
         // * Manual Raise Command *
         // *----------------------*

         if ( m_eCommand == elevator::COMMAND_MANUAL_RAISE )
         {
            // printf( "Elevator - Manual Raise Command\n" );

            // If the elevator is in the fully raised position, then end
            // the command.

            if ( m_pRobotIO->ElevatorAtUpperLimit() )
            {
               // printf( "Elevator - Already Raised\n" );

               m_eCommand = elevator::COMMAND_NONE;
               m_eState = elevator::eState::STATE_IDLE;
            }

            else
            {
               double dRaiseSpeed = elevator::SETPOINT_RAISE_SPEED;
               // printf( "Elevator - Raising. Speed: [%f]\n", dRaiseSpeed );

               // Set the timeout timer to the current time so that all
               // timer reads are relative to the time right now.

               m_pTimeoutTimer->Reset();
               m_pTimeoutTimer->Start();

               m_motorConfigs.NeutralMode = NeutralMode::Coast;
               m_pRobotIO->m_LeftElevatorMotor_Master.GetConfigurator().Apply(m_motorConfigs);
               m_pRobotIO->m_RightElevatorMotor_Follower.GetConfigurator().Apply(m_motorConfigs);

               m_pRobotIO->m_LeftElevatorMotor_Master.Set( dRaiseSpeed );

               // printf( "Elevator - Entering Manual Raising State\n" );
               m_eState = elevator::eState::STATE_MANUAL_RAISING;
            }
         }

         // *----------------------*
         // * Manual Lower Command *
         // *----------------------*

         if ( m_eCommand == elevator::COMMAND_MANUAL_LOWER )
         {
            // printf( "Elevator - Manual Lower Command\n" );

            // If the elevator is in the fully lowered position, then end
            // the command.

            if ( m_pRobotIO->ElevatorAtLowerLimit() )
            {
               // printf( "Elevator - Already Lowered\n" );
               m_eCommand = elevator::COMMAND_NONE;
               m_eState = elevator::eState::STATE_IDLE;
            }

            else
            {
               double dLowerSpeed = elevator::SETPOINT_LOWER_SPEED;
               // printf( "Elevator - Lowering. Speed: [%f]\n", dLowerSpeed );

               // Set the timeout timer to the current time so that all
               // timer reads are relative to the time right now.

               m_pTimeoutTimer->Reset();
               m_pTimeoutTimer->Start();

               m_motorConfigs.NeutralMode = NeutralMode::Coast;
               m_pRobotIO->m_LeftElevatorMotor_Master.GetConfigurator().Apply(m_motorConfigs);
               m_pRobotIO->m_RightElevatorMotor_Follower.GetConfigurator().Apply(m_motorConfigs);

               m_pRobotIO->m_LeftElevatorMotor_Master.Set( dLowerSpeed );

               // printf( "Elevator - Entering Manual Lowering State\n" );
               m_eState = elevator::eState::STATE_MANUAL_LOWERING;
            }
         }

         // *------------------------------*
         // * Manual Chute Release Command *
         // *------------------------------*

         if ( m_eCommand == elevator::COMMAND_MANUAL_RELEASE )
         {
            // printf( "Elevator - Manual Chute Releasing Command\n" );

            double dRunOutSpeed = elevator::SETPOINT_CHUTE_RELEASE_SPEED;
            // printf( "Elevator - Releasing. Speed: [%f]\n", dRunOutSpeed );

            // Set the timeout timer to the current time so that all
            // timer reads are relative to the time right now.

            m_pTimeoutTimer->Reset();
            m_pTimeoutTimer->Start();

            m_pRobotIO->m_ChuteReleaseMotor.Set(
               ControlMode::PercentOutput,
               dRunOutSpeed );

            // printf( "Elevator - Entering Manual Chute Releasing State\n" );
            m_eState = elevator::eState::STATE_MANUAL_RELEASING;
         }

         // *------------------------------*
         // * Auto Drop At Level 2 Command *
         // *------------------------------*

         if ( m_eCommand == elevator::COMMAND_AUTO_DROP_AT_LEVEL_2 )
         {
            // printf( "Elevator - Auto Drop At Level 2 Command\n" );

            // If the elevator is in the fully raised position, then end
            // the command.

            if ( m_pRobotIO->ElevatorAtUpperLimit() )
            {
               // printf( "Elevator - At Upper Limit\n" );

               m_eCommand = elevator::COMMAND_NONE;
               m_eState = elevator::eState::STATE_IDLE;
            }

            // If the elevator is currently above the drop position, then
            // end the command.

            else if ( m_pRobotIO->GetElevatorPosition() >=
                         elevator::SETPOINT_LEVEL_2_RELEASE_POSITION )
            {
               // printf( "Elevator - Elevator Above Level 2 Drop Position\n" );

               m_eCommand = elevator::COMMAND_NONE;
               m_eState = elevator::eState::STATE_IDLE;
            }

            else
            {
               // Set the drop position for the level.

               m_eDropLevel = elevator::LEVEL_2;
               m_dDropPosition = elevator::SETPOINT_LEVEL_2_RELEASE_POSITION;
               m_sMoveToDropPositionTimeout =
                  (units::time::second_t)elevator::LEVEL_2_MOVE_TIMEOUT;

               // Set the timeout timer to the current time so that all
               // timer reads are relative to the time right now.

               m_pTimeoutTimer->Reset();
               m_pTimeoutTimer->Start();

               m_motorConfigs.NeutralMode = NeutralMode::Coast;
               m_pRobotIO->m_LeftElevatorMotor_Master.GetConfigurator().Apply(m_motorConfigs);
               m_pRobotIO->m_RightElevatorMotor_Follower.GetConfigurator().Apply(m_motorConfigs);

               m_pRobotIO->m_LeftElevatorMotor_Master.Set( elevator::SETPOINT_RAISE_TO_LEVEL_2_SPEED );

              // printf( "Elevator - Dropping At Level: [%d] - Position: [%f] - Timeout: [%f]\n",
              //    m_eDropLevel, m_dDropPosition, (double)m_sMoveToDropPositionTimeout );

               // printf( "Elevator - Moving To Auto Moving To Drop Level State\n" );
               m_eState = elevator::eState::STATE_AUTO_MOVING_TO_DROP_LEVEL;
            }
         }

         // *------------------------------*
         // * Auto Drop At Level 3 Command *
         // *------------------------------*

         if ( m_eCommand == elevator::COMMAND_AUTO_DROP_AT_LEVEL_3 )
         {
            // printf( "Elevator - Auto Drop At Level 3 Command\n" );

            // If the elevator is in the fully raised position, then end
            // the command.

            if ( m_pRobotIO->ElevatorAtUpperLimit() )
            {
               // printf( "Elevator - At Upper Limit\n" );

               m_eCommand = elevator::COMMAND_NONE;
               m_eState = elevator::eState::STATE_IDLE;
            }

            // If the elevator is currently above the drop position, then
            // end the command.

            else if ( m_pRobotIO->GetElevatorPosition() >=
                         elevator::SETPOINT_LEVEL_3_RELEASE_POSITION )
            {
               // printf( "Elevator - Elevator Above Level 3 Drop Position\n" );

               m_eCommand = elevator::COMMAND_NONE;
               m_eState = elevator::eState::STATE_IDLE;
            }

            else
            {
               // Set the drop position for the level.

               m_eDropLevel = elevator::LEVEL_3;
               m_dDropPosition = elevator::SETPOINT_LEVEL_3_RELEASE_POSITION;
               m_sMoveToDropPositionTimeout =
                  (units::time::second_t)elevator::LEVEL_3_MOVE_TIMEOUT;

               // Set the timeout timer to the current time so that all
               // timer reads are relative to the time right now.

               m_pTimeoutTimer->Reset();
               m_pTimeoutTimer->Start();

               m_motorConfigs.NeutralMode = NeutralMode::Coast;
               m_pRobotIO->m_LeftElevatorMotor_Master.GetConfigurator().Apply(m_motorConfigs);
               m_pRobotIO->m_RightElevatorMotor_Follower.GetConfigurator().Apply(m_motorConfigs);

               m_pRobotIO->m_LeftElevatorMotor_Master.Set( elevator::SETPOINT_RAISE_TO_LEVEL_3_SPEED );

               // printf( "Elevator - Dropping At Level: [%d] - Position: [%f] - Timeout: [%f]\n",
               //    m_eDropLevel, m_dDropPosition, (double)m_sMoveToDropPositionTimeout );

               // printf( "Elevator - Moving To Auto Moving To Drop Level State\n" );
               m_eState = elevator::eState::STATE_AUTO_MOVING_TO_DROP_LEVEL;
            }
         }

         // *------------------------------*
         // * Auto Drop At Level 4 Command *
         // *------------------------------*

         if ( m_eCommand == elevator::COMMAND_AUTO_DROP_AT_LEVEL_4 )
         {
            // printf( "Elevator - Auto Drop At Level 4 Command\n" );

            // If the elevator is in the fully raised position, then end
            // the command.

            if ( m_pRobotIO->ElevatorAtUpperLimit() )
            {
               // printf( "Elevator - At Upper Limit\n" );

               m_eCommand = elevator::COMMAND_NONE;
               m_eState = elevator::eState::STATE_IDLE;
            }

            // If the elevator is currently above the drop position, then
            // end the command.

            else if ( m_pRobotIO->GetElevatorPosition() >=
                         elevator::SETPOINT_LEVEL_4_RELEASE_POSITION )
            {
               // printf( "Elevator - Elevator Above Level 4 Drop Position\n" );

               m_eCommand = elevator::COMMAND_NONE;
               m_eState = elevator::eState::STATE_IDLE;
            }

            else
            {
               // Set the drop position for the level.

               m_eDropLevel = elevator::LEVEL_4;
               m_dDropPosition = elevator::SETPOINT_LEVEL_4_RELEASE_POSITION;
               m_sMoveToDropPositionTimeout =
                  (units::time::second_t)elevator::LEVEL_4_MOVE_TIMEOUT;

               // Set the timeout timer to the current time so that all
               // timer reads are relative to the time right now.

               m_pTimeoutTimer->Reset();
               m_pTimeoutTimer->Start();

               m_motorConfigs.NeutralMode = NeutralMode::Coast;
               m_pRobotIO->m_LeftElevatorMotor_Master.GetConfigurator().Apply(m_motorConfigs);
               m_pRobotIO->m_RightElevatorMotor_Follower.GetConfigurator().Apply(m_motorConfigs);

               m_pRobotIO->m_LeftElevatorMotor_Master.Set( elevator::SETPOINT_RAISE_TO_LEVEL_4_SPEED );

               // printf( "Elevator - Dropping At Level: [%d] - Position: [%f] - Timeout: [%f]\n",
               //    m_eDropLevel, m_dDropPosition, (double)m_sMoveToDropPositionTimeout );

               // printf( "Elevator - Moving To Auto Moving To Drop Level State\n" );
               m_eState = elevator::eState::STATE_AUTO_MOVING_TO_DROP_LEVEL;
            }
         }

         // *-----------------*
         // * Invalid Command *
         // *-----------------*

         else
         {
            // printf( ">>> Invalid Command\n" );
         }
      }

      // *--------------*
      // * Homing State *
      // *--------------*

      else if ( m_eState == elevator::eState::STATE_HOMING )
      {
         // printf( "Elevator - Enter Homing State\n" );

         // Note: The elevator can only be stopped by reaching lower limit
         // or timing out. Otherwise, it will continue until it reaches its
         // home position.

         bool bOperationTimeout = false;
         units::time::second_t dCurrentTime = m_pHomingTimer->Get();
         // printf( "Elevator - Home Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)elevator::HOME_TIMEOUT )
         {
            bOperationTimeout = true;
            // printf( "Elevator - Homing Timeout: [%f]\n", (double)dCurrentTime );
         }

//-GMS - elevator Abort command
         //If the elevator has received a stop command, stop the motors but do not reset the encoder
         
         if( m_eCommand == elevator::eCommand::COMMAND_STOP )
         {
            
            // Stop the motor until set is called again.

            m_pRobotIO->m_LeftElevatorMotor_Master.StopMotor();

            // Apply the brake to hold the position.
  
            m_motorConfigs.NeutralMode = NeutralMode::Brake;
            m_pRobotIO->m_LeftElevatorMotor_Master.GetConfigurator().Apply(m_motorConfigs);
            m_pRobotIO->m_RightElevatorMotor_Follower.GetConfigurator().Apply(m_motorConfigs);

            m_eCommand = elevator::eCommand::COMMAND_NONE;
            m_eState = elevator::eState::STATE_IDLE;
         }

         // If the elevator has timed out or the lower limit has been
         // has been triggered, turn off the motor, stop the timer, clear
         // the command, and return to the Idle State.

         // Note: A timeout timer is needed here in case the device fails
         // or communications with the driver station are lost.  The
         // timer will prevent getting stuck in this state.

         if ( ( bOperationTimeout ) ||
              ( m_pRobotIO->ElevatorAtLowerLimit() ) )
         {
            // printf( "Elevator - Stopping Homing\n" );

            // Stop the motor until set is called again.

            m_pRobotIO->m_LeftElevatorMotor_Master.StopMotor();

            // Apply the brake to hold the position.
  
            m_motorConfigs.NeutralMode = NeutralMode::Brake;
            m_pRobotIO->m_LeftElevatorMotor_Master.GetConfigurator().Apply(m_motorConfigs);
            m_pRobotIO->m_RightElevatorMotor_Follower.GetConfigurator().Apply(m_motorConfigs);

            // Set the debounce timer to the current time so that all
            // timer reads are relative to the time right now.

            m_pDebounceTimer->Reset();
            m_pDebounceTimer->Start();

            // Stop the timer, clear the command, an return to the Idle
            // State.

            m_pHomingTimer->Stop();
            m_pHomingTimer->Reset();

            // printf( "Elevator - Advancing To The Debounce State\n" );
            m_eState = elevator::eState::STATE_DEBOUNCE;
         }
      }

      // *----------------*
      // * Debounce State *
      // *----------------*

      else if ( m_eState == elevator::eState::STATE_DEBOUNCE )
      {
         // printf( "Elevator - Enter Debounce State\n" );

         bool bDebounceTimeout = false;
         units::time::second_t dCurrentTime = m_pDebounceTimer->Get();
         // printf( "Elevator - Debounce Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)elevator::DEBOUNCE_TIMEOUT )
         {
            bDebounceTimeout = true;
            // printf( "Elevator - Debounce Timeout: [%f]\n", (double)dCurrentTime );
         }

         if ( bDebounceTimeout )
         {
            // If the elevator home limit switch is on, then the elevator has
            // been successfully homed. Clear the elevator position counter.
            // Otherwise, the elevator is not currently in the home position
            // (for whatever reason).  If this is the case, we do not know
            // where we currently are, so do not clear the counter.

            if ( m_pRobotIO->ElevatorAtLowerLimit() )
            {
               // printf( "Elevator - Clearing ELevator Encoder\n" );
               m_pRobotIO->ZeroElevatorEncoder();
            }

            else
            {
               // printf( "Elevator - Elevator Not In Home Position - Maintaining Encoder Count\n" );
            }

            // Stop the timer, clear the command, an return to the Idle
            // State.

            m_pDebounceTimer->Stop();
            m_pDebounceTimer->Reset();

            m_eCommand = elevator::COMMAND_NONE;
            // printf( "Elevator - Returning To Idle State\n" );
            m_eState = elevator::eState::STATE_IDLE;
         }
      }

      // *----------------------*
      // * Manual Raising State *
      // *----------------------*

      else if ( m_eState == elevator::eState::STATE_MANUAL_RAISING )
      {
         // printf( "Elevator - Enter Manual Raising State\n" );

         // Note: The elevator can be stopped either by a Stop command
         // issued to the elevator by the main state machine, or by the
         // elevator because of some condition (reaching limit, timeout,
         // etc.).  Therefore, check the elevator termination criteria
         // before calling the execute method, so that the termination
         // can be processed immediately.

         bool bOperationTimeout = false;
         units::time::second_t dCurrentTime = m_pTimeoutTimer->Get();
         // printf( "Elevator - Raise Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)elevator::MANUAL_RAISE_TIMEOUT )
         {
            bOperationTimeout = true;
            // printf( "Elevator - Raising Timeout: [%f]\n", (double)dCurrentTime );
         }

         // If the elevator has received a stop command, the command
         // timeout has been exceeded, or the upper limit has been
         // reached, then turn off the motor, stop the timer, clear the
         // command, and return to the Idle State.

         // Note: A timeout timer is needed here in case the device fails
         // or communications with the driver station are lost. The
         // timer will prevent getting stuck in this state.

         if ( ( m_eCommand == elevator::COMMAND_STOP ) ||
              ( bOperationTimeout ) ||
              ( m_pRobotIO->ElevatorAtUpperLimit() ) )
         {
            // printf( "Elevator - Stopping Manual Raising\n" );

            // Stop the motor until set is called again.

            m_pRobotIO->m_LeftElevatorMotor_Master.StopMotor();

            // Apply the brake to hold the position.

            m_motorConfigs.NeutralMode = NeutralMode::Brake;
            m_pRobotIO->m_LeftElevatorMotor_Master.GetConfigurator().Apply(m_motorConfigs);
            m_pRobotIO->m_RightElevatorMotor_Follower.GetConfigurator().Apply(m_motorConfigs);

            // Stop the timer, clear the command, an return to the Idle
            // State.

            m_pTimeoutTimer->Stop();
            m_eCommand = elevator::COMMAND_NONE;
            // printf( "Elevator - Returning To Idle State\n" );
            m_eState = elevator::eState::STATE_IDLE;
         }
      }

      // *-----------------------*
      // * Manual Lowering State *
      // *-----------------------*

      else if ( m_eState == elevator::eState::STATE_MANUAL_LOWERING )
      {
         // printf( "Elevator - Enter Manual Lowering State\n" );

         // Note: The elevator can be stopped either by a Stop command
         // issued to the elevator by the main state machine, or by the
         // elevator because of some condition (reaching limit, timeout,
         // etc.).  Therefore, check the elevator termination criteria
         // before calling the execute method, so that the termination
         // can be processed immediately.

         bool bOperationTimeout = false;
         units::time::second_t dCurrentTime = m_pTimeoutTimer->Get();
         // printf( "Elevator - Lower Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)elevator::MANUAL_LOWER_TIMEOUT )
         {
            bOperationTimeout = true;
            // printf( "Elevator - Lowering Timeout: [%f]\n", (double)dCurrentTime );
         }

         // If the elevator has received a stop command, the command
         // timeout has been exceeded, or the upper limit has been
         // reached, then turn off the motor, stop the timer, clear the
         // command, and return to the Idle State.

         // Note: A timeout timer is needed here in case the device fails
         // or communications with the driver station are lost.  The
         // timer will prevent getting stuck in this state.

         if ( ( m_eCommand == elevator::COMMAND_STOP ) ||
              ( bOperationTimeout ) ||
              ( m_pRobotIO->ElevatorAtLowerLimit() ) )
         {
            // printf( "Elevator - Stopping Manual Lowering\n" );

            // Stop the motor until set is called again.

            m_pRobotIO->m_LeftElevatorMotor_Master.StopMotor();

            // Apply the brake to hold the position.

            m_motorConfigs.NeutralMode = NeutralMode::Brake;
            m_pRobotIO->m_LeftElevatorMotor_Master.GetConfigurator().Apply(m_motorConfigs);
            m_pRobotIO->m_RightElevatorMotor_Follower.GetConfigurator().Apply(m_motorConfigs);

            // Stop the timer, clear the command, an return to the Idle
            // State.

            m_pTimeoutTimer->Stop();
            m_eCommand = elevator::COMMAND_NONE;
            // printf( "Elevator - Returning To Idle State\n" );
            m_eState = elevator::eState::STATE_IDLE;
         }
      }

      // *------------------------------*
      // * Manual Chute Releasing State *
      // *------------------------------*

      else if ( m_eState == elevator::eState::STATE_MANUAL_RELEASING )
      {
         // printf( "Elevator - Enter Manual Chute Releasing State\n" );

         // Note: The elevator can be stopped either by a Stop command
         // issued to the elevator by the main state machine, or by the
         // elevator because of some condition (reaching limit, timeout,
         // etc.).  Therefore, check the elevator termination criteria
         // before calling the execute method, so that the termination
         // can be processed immediately.

         bool bOperationTimeout = false;
         units::time::second_t dCurrentTime = m_pTimeoutTimer->Get();
         // printf( "Elevator - Chute Releasing Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)elevator::RELEASE_TIMEOUT )
         {
            bOperationTimeout = true;
            // printf( "Elevator - Chute Releasing Timeout: [%f]\n", (double)dCurrentTime );
         }

         // If the elevator has received a stop command, or the command
         // timeout has been exceeded, then turn off the motor, stop the
         // timer, clear the command, and return to the Idle State.

         // Note: A timeout timer is needed here in case the device fails
         // or communications with the driver station are lost.  The
         // timer will prevent getting stuck in this state.

         if ( ( m_eCommand == elevator::COMMAND_STOP ) ||
              ( bOperationTimeout ) )
         {
            // printf( "Elevator - Stopping Manual Chute Release\n" );

            m_pRobotIO->m_ChuteReleaseMotor.StopMotor();

            // Stop the timer, clear the command, an return to the Idle
            // State.

            m_pTimeoutTimer->Stop();
            m_eCommand = elevator::COMMAND_NONE;
            // printf( "Elevator - Returning To Idle State\n" );
            m_eState = elevator::eState::STATE_IDLE;
         }
      }

      // *---------------------------------*
      // * Auto Moving To Drop Level State *
      // *---------------------------------*

      else if ( m_eState == elevator::eState::STATE_AUTO_MOVING_TO_DROP_LEVEL )
      {
         // printf( "Elevator - Enter Auto Moving To Drop Level State\n" );

         bool bOperationTimeout = false;
         units::time::second_t dCurrentTime = m_pTimeoutTimer->Get();
         // printf( "Elevator - Auto Moving To Drop Level Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= m_sMoveToDropPositionTimeout )
         {
            bOperationTimeout = true;
            // printf( "Elevator - Auto Moving To Drop Level Timeout: [%f]\n", (double)dCurrentTime );
         }

         // If the drop position has been reached or the command timed
         // out, then stop the motors and apply the brake.

         // printf( "Elevator - Elevator Position: [%f]\n", (double)m_pRobotIO->GetElevatorPosition() );
         if ( ( m_pRobotIO->GetElevatorPosition() >= m_dDropPosition ) ||
              ( bOperationTimeout ) )
         {
            // printf( "Elevator - Stopping Auto Level Drop Move\n" );

            // Stop the motor until set is called again.

            m_pRobotIO->m_LeftElevatorMotor_Master.StopMotor();

            // Apply the brake to hold the position.

            m_motorConfigs.NeutralMode = NeutralMode::Brake;
            m_pRobotIO->m_LeftElevatorMotor_Master.GetConfigurator().Apply(m_motorConfigs);
            m_pRobotIO->m_RightElevatorMotor_Follower.GetConfigurator().Apply(m_motorConfigs);

            // Stop the timer.

            m_pTimeoutTimer->Stop();
            m_pTimeoutTimer->Reset();

            // If the command timed out.  Stop the command.  Don't bother
            // going through the rest of the operations if the drop
            // position was never reached.  Clear the command, and return
            // to the Idle State.

            if ( bOperationTimeout )
            {
               m_eCommand = elevator::COMMAND_NONE;
               // printf( "Elevator - Returning To Idle State\n" );
               m_eState = elevator::eState::STATE_IDLE;
            }

            // Otherwise, the drop level has been reached.  Set the drop
            // delay timer to the current time so that all timer reads
            // are relative to the time right now, and advance to the
            // auto drop delay state and delay if needed.

            else
            {
               m_pDropDelayTimer->Reset();
               m_pDropDelayTimer->Start();

               // printf( "Elevator - Advancing To Auto Drop Delay State\n" );
               m_eState = elevator::eState::STATE_AUTO_DROP_DELAY;
            }
         }
      }

      // *-----------------------*
      // * Auto Drop Delay State *
      // *-----------------------*

      else if ( m_eState == elevator::eState::STATE_AUTO_DROP_DELAY )
      {
         // printf( "Elevator - Enter Auto Drop Delay State\n" );

         units::time::second_t dCurrentTime = m_pDropDelayTimer->Get();
         // printf( "Elevator - Auto Drop Delay Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)elevator::AUTO_DROP_DELAY_TIMEOUT )
         {
            // printf( "Elevator - Auto Drop Delay Complete: [%f]\n", (double)dCurrentTime );

            m_pDropDelayTimer->Stop();
            m_pDropDelayTimer->Reset();

            double dRunOutSpeed = elevator::SETPOINT_CHUTE_RELEASE_SPEED;
            // printf( "Elevator - Auto Chute Releasing Speed: [%f]\n", dRunOutSpeed );

            // Set the timeout timer to the current time so that all
            // timer reads are relative to the time right now.

            m_pTimeoutTimer->Reset();
            m_pTimeoutTimer->Start();

            m_pRobotIO->m_ChuteReleaseMotor.Set(
               ControlMode::PercentOutput,
               dRunOutSpeed );

            // printf( "Elevator - Advancing To Auto Chute Releasing State\n" );
            m_eState = elevator::eState::STATE_AUTO_RELEASING;
         }
      }

      // *---------------------------------*
      // * Auto Chute Drop Releasing State *
      // *---------------------------------*

      else if ( m_eState == elevator::eState::STATE_AUTO_RELEASING )
      {
         // printf( "Elevator - Enter Auto Chute Releasing State\n" );

         units::time::second_t dCurrentTime = m_pTimeoutTimer->Get();
         // printf( "Elevator - Auto Chute Releasing Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)elevator::AUTO_DROP_RELEASE_TIMEOUT )
         {
            // printf( "Elevator - Auto Chute Releasing Complete: [%f]\n", (double)dCurrentTime );

            m_pTimeoutTimer->Stop();
            m_pTimeoutTimer->Reset();

            m_pRobotIO->m_ChuteReleaseMotor.StopMotor();

            if ( ! m_pRobotIO->ElevatorAtLowerLimit() )
            {
               double dHomeSpeed = elevator::SETPOINT_HOME_SPEED;
               // printf( "Elevator - Homing Speed: [%f]\n", dHomeSpeed );

               // Set the homing timer to the current time so that all
               // timer reads are relative to the time right now.

               m_pHomingTimer->Reset();
               m_pHomingTimer->Start();

               m_motorConfigs.NeutralMode = NeutralMode::Coast;
               m_pRobotIO->m_LeftElevatorMotor_Master.GetConfigurator().Apply(m_motorConfigs);
               m_pRobotIO->m_RightElevatorMotor_Follower.GetConfigurator().Apply(m_motorConfigs);

               m_pRobotIO->m_LeftElevatorMotor_Master.Set( dHomeSpeed );

               // printf( "Elevator - Entering Homing State\n" );
               m_eState = elevator::eState::STATE_HOMING;
            }
         }
      }

      // *---------------*
      // * Invalid State *
      // *---------------*

      // An undefined state was encountered.  Typically this indicates that
      // there is a error with the state machine that needs to be corrected

      else
      {
         // printf( "Elevator - Invalid State Encountered\n" );

         // Logic for the state goes here.
         // Transition to the error state.
         //m_eState = elevator::eState::STATE_ERROR;
      }
   }

   else
   {
      printf( "Elevator - Null Robot I/O Pointer Encountered\n" );
   }
}
