//---------------------------------------------------------------------------
//
// Arm.cpp - Arm Class Implementation.
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 06-Feb-24  JJB       Initial Version.
//
//---------------------------------------------------------------------------

#include "Arm.h"

Arm::Arm()
{
   // printf( "Enter Arm Constructor\n" );

   // Initialize Class Member Variables

   m_pRobotIO = nullptr;
   m_eState = arm::eState::STATE_START;
   m_eCommand = arm::COMMAND_NONE;
}

//-------------------------------------------------------------------

void Arm::Initialize(
   RobotIO *p_pRobotIO )
{
   // printf( ">>> Enter - Arm::Initialize\n" );

   m_pRobotIO = p_pRobotIO;

   m_pHomingTimer = new frc::Timer();
   m_pHomingTimer->Reset();

   m_pDebounceTimer = new frc::Timer();
   m_pDebounceTimer->Reset();

   m_pTimeoutTimer = new frc::Timer();
   m_pTimeoutTimer->Reset();
}

//-------------------------------------------------------------------

// Update all status values associated with this class.

void Arm::UpdateStatus()
{
}

//-------------------------------------------------------------------

void Arm::Execute()
{
   // printf( ">>> Enter - Arm::Execute\n" );

   // Verify that the pointer to the robot I/O instance is not null.
   // Attempting to use the pointer if it is null will crash the program.

   if ( m_pRobotIO != nullptr )
   {
      // *-------------*
      // * Start State *
      // *-------------*

      // There is currently nothing to be done to transition from the
      // Start State, so immediately transition to the Idle State.

      if ( m_eState == arm::eState::STATE_START )
      {
         // printf( ">>> Arm - Enter Start State\n" );

         // printf( ">>> Arm - Advancing To Idle State\n" );
         m_eState = arm::eState::STATE_IDLE;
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

      if ( m_eState == arm::eState::STATE_IDLE )
      {
         // printf( ">>> Arm - Enter Idle State\n" );

         // *--------------*
         // * Home Command *
         // *--------------*

         if ( m_eCommand == arm::COMMAND_HOME )
         {
            // printf( ">>> Arm - Home Command\n" );

            // The homing command will always continue on to the homing
            // state, as we always want to zero out the encoder,
            // regardless of if the arm is already in the lowered
            // position.  Therefore, only turn the motor on if the arm is
            // not in the lowered position, and advance to the homing
            // state.

            if ( ! m_pRobotIO->ArmAtLowerLimit() )
            {
               m_pRobotIO->m_RightArmMotor_Master.SetNeutralMode( NeutralMode::Coast );
               m_pRobotIO->m_LeftArmMotor_Follower.SetNeutralMode( NeutralMode::Coast );

               double dHomingSpeed = arm::SETPOINT_HOMING_SPEED;
               // printf( ">>> Arm - Homing.  Speed [%f]\n", dHomingSpeed );

               // Set the timeout timer to the current time so that all
               // timer reads are relative to the time right now.

               m_pHomingTimer->Reset();
               m_pHomingTimer->Start();

               // MotorControllerGroup allows multiple MotorController
               // objects to be linked together. Set the speed of the
               // motor controllers in the motor controller group. The
               // value of the speed to set should be between -1.0 and
               // 1.0.

               // Motors should be blinking Red (Raising).

               m_pRobotIO->m_ArmMotortCtrlGroup.Set( dHomingSpeed );
            }

            // printf( ">>> Arm - Advancing To The Homing State\n" );
            m_eState = arm::eState::STATE_HOMING;
         }

         // *----------------------*
         // * Manual Raise Command *
         // *----------------------*

         // Command to raise the arm as long at the button is held
         // and the arm is not in the raised position.  Releasing
         // the button causes the motor to stop and ends the command.

         else if ( m_eCommand == arm::COMMAND_MANUAL_RAISE )
         {
            // printf( ">>> Arm - Manual Raise Command\n" );

            // If the arm is in the fully raised position, then end the
            // command.

            if ( m_pRobotIO->ArmAtUpperLimit() )
            {
               // printf( ">>> Arm - Already Raised\n" );
               m_eCommand = arm::COMMAND_NONE;
               m_eState = arm::eState::STATE_IDLE;
            }

            else
            {
               m_pRobotIO->m_RightArmMotor_Master.SetNeutralMode( NeutralMode::Coast );
               m_pRobotIO->m_LeftArmMotor_Follower.SetNeutralMode( NeutralMode::Coast );

               double dRaiseSpeed = arm::SETPOINT_MANUAL_RAISE_SPEED;
               // printf( ">>> Arm - Raising Motor.  Speed [%f]\n", dRaiseSpeed );

               // Set the timeout timer to the current time so that all
               // timer reads are relative to the time right now.

               m_pTimeoutTimer->Reset();
               m_pTimeoutTimer->Start();

               // MotorControllerGroup allows multiple MotorController
               // objects to be linked together. Set the speed of the
               // motor controllers in the motor controller group. The
               // value of the speed to set should be between -1.0 and
               // 1.0.

               // Motors should be blinking Red (Raising).

               m_pRobotIO->m_ArmMotortCtrlGroup.Set( dRaiseSpeed );

               // printf( ">>> Arm - Entering Manual Raising State\n" );
               m_eState = arm::eState::STATE_MANUAL_RAISING;
            }
         }

         // *----------------------*
         // * Manual Lower Command *
         // *----------------------*

         else if ( m_eCommand == arm::COMMAND_MANUAL_LOWER )
         {
            // printf( ">>> Arm - Manual Lower Command\n" );

            if ( m_pRobotIO->ArmAtLowerLimit() )
            {
               // printf( ">>> Arm - Already Lowered\n" );
               m_eCommand = arm::COMMAND_NONE;
               m_eState = arm::eState::STATE_IDLE;
            }

            else
            {
               m_pRobotIO->m_RightArmMotor_Master.SetNeutralMode( NeutralMode::Coast );
               m_pRobotIO->m_LeftArmMotor_Follower.SetNeutralMode( NeutralMode::Coast );

               double dLowerSpeed = arm::SETPOINT_MANUAL_LOWER_SPEED;
               // printf( ">>> Arm - Lowering Motor.  Speed [%f]\n", dLowerSpeed );

               // Set the raise timer to the current time so that all timer
               // reads are relative to the time right now.

               m_pTimeoutTimer->Reset();
               m_pTimeoutTimer->Start();

               // MotorControllerGroup allows multiple MotorController
               // objects to be linked together. Set the speed of the
               // motor controllers in the motor controller group. The
               // value of the speed to set should be between -1.0 and
               // 1.0.

               // Motors should be blinking Green (Lowering).

               m_pRobotIO->m_ArmMotortCtrlGroup.Set( dLowerSpeed );

               // printf( ">>> Arm - Entering Manual Lowering State\n" );
               m_eState = arm::eState::STATE_MANUAL_LOWERING;
            }
         }

         // *-----------------*
         // * Invalid Command *
         // *-----------------*

         else
         {
            // printf( ">>> Arm - Invalid Command\n" );
         }
      }

      // *--------------*
      // * Homing State *
      // *--------------*

      else if ( m_eState == arm::eState::STATE_HOMING )
      {
         // printf( ">>> Arm - Enter Homing State\n" );

         // Note: The arm can be stopped either by a Stop command issued
         // to the arm by the main state machine, or by the arm because of
         // some condition (reached limit, timeout, etc.).  Therefore, check
         // the arm termination criteria before calling the execute
         // method, so that the termination can be processed immediately.

         bool bOperationTimeout = false;
         units::time::second_t dCurrentTime = m_pHomingTimer->Get();
         // printf( ">>> Arm - Homing Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)arm::HOMING_TIMEOUT )
         {
            bOperationTimeout = true;
            // printf( ">>> Arm - Homing Timeout: [%f]\n", (double)dCurrentTime );
         }

         // If the arm has received a stop command, the command timeout
         // has been exceeded, or the arm raised limit has been reached,
         // then turn off the motor, stop the timer, clear the command,
         // and return to the Idle State.

         if ( ( bOperationTimeout ) ||
              ( m_pRobotIO->ArmAtLowerLimit() ) )
         {
            // printf( ">>> Arm - Stopping Homing\n" );

            // Stop the motor until Set is called again.

            m_pRobotIO->m_ArmMotortCtrlGroup.StopMotor();

            // Apply the motor brake to hold the position.

            m_pRobotIO->m_RightArmMotor_Master.SetNeutralMode( NeutralMode::Brake );
            m_pRobotIO->m_LeftArmMotor_Follower.SetNeutralMode( NeutralMode::Brake );

            // Set the debounce timer to the current time so that all
            // timer reads are relative to the time right now.

            m_pDebounceTimer->Reset();
            m_pDebounceTimer->Start();

            // Stop the timer, clear the command, and return to the Idle
            // State.

            m_pHomingTimer->Stop();
            // printf( ">>> Arm - Advancing To The Debounce State\n" );
            m_eState = arm::eState::STATE_DEBOUNCE;
         }
      }

      // *----------------*
      // * Debounce State *
      // *----------------*

      else if ( m_eState == arm::eState::STATE_DEBOUNCE )
      {
         // printf( ">>> Arm - Enter Debounce State\n" );

         bool bDebounceTimeout = false;
         units::time::second_t dCurrentTime = m_pDebounceTimer->Get();
         // printf( ">>> Arm - Debounce Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)arm::DEBOUNCE_TIMEOUT )
         {
            bDebounceTimeout = true;
            // printf( ">>> Arm - Debounce Timeout: [%f]\n", (double)dCurrentTime );
         }

         if ( bDebounceTimeout )
         {
            // Clear the arm position counter.  The arm is now homed.

            m_pRobotIO->ZeroArmPosition();

            m_pDebounceTimer->Stop();
            m_eCommand = arm::COMMAND_NONE;
            // printf( ">>> Arm - Returning To Idle State\n" );
            m_eState = arm::eState::STATE_IDLE;
         }
      }

      // *----------------------*
      // * Manual Raising State *
      // *----------------------*

      else if ( m_eState == arm::eState::STATE_MANUAL_RAISING )
      {
         // printf( ">>> Arm - Enter Manual Raising State\n" );

         // Note: The arm can be stopped either by a Stop command issued
         // to the arm by the main state machine, or by the arm because of
         // some condition (reached limit, timeout, etc.).  Therefore, check
         // the arm termination criteria before calling the execute
         // method, so that the termination can be processed immediately.

         bool bOperationTimeout = false;
         units::time::second_t dCurrentTime = m_pTimeoutTimer->Get();
         // printf( ">>> Arm - Raise Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)arm::MANUAL_RAISE_TIMEOUT )
         {
            bOperationTimeout = true;
            // printf( ">>> Arm - Raising Timeout: [%f]\n", (double)dCurrentTime );
         }

         // If the arm has received a stop command, the command timeout
         // has been exceeded, or the arm raised limit has been reached,
         // then turn off the motor, stop the timer, clear the command,
         // and return to the Idle State.

         if ( ( m_eCommand == arm::COMMAND_STOP ) ||
              ( bOperationTimeout ) ||
              ( m_pRobotIO->ArmAtUpperLimit() ) )
         {
            // printf( ">>> Arm - Stopping Manual Raising\n" );

            // Stop the motor until Set is called again.

            m_pRobotIO->m_ArmMotortCtrlGroup.StopMotor();

            // Apply the motor brake to hold the position.

            m_pRobotIO->m_RightArmMotor_Master.SetNeutralMode( NeutralMode::Brake );
            m_pRobotIO->m_LeftArmMotor_Follower.SetNeutralMode( NeutralMode::Brake );

            // Stop the timer, clear the command, and return to the Idle
            // State.

            m_pTimeoutTimer->Stop();
            m_eCommand = arm::COMMAND_NONE;
            // printf( ">>> Arm - Returning To Idle State\n" );
            m_eState = arm::eState::STATE_IDLE;
         }
      }

      // *-----------------------*
      // * Manual Lowering State *
      // *-----------------------*

      else if ( m_eState == arm::eState::STATE_MANUAL_LOWERING )
      {
         // printf( ">>> Arm - Enter Manual Lowering State\n" );

         // Note: The arm can be stopped either by a Stop command issued
         // to the arm by the main state machine, or by the arm because of
         // some condition (reached limit, timeout, etc.).  Therefore, check
         // the arm termination criteria before calling the execute
         // method, so that the termination can be processed immediately.

         bool bOperationTimeout = false;
         units::time::second_t dCurrentTime = m_pTimeoutTimer->Get();
         // printf( ">>> Arm - Lower Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)arm::MANUAL_LOWER_TIMEOUT )
         {
            bOperationTimeout = true;
            // printf( ">>> Arm - Lowering Timeout: [%f]\n", (double)dCurrentTime );
         }

         // If the arm has received a stop command, the command timeout
         // has been exceeded, or the arm lowered postition has been
         // reached, then turn off the motor, stop the timer, clear the
         // command, and return to the Idle State.

         if ( ( m_eCommand == arm::COMMAND_STOP ) ||
              ( bOperationTimeout ) ||
              ( m_pRobotIO->ArmAtLowerLimit() ) )
         {
            // printf( ">>> Arm - Stopping Manual Lowering\n" );

            // Stop the motor until Set is called again.

            m_pRobotIO->m_ArmMotortCtrlGroup.StopMotor();

            // Apply the motor brake to hold the position.

            m_pRobotIO->m_RightArmMotor_Master.SetNeutralMode( NeutralMode::Brake );
            m_pRobotIO->m_LeftArmMotor_Follower.SetNeutralMode( NeutralMode::Brake );

            // Stop the timer, clear the command, and return to the Idle
            // State.

            m_pTimeoutTimer->Stop();
            m_eCommand = arm::COMMAND_NONE;
            // printf( ">>> Arm - Returning To Idle State\n" );
            m_eState = arm::eState::STATE_IDLE;
         }
      }

      // *---------------*
      // * Invalid State *
      // *---------------*

      // An undefined state was encountered.  Typically this indicates that
      // there is a error with the state machine that needs to be corrected

      else
      {
         printf( "Arm - Invalid State Encountered\n" );

//         // Logic for the state goes here.
//         // Transition to the error state.
//         m_eState = arm::eState::STATE_ERROR;
      }
   }

   else
   {
//-JJB - The robot I/O pointer is null.  Log an error...
      printf( "Arm - Null Robot I/O Pointer Encountered\n" );
   }
}
