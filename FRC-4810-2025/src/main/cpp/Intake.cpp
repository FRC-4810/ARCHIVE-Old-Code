//---------------------------------------------------------------------------
//
// Intake.cpp - Algae Intake Class Implementation.
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 16-Feb-25    JJB     Initial Version.
//
//---------------------------------------------------------------------------

#include "Intake.h"

Intake::Intake()
{
   // printf( "Enter Intake Constructor\n" );

   // Initialize Class Member Variables

   m_pRobotIO = nullptr;
   m_eState = intake::eState::STATE_START;
   m_eCommand = intake::COMMAND_NONE;
}

//-------------------------------------------------------------------

void Intake::Initialize(
   RobotIO *p_pRobotIO )
{
   // printf( ">>> Enter - Intake::Initialize\n" );

   m_pRobotIO = p_pRobotIO;

   m_pTimeoutTimer = new frc::Timer();
   m_pTimeoutTimer->Reset();
}

//-------------------------------------------------------------------

// Update all status values associated with this class.

void Intake::UpdateStatus()
{
}

//-------------------------------------------------------------------

void Intake::Execute()
{
   // printf( ">>> Enter - Intake::Execute\n" );

   // Verify that the pointer to the robot I/O instance is not null.
   // Attempting to use the pointer if it is null will crash the program.

   if ( m_pRobotIO != nullptr )
   {
      // *-------------*
      // * Start State *
      // *-------------*

      // There is currently nothing to be done to transition from the
      // Start State, so immediately transition to the Idle State.

      if ( m_eState == intake::eState::STATE_START )
      {
         m_eState = intake::eState::STATE_IDLE;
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

      if ( m_eState == intake::eState::STATE_IDLE )
      {
         // printf( "Intake - Enter Idle State\n" );

         // *--------------------------*
         // * Manual Arm Raise Command *
         // *--------------------------*

         if ( m_eCommand == intake::COMMAND_MANUAL_RAISE )
         {
            // printf( "Intake - Manual Arm Raise Command\n" );

            double dRaiseSpeed = intake::SETPOINT_RAISE_SPEED;
            // printf( "Intake - Raising. Speed: [%f]\n", dRaiseSpeed );

            // Set the timeout timer to the current time so that all
            // timer reads are relative to the time right now.

            m_pTimeoutTimer->Reset();
            m_pTimeoutTimer->Start();

            m_pRobotIO->m_AlgaeArmRaiseLowerMotor.Set(
               ControlMode::PercentOutput,
               dRaiseSpeed );

            // printf( "Intake - Moving To Manual Raising State\n" );
            m_eState = intake::eState::STATE_MANUAL_RAISING;
         }

         // *--------------------------*
         // * Manual Arm Lower Command *
         // *--------------------------*

         if ( m_eCommand == intake::COMMAND_MANUAL_LOWER )
         {
            // printf( "Intake - Manual Arm Lower Command\n" );

            double dLowerSpeed = intake::SETPOINT_LOWER_SPEED;
            // printf( "Intake - Lowering. Speed: [%f]\n", dLowerSpeed );

            // Set the timeout timer to the current time so that all
            // timer reads are relative to the time right now.

            m_pTimeoutTimer->Reset();
            m_pTimeoutTimer->Start();

            m_pRobotIO->m_AlgaeArmRaiseLowerMotor.Set(
               ControlMode::PercentOutput,
               dLowerSpeed );

            // printf( "Intake - Moving To Manual Lowering State\n" );
            m_eState = intake::eState::STATE_MANUAL_LOWERING;
         }

         // *-----------------*
         // * Invalid Command *
         // *-----------------*

         else
         {
            // printf( ">>> Invalid Command\n" );
         }
      }

      // *--------------------------*
      // * Manual Arm Raising State *
      // *--------------------------*

      else if ( m_eState == intake::eState::STATE_MANUAL_RAISING )
      {
         // printf( "Intake - Enter Manual Raising State\n" );

         // Note: The intake can be stopped either by a Stop command
         // issued to the intake by the main state machine, or by the
         // intake because of some condition (reaching limit, timeout,
         // etc.).  Therefore, check the intake termination criteria
         // before calling the execute method, so that the termination
         // can be processed immediately.

         bool bOperationTimeout = false;
         units::time::second_t dCurrentTime = m_pTimeoutTimer->Get();
         // printf( "Intake - Raise Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)intake::MANUAL_RAISE_TIMEOUT )
         {
            bOperationTimeout = true;
            // printf( "Intake - Raising Timeout: [%f]\n", (double)dCurrentTime );
         }

         // If the intake has received a stop command, the command
         // timeout has been exceeded, or the upper limit has been
         // reached, then turn off the motor, stop the timer, clear the
         // command, and return to the Idle State.

         // Note: A timeout timer is needed here in case the device fails
         // or communications with the driver station are lost. The
         // timer will prevent getting stuck in this state.

         if ( ( m_eCommand == intake::COMMAND_STOP ) ||
              ( bOperationTimeout ) )
         {
            // printf( "Intake - Stopping Manual Raising\n" );
            printf("Intake time: [%f]", (double)m_pTimeoutTimer->Get());

            m_pRobotIO->m_AlgaeArmRaiseLowerMotor.StopMotor();

            // Stop the timer, clear the command, an return to the Idle
            // State.

            m_pTimeoutTimer->Stop();
            m_eCommand = intake::COMMAND_NONE;
            // printf( "Intake - Returning To Idle State\n" );
            m_eState = intake::eState::STATE_IDLE;
         }
      }

      // *---------------------------*
      // * Manual Arm Lowering State *
      // *---------------------------*

      else if ( m_eState == intake::eState::STATE_MANUAL_LOWERING )
      {
         // printf( "Intake - Enter Manual Lowering State\n" );

         // Note: The intake can be stopped either by a Stop command
         // issued to the intake by the main state machine, or by the
         // intake because of some condition (reaching limit, timeout,
         // etc.).  Therefore, check the intake termination criteria
         // before calling the execute method, so that the termination
         // can be processed immediately.

         bool bOperationTimeout = false;
         units::time::second_t dCurrentTime = m_pTimeoutTimer->Get();
         // printf( "Intake - Lower Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)intake::MANUAL_LOWER_TIMEOUT )
         {
            bOperationTimeout = true;
            // printf( "Intake - Lowering Timeout: [%f]\n", (double)dCurrentTime );
         }

         // If the intake has received a stop command, the command
         // timeout has been exceeded, or the upper limit has been
         // reached, then turn off the motor, stop the timer, clear the
         // command, and return to the Idle State.

         // Note: A timeout timer is needed here in case the device fails
         // or communications with the driver station are lost.  The
         // timer will prevent getting stuck in this state.

         if ( ( m_eCommand == intake::COMMAND_STOP ) ||
              ( bOperationTimeout ) )
         {
            // printf( "Intake - Stopping Manual Lowering\n" );

            m_pRobotIO->m_AlgaeArmRaiseLowerMotor.StopMotor();

            // Stop the timer, clear the command, an return to the Idle
            // State.

            m_pTimeoutTimer->Stop();
            m_eCommand = intake::COMMAND_NONE;
            // printf( "Intake - Returning To Idle State\n" );
            m_eState = intake::eState::STATE_IDLE;
         }
      }

      // *---------------*
      // * Invalid State *
      // *---------------*

      // An undefined state was encountered.  Typically this indicates that
      // there is a error with the state machine that needs to be corrected

      else
      {
         // printf( "Intake - Invalid State Encountered\n" );

         // Logic for the state goes here.
         // Transition to the error state.
         //m_eState = intake::eState::STATE_ERROR;
      }
   }

   else
   {
      printf( "Intake - Null Robot I/O Pointer Encountered\n" );
   }
}
