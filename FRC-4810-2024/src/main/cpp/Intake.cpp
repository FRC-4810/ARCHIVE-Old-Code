//---------------------------------------------------------------------------
//
// Intake.cpp - Intake Class Implementation.
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 09-Feb-24  JJB       Initial Version.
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
         // printf( ">>> Intake - Enter Start State\n" );

         // printf( ">>> Intake - Advancing To Idle State\n" );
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
         // printf( ">>> Intake - Enter Idle State\n" );

         // *---------------------*
         // * Run Inbound Command *
         // *---------------------*

         // Command to run the intake inward as long at the button is held
         // and the photoeye doesn't detect a note.  Releasing the button
         // causes the motor to stop and ends the command.

         if ( m_eCommand == intake::COMMAND_RUN_INBOUND )
         {
            // printf( ">>> Intake - Run Inbound Command\n" );

            if ( m_pRobotIO->NotePresentPosition() == true )
            {
               // printf( ">>> Intake - Already Loaded\n" );
               m_eCommand = intake::COMMAND_NONE;
               m_eState = intake::eState::STATE_IDLE;
            }

            else
            {
               double dRunInSpeed = intake::SETPOINT_RUN_IN_SPEED;
               // printf( ">>> Intake - Running Motor Inbound.  Speed [%f]\n", dRunInSpeed );

               // Set the timeout timer to the current time so that all
               // timer reads are relative to the time right now.

               m_pTimeoutTimer->Reset();
               m_pTimeoutTimer->Start();

               m_pRobotIO->m_IntakeMotor.Set(
                  ControlMode::PercentOutput,
                  dRunInSpeed );

               // printf( ">>> Intake - Advancing To Running Inbound State\n" );
               m_eState = intake::eState::STATE_RUNNING_INBOUND;
            }
         }

         // *----------------------*
         // * Run Outbound Command *
         // *----------------------*

         // Command to run the intake outward as long at the button is
         // held.  Releasing the button causes the motor to stop and ends
         // the command.

         if ( m_eCommand == intake::COMMAND_RUN_OUTBOUND )
         {
            // printf( ">>> Intake - Run Outbound Command\n" );

            double dRunOutSpeed = intake::SETPOINT_RUN_OUT_SPEED;
            // printf( ">>> Intake - Running Motor Outbound.  Speed [%f]\n", dRunOutSpeed );

            // Set the timeout timer to the current time so that all
            // timer reads are relative to the time right now.

            m_pTimeoutTimer->Reset();
            m_pTimeoutTimer->Start();

            m_pRobotIO->m_IntakeMotor.Set(
               ControlMode::PercentOutput,
               dRunOutSpeed );

            // printf( ">>> Intake - Advancing To Running Outbound State\n" );
            m_eState = intake::eState::STATE_RUNNING_OUTBOUND;
         }

         // *-----------------*
         // * Invalid Command *
         // *-----------------*

         else
         {
            // printf( ">>> Intake - Invalid Command\n" );
         }
      }

      // *-----------------------*
      // * Running Inbound State *
      // *-----------------------*

      else if ( m_eState == intake::eState::STATE_RUNNING_INBOUND )
      {
         // printf( ">>> Intake - Enter Running Inbound State\n" );

         // Note: The intake can be stopped either by a Stop command
         // issued to the intake by the main state machine, or by the
         // intake because of some condition (reached limit, timeout,
         // etc.).  Therefore, check the intake termination criteria
         // before calling the execute method, so that the termination
         // can be processed immediately.

         bool bOperationTimeout = false;
         units::time::second_t dCurrentTime = m_pTimeoutTimer->Get();
         // printf( ">>> Intake - Run Inbound Timeout Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)intake::RUN_INBOUND_TIMEOUT )
         {
            bOperationTimeout = true;
            m_pTimeoutTimer->Stop();
            // printf( ">>> Intake - Run Inbound Timeout: [%f]\n", (double)dCurrentTime );
         }

         // If the intake has received a stop command, the command timeout
         // has been exceeded, or the note loaded photoeye has been
         // blocked, then turn off the motor, stop the timer, clear the
         // command, and return to the Idle State.

         // Note: A timeout timer is needed here in case the device fails
         // or communications with the driver station are lost.  The
         // timer will prevent getting stuck in this state.

         if ( ( m_eCommand == intake::COMMAND_STOP ) ||
              ( bOperationTimeout ) ||
              ( m_pRobotIO->NotePresentPosition() == true ) )
         {
            // printf( ">>> Intaking - Run Inbound Stopping\n" );

            m_pRobotIO->m_IntakeMotor.Set(
               ControlMode::PercentOutput,
               intake::SETPOINT_STOP_SPEED );

            // Clear the command, and return to the Idle State.

            m_eCommand = intake::COMMAND_NONE;
            // printf( ">>> Intake - Returning To Idle State\n" );
            m_eState = intake::eState::STATE_IDLE;
         }
      }

      // *------------------------*
      // * Running Outbound State *
      // *------------------------*

      else if ( m_eState == intake::eState::STATE_RUNNING_OUTBOUND )
      {
         // printf( ">>> Intake - Enter Running Outbound State\n" );

         // Note: The intake can be stopped either by a Stop command
         // issued to the intake by the main state machine, or by the
         // intake because of some condition (reached limit, timeout,
         // etc.).  Therefore, check the intake termination criteria
         // before calling the execute method, so that the termination
         // can be processed immediately.

         bool bOperationTimeout = false;
         units::time::second_t dCurrentTime = m_pTimeoutTimer->Get();
         // printf( ">>> Intake - Run Outbound Timeout Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)intake::RUN_OUTBOUND_TIMEOUT )
         {
            bOperationTimeout = true;
            m_pTimeoutTimer->Stop();
            // printf( ">>> Intake - Run Outbound Timeout: [%f]\n", (double)dCurrentTime );
         }

         // If the intake has received a stop command, or the command
         // timeout has been exceeded, then turn off the motor, stop the
         // timer, clear the command, and return to the Idle State.

         // Note: A timeout timer is needed here in case the device fails
         // or communications with the driver station are lost.  The
         // timer will prevent getting stuck in this state.

         if ( ( m_eCommand == intake::COMMAND_STOP ) ||
              ( bOperationTimeout ) )
         {
            // printf( ">>> Intake - Run Outbound Stopping\n" );

            m_pRobotIO->m_IntakeMotor.Set(
               ControlMode::PercentOutput,
               intake::SETPOINT_STOP_SPEED );

            // Clear the command, and return to the Idle State.

            m_eCommand = intake::COMMAND_NONE;
            // printf( ">>> Intake - Returning To Idle State\n" );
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
         printf( "Intake - Invalid State Encountered\n" );

//         // Logic for the state goes here.
//         // Transition to the error state.
//         m_eState = intake::eState::STATE_ERROR;
      }
   }

   else
   {
      printf( "Intake - Null Robot I/O Pointer Encountered\n" );
   }
}
