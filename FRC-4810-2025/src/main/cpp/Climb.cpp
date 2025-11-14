//---------------------------------------------------------------------------
//
// Climb.cpp - Climb Class Implementation.
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 26-Feb-25    JJB     Initial Version.
//
//---------------------------------------------------------------------------

#include "Climb.h"

Climb::Climb()
{
   // printf( "Enter Climb Constructor\n" );

   // Initialize Class Member Variables

   m_pRobotIO = nullptr;
   m_eState = climb::eState::STATE_START;
   m_eCommand = climb::COMMAND_NONE;
}

//-------------------------------------------------------------------

void Climb::Initialize(
   RobotIO *p_pRobotIO )
{
   printf( ">>> Enter - Climb::Initialize\n" );

   m_pRobotIO = p_pRobotIO;

   m_pTimeoutTimer = new frc::Timer();
   m_pTimeoutTimer->Reset();

   // Set m_motorConfigs to the starting configuration of the master motor.
//-JJB - They are telling me not to do this.  Can fail and cause all settings to be reset.
   m_pRobotIO->m_ClimbMotor.GetConfigurator().Refresh( m_motorConfigs );

   m_motorConfigs.NeutralMode = NeutralMode::Brake;

   m_pRobotIO->m_ClimbMotor.GetConfigurator().Apply( m_motorConfigs );
}

//-------------------------------------------------------------------

// Update all status values associated with this class.

void Climb::UpdateStatus()
{
}

//-------------------------------------------------------------------

void Climb::Execute()
{
   // printf( ">>> Enter - Climb::Execute\n" );

   // Verify that the pointer to the robot I/O instance is not null.
   // Attempting to use the pointer if it is null will crash the program.

   if ( m_pRobotIO != nullptr )
   {
      // *-------------*
      // * Start State *
      // *-------------*

      // There is currently nothing to be done to transition from the
      // Start State, so immediately transition to the Idle State.

      if ( m_eState == climb::eState::STATE_START )
      {
         m_eState = climb::eState::STATE_IDLE;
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

      if ( m_eState == climb::eState::STATE_IDLE )
      {
         // printf( "Climb - Enter Idle State\n" );

         // *----------------------*
         // * Manual Raise Command *
         // *----------------------*

         if ( m_eCommand == climb::COMMAND_MANUAL_RAISE )
         {
            printf( "Climb - Manual Raise Command\n" );

//-JJB - Not sure we want this...  Give the driver control...
//-JJB             if ( m_pRobotIO->GetClimbPosition() >= climb::SETPOINT_MAXIMUM_RAISE_POSITION )
//-JJB             {
//-JJB                printf( "Climb - Already Raised\n" );
//-JJB                m_eCommand = climb::COMMAND_NONE;
//-JJB                m_eState = climb::eState::STATE_IDLE;
//-JJB             }

//-JJB             else
            {
               double dRaiseSpeed = climb::SETPOINT_RAISE_SPEED;
               printf( "Climb - Raising Speed: [%f]\n", dRaiseSpeed );

               // Set the timeout timer to the current time so that all
               // timer reads are relative to the time right now.

               m_pTimeoutTimer->Reset();
               m_pTimeoutTimer->Start();

               m_motorConfigs.NeutralMode = NeutralMode::Coast;
               m_pRobotIO->m_ClimbMotor.GetConfigurator().Apply( m_motorConfigs );

               m_pRobotIO->m_ClimbMotor.Set( dRaiseSpeed );

               printf( "Climb - Moving To Manual Raising State\n" );
               m_eState = climb::eState::STATE_MANUAL_RAISING;
            }
         }

         // *----------------------*
         // * Manual Lower Command *
         // *----------------------*

         if ( m_eCommand == climb::COMMAND_MANUAL_LOWER )
         {
            printf( "Climb - Manual Lower Command\n" );

//-JJB - Not sure we want this...  Give the driver control...
//-JJB             if ( m_pRobotIO->GetClimbPosition() <= climb::SETPOINT_MAXIMUM_LOWER_POSITION )
//-JJB             {
//-JJB                printf( "Climb - Already Lowered\n" );
//-JJB                m_eCommand = climb::COMMAND_NONE;
//-JJB                m_eState = climb::eState::STATE_IDLE;
//-JJB             }
//-JJB 
//-JJB             else
            {
                double dLowerSpeed = climb::SETPOINT_LOWER_SPEED;
                printf( "CLimb - Lowering Speed: [%f]\n", dLowerSpeed );

                // Set the timeout timer to the current time so that all
                // timer reads are relative to the time right now.

                m_pTimeoutTimer->Reset();
                m_pTimeoutTimer->Start();

                m_motorConfigs.NeutralMode = NeutralMode::Coast;
                m_pRobotIO->m_ClimbMotor.GetConfigurator().Apply( m_motorConfigs );

                m_pRobotIO->m_ClimbMotor.Set( dLowerSpeed );

                printf( "Climb - Moving To Manual Lowering State\n" );
                m_eState = climb::eState::STATE_MANUAL_LOWERING;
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

      // *----------------------*
      // * Manual Raising State *
      // *----------------------*

      else if ( m_eState == climb::eState::STATE_MANUAL_RAISING )
      {
         // printf( "Climb - Enter Manual Raising State\n" );

         // Note: The climb can be stopped either by a Stop command
         // issued to the climb by the main state machine, or by the
         // climb because of some condition (reaching limit, timeout,
         // etc.).  Therefore, check the climb termination criteria
         // before calling the execute method, so that the termination
         // can be processed immediately.

         bool bOperationTimeout = false;
         units::time::second_t dCurrentTime = m_pTimeoutTimer->Get();
         // printf( "Climb - Raise Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)climb::MANUAL_RAISE_TIMEOUT )
         {
            bOperationTimeout = true;
            printf( "Climb - Raising Timeout: [%f]\n", (double)dCurrentTime );
         }

         // If the climb has received a stop command, the command
         // timeout has been exceeded, or the upper limit has been
         // reached, then turn off the motor, stop the timer, clear the
         // command, and return to the Idle State.

         // Note: A timeout timer is needed here in case the device fails
         // or communications with the driver station are lost. The
         // timer will prevent getting stuck in this state.

         if ( ( m_eCommand == climb::COMMAND_STOP ) ||
//-JJB - Not sure we want this...  Give the driver control...
//-JJB               ( m_pRobotIO->GetClimbPosition() >= climb::SETPOINT_MAXIMUM_RAISE_POSITION ) ||
              ( bOperationTimeout ) )
         {
            printf( "Climb - Stopping Manual Raising\n" );

            // Stop the motor until set is called again.

            m_pRobotIO->m_ClimbMotor.StopMotor();

            // Apply the brake to hold the position.

            m_motorConfigs.NeutralMode = NeutralMode::Brake;
            m_pRobotIO->m_ClimbMotor.GetConfigurator().Apply( m_motorConfigs );

            // Stop the timer, clear the command, an return to the Idle
            // State.

            m_pTimeoutTimer->Stop();
            m_eCommand = climb::COMMAND_NONE;
            printf( "Climb - Returning To Idle State\n" );
            m_eState = climb::eState::STATE_IDLE;
         }
      }

      // *-----------------------*
      // * Manual Lowering State *
      // *-----------------------*

      else if ( m_eState == climb::eState::STATE_MANUAL_LOWERING )
      {
         // printf( "CLimb - Enter Manual Lowering State\n" );

         // Note: The climb can be stopped either by a Stop command
         // issued to the climb by the main state machine, or by the
         // climb because of some condition (reaching limit, timeout,
         // etc.).  Therefore, check the climb termination criteria
         // before calling the execute method, so that the termination
         // can be processed immediately.

         bool bOperationTimeout = false;
         units::time::second_t dCurrentTime = m_pTimeoutTimer->Get();
         // printf( "CLimb - Lower Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)climb::MANUAL_LOWER_TIMEOUT )
         {
            bOperationTimeout = true;
            printf( "CLimb - Lowering Timeout: [%f]\n", (double)dCurrentTime );
         }

         // If the climb has received a stop command, the command
         // timeout has been exceeded, or the upper limit has been
         // reached, then turn off the motor, stop the timer, clear the
         // command, and return to the Idle State.

         // Note: A timeout timer is needed here in case the device fails
         // or communications with the driver station are lost.  The
         // timer will prevent getting stuck in this state.

         if ( ( m_eCommand == climb::COMMAND_STOP ) ||
//-JJB - Not sure we want this...  Give the driver control...
//-JJB               ( m_pRobotIO->GetClimbPosition() <= climb::SETPOINT_MAXIMUM_LOWER_POSITION ) ||
              ( bOperationTimeout ) )
         {
            printf( "Climb - Stopping Manual Lowering\n" );

            // Stop the motor until set is called again.

            m_pRobotIO->m_ClimbMotor.StopMotor();

            // Apply the brake to hold the position.

            m_motorConfigs.NeutralMode = NeutralMode::Brake;
            m_pRobotIO->m_ClimbMotor.GetConfigurator().Apply( m_motorConfigs );

            // Stop the timer, clear the command, an return to the Idle
            // State.

            m_pTimeoutTimer->Stop();
            m_eCommand = climb::COMMAND_NONE;
            printf( "Climb - Returning To Idle State\n" );
            m_eState = climb::eState::STATE_IDLE;
         }
      }

      // *---------------*
      // * Invalid State *
      // *---------------*

      // An undefined state was encountered.  Typically this indicates that
      // there is a error with the state machine that needs to be corrected

      else
      {
         printf( "Climb - Invalid State Encountered\n" );

         // Logic for the state goes here.
         // Transition to the error state.
         //m_eState = climb::eState::STATE_ERROR;
      }
   }

   else
   {
      printf( "Climb - Null Robot I/O Pointer Encountered\n" );
   }
}
