//---------------------------------------------------------------------------
//
// Autonomous4810.cpp
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 26-Feb-22  SAN       
// 27-FEB-22  SS        Added position logic. 
//                      Added Motor turn off for intake 
//                      Added Purge Ball with color sensor data
//---------------------------------------------------------------------------

#include "Autonomous4810.h"

Autonomous::Autonomous()
{
   // printf( "Enter Autonomous Constructor\n" );

	// Initialize Class Member Variables

   m_pRobotIO = nullptr;
   m_eState = Auton::eState::STATE_START;
}

//-------------------------------------------------------------------

void Autonomous::Initialize(
   RobotIO *p_pRobotIO )
{
   // printf( ">>> Enter - Autonomous::Initialize\n" );

   m_pRobotIO = p_pRobotIO;

   m_DrivetrainStateMachine.Initialize( p_pRobotIO );
   m_ShooterStateMachine.Initialize( p_pRobotIO );

   m_MoveTimer.Reset();
   m_Move2Timer.Reset();

   m_pRobotIO->m_DifferentialDrive.SetSafetyEnabled( false );
}

//-------------------------------------------------------------------

void Autonomous::Execute()
{
   // printf( ">>> Enter - Autonomous::Execute\n" );

   // Verify that the pointer to the robot I/O instance is not null.
   // Attempting to use the pointer if it is null will crash the program.

   if ( m_pRobotIO != nullptr )
   {
      // *-------------*
      // * Start State *
      // *-------------*

      // There is currently nothing to be done to transition from the
      // Start State, so immediately transition to the Start Move State.

      if ( m_eState == Auton::eState::STATE_START )
      {
         // printf( ">>> Autonomous - Enter Start State\n" );

         m_eState = Auton::eState::STATE_START_MOVE;
      }

      // *------------------*
      // * Start Move State *
      // *------------------*

      else if ( m_eState == Auton::eState::STATE_START_MOVE )
      {
         // printf( ">>> Autonomous - Enter Start Move State.\n" );

         double dForward = FIRST_MOVE_MOTOR_SPEED;
         double dRotation = 0.0;

//-JJB - Backwards
//-JJB          m_DrivetrainStateMachine.Execute( dForward, dRotation );
         m_DrivetrainStateMachine.Execute( dRotation, dForward );

         // Set the lower timer to the current time so that all timer
         // reads are relative to the time right now.

         m_MoveTimer.Reset();
         m_MoveTimer.Start();

        m_eState = Auton::eState::STATE_MOVING;
      }

      // *--------------*
      // * Moving State *
      // *--------------*

      else if ( m_eState == Auton::eState::STATE_MOVING )
      {
         //printf( ">>> Autonomous - Enter Moving State.\n" );

         units::time::second_t dCurrentTime = m_MoveTimer.Get();
         //printf( ">>> Move Timer Value: [%f]\n", (double)dCurrentTime );

         // If the operation timeout has been exceeded, then turn off the
         // motors, clear the operation, and advance to the Shoot State.

         if ( dCurrentTime >= (units::time::second_t)AUTON_MOVE_TIMEOUT )
         {
            //printf( ">>> Autonomous Moving Timeout: [%f]\n", (double)dCurrentTime );

            m_DrivetrainStateMachine.Execute( 0.0, 0.0 );

            m_MoveTimer.Stop();

            // printf( ">>> Autonomous - Leaving Start Moving State.\n" );
            m_eState = Auton::eState::STATE_START_SHOOTING;
         }
      }

      // *----------------------*
      // * Start Shooting State *
      // *----------------------*

      else if ( m_eState == Auton::eState::STATE_START_SHOOTING )
      {
         //printf( ">>> Autonomous - Enter Start Shooting State.\n" );

         m_ShooterStateMachine.ShootHigh();
         m_eState = Auton::eState::STATE_SHOOTING;
      }

      // *----------------*
      // * Shooting State *
      // *----------------*

      else if ( m_eState == Auton::eState::STATE_SHOOTING )
      {
         //printf( ">>> Autonomous - Enter Shooting State.\n" );

         m_ShooterStateMachine.Execute();

         // When ths shooter state machine completes it's cycle, return to
         // the Idle state.

         if ( m_ShooterStateMachine.IsOff() )
         {
            m_eState = Auton::eState::STATE_START_MOVE_2;
         }
      }

      // *-------------------*
      // * Second Move State *
      // *-------------------*

      else if ( m_eState == Auton::eState::STATE_START_MOVE_2 )
      {
         //printf( ">>> Autonomous - Enter Second Move State.\n" );

         double dForward = FIRST_MOVE_MOTOR_SPEED;
         double dRotation = 0.0;

//-JJB - Backwards
//-JJB          m_DrivetrainStateMachine.Execute( dForward, dRotation );
         m_DrivetrainStateMachine.Execute( dRotation, dForward );

         // Set the lower timer to the current time so that all timer
         // reads are relative to the time right now.

         m_Move2Timer.Reset();
         m_Move2Timer.Start();

        m_eState = Auton::eState::STATE_MOVING_2;
      }

      // *---------------------*
      // * Second Moving State *
      // *---------------------*

      else if ( m_eState == Auton::eState::STATE_MOVING_2 )
      {
         //printf( ">>> Autonomous - Enter Moving 2 State.\n" );

         units::time::second_t dCurrentTime = m_Move2Timer.Get();
         //printf( ">>> Move Timer Value: [%f]\n", (double)dCurrentTime );

         // If the operation timeout has been exceeded, then turn off the
         // motors, clear the operation, and advance to the Shoot State.

         if ( dCurrentTime >= (units::time::second_t)AUTON_MOVE_2_TIMEOUT )
         {
            //printf( ">>> Autonomous Moving 2 Timeout: [%f]\n", (double)dCurrentTime );

            m_DrivetrainStateMachine.Execute( 0.0, 0.0 );

            m_Move2Timer.Stop();

            //printf( ">>> Autonomous - Leaving Start Moving 2State.\n" );
            m_eState = Auton::eState::STATE_DONE;
         }
      }

      // *------------*
      // * Done State *
      // *------------*

      else if ( m_eState == Auton::eState::STATE_DONE )
      {
         // printf( ">>> Autonomous - Done State.\n" );
      }
   }
}
