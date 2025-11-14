//---------------------------------------------------------------------------
//
// Autonomous_01.cpp - Autonomous Routine #1 State Machine Class Implementation
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 28-Feb-26    JJB     Initial Version.
//
//---------------------------------------------------------------------------

#include "Autonomous_01.h"             // Autonomous Routine #1 State
                                       //    Machine class definition

Autonomous_01::Autonomous_01()
{
   // printf( "Enter - Enter Autonomous_01 Constructor\n" );

   // Initialize Class Member Variables

   m_pRobotIO = nullptr;
   m_eState = auton01::eState::STATE_START;
}

//-------------------------------------------------------------------

void Autonomous_01::Initialize(
   RobotIO *p_pRobotIO )
{
   // printf( "Enter - Autonomous_01::Initialize\n" );

   // Save a pointer to the robot I/O object, and pass the pointer to
   // the individual state machines so they can save it as well.

   m_pRobotIO = p_pRobotIO;

   m_Drivetrain.Initialize(p_pRobotIO);

   m_pMoveTimer = new frc::Timer();
   m_pMoveTimer->Reset();

   // Set the state to the start state so Autonomous resets itself each
   // time the driver station moves to disabled.

   m_eState = auton01::eState::STATE_START;
}

//-------------------------------------------------------------------

// Update the status of all object instances associated with this class.

void Autonomous_01::UpdateStatus()
{
   // printf( "Enter/Exit - Autonomous::Update\n" );
}

//-------------------------------------------------------------------

void Autonomous_01::Execute()
{
   // printf( "Enter - Autonomous::Execute\n" );

   // Verify that the pointer to the robot I/O instance is not null.
   // Attempting to use the pointer if it is null will crash the program.

   if ( m_pRobotIO != nullptr )
   {
      // *-------------*
      // * Start State *
      // *-------------*

      // There is currently nothing to be done to transition from the
      // Start State, so immediately transition to the Start Move State.

      if ( m_eState == auton01::eState::STATE_START )
      {
         // printf( "Autonomous_01 - Enter Start State\n" );

         double dSpeed = auton01::SETPOINT_MOVE_SPEED;
         // printf( "Autonomous_01 - Move Speed: [%f]\n", dSpeed );

         // Set the moving timer to the current time so that all
         // timer reads are relative to the time right now.

         m_pMoveTimer->Reset();
         m_pMoveTimer->Start();

         m_Drivetrain.Execute(
            dSpeed,                    // X-Speed
            0,                         // Y-Speed
            0 );                       // Rotational Speed

         // printf( "Autonomous_01 - Advancing To Move 01 State\n" );
         m_eState = auton01::eState::STATE_MOVE_01;
      }

      // *---------------------------*
      // * Move Back Past Line State *
      // *---------------------------*

      else if ( m_eState == auton01::eState::STATE_MOVE_01 )
      {
         // printf( "Autonomous_01 - Enter Move 1 State\n" );

         m_Drivetrain.Execute(
            auton01::SETPOINT_MOVE_SPEED,   // X-Speed
            0,                         // Y-Speed
            0 );                       // Rotational Speed

         // Note: Check the move termination criteria before calling the execute
         // method, so that the termination can be processed immediately.

         units::time::second_t dCurrentTime = m_pMoveTimer->Get();
         // printf( "Autonomous_01 - Move 1 Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)auton01::AUTON_MOVE_TIME )
         {
            // printf( "Autonomous_01 - Move 1 Complete: [%f]\n", (double)dCurrentTime );

            m_Drivetrain.Execute(
               0,                      // X-Speed
               0,                      // Y-Speed
               0 );                    // Rotational Speed

            m_pMoveTimer->Stop();
            m_pMoveTimer->Reset();

            // printf( "Autonomous_01 - Advancing To Done State.\n" );
            m_eState = auton01::eState::STATE_DONE;
         }
      }

      // *------------*
      // * Done State *
      // *------------*

      else if ( m_eState == auton01::eState::STATE_DONE )
      {
         // printf( "Autonomous_01 - Done State.\n" );

         m_Drivetrain.Execute(
           0,                      // X-Speed
           0,                      // Y-Speed
           0 );                    // Rotational Speed
      }
   }

   else
   {
      printf( "Autonomous_01 - Null Robot I/O Pointer Encountered\n" );
   }
}
