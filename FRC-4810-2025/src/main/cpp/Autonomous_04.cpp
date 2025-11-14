//---------------------------------------------------------------------------
//
// Autonomous_04.cpp - Autonomous Routine #4 State Machine Class Implementation
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 27-Mar-25    GMS     Initial Version.
//
//---------------------------------------------------------------------------

#include "Autonomous_04.h"             // Autonomous Routine #2 State
                                       //    Machine class definition

Autonomous_04::Autonomous_04()
{
   // printf( "Enter - Enter Autonomous_04 Constructor\n" );

   // Initialize Class Member Variables

   m_pRobotIO = nullptr;
   m_eState = auton04::eState::STATE_START;
}

//-------------------------------------------------------------------

void Autonomous_04::Initialize(
   RobotIO *p_pRobotIO )
{
   // printf( "Enter - Autonomous_04::Initialize\n" );

   // Save a pointer to the robot I/O object, and pass the pointer to
   // the individual state machines so they can save it as well.

   m_pRobotIO = p_pRobotIO;

   m_Drivetrain.Initialize( p_pRobotIO );
   m_Elevator.Initialize( p_pRobotIO );

   m_LimelightAlign.Initialize(p_pRobotIO, &m_Drivetrain);

   m_pMoveTimer = new frc::Timer();
   m_pMoveTimer->Reset();

   m_pAlignTimer = new frc::Timer();
   m_pAlignTimer->Reset();

   // Set the state to the start state so Autonomous resets itself each
   // time the driver station moves to disabled.

   m_eState = auton04::eState::STATE_START;
}

//-------------------------------------------------------------------

// Update the status of all object instances associated with this class.

void Autonomous_04::UpdateStatus()
{
   // printf( "Enter/Exit - Autonomous::Update\n" );
}

//-------------------------------------------------------------------

void Autonomous_04::Execute()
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

      if ( m_eState == auton04::eState::STATE_START )
      {
         double dXSpeed = auton04::SETPOINT_MOVE_X_SPEED;
         double dYSpeed = auton04::SETPOINT_MOVE_Y_SPEED;
         // printf( "Autonomous_04 - Move Speed: [%f]\n", dSpeed );

         // Call the subsystem execute methods to allow them to advance
         // through the idle and start states.

         m_Elevator.Execute();

         // Set the moving timer to the current time so that all
         // timer reads are relative to the time right now.

         m_pMoveTimer->Reset();
         m_pMoveTimer->Start();

         m_Drivetrain.DriveBotRelative(
            dXSpeed,                    // X-Speed
            dYSpeed,                    // Y-Speed
            0 );                        // Rotational Speed

         m_eState = auton04::eState::STATE_MOVE_01;
      }

      // *---------------------------*
      // * Move Back Past Line State *
      // *---------------------------*

      else if ( m_eState == auton04::eState::STATE_MOVE_01 )
      {

         m_Drivetrain.DriveBotRelative(
            auton04::SETPOINT_MOVE_X_SPEED,  // X-Speed
            auton04::SETPOINT_MOVE_Y_SPEED,  // Y-Speed
            0 );                             // Rotational Speed

         // Note: Check the move termination criteria before calling the execute
         // method, so that the termination can be processed immediately.

         units::time::second_t dCurrentTime = m_pMoveTimer->Get();
         // printf( "Autonomous_04 - Move 1 Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)auton04::AUTON_MOVE_TIME )
         {
            // printf( "Autonomous_04 - Move 1 Complete: [%f]\n", (double)dCurrentTime );

            m_Drivetrain.Stop();
            
            m_LimelightAlign.ResetState();
            m_LimelightAlign.Reef();
            m_LimelightAlign.SetOffsetLeft();
            m_LimelightAlign.Execute();

            m_pAlignTimer->Reset();
            m_pAlignTimer->Start();

            m_eState = auton04::eState::STATE_ALIGN;
         }
      }

      // *-------------*
      // * Align State *
      // *-------------*

      else if ( m_eState == auton04::eState::STATE_ALIGN )
      {
         // printf( "Autonomous_04 - Drop At Level 4 State.\n" );

         m_LimelightAlign.Execute();

         if(m_pAlignTimer->Get() >= auton04::AUTON_ALIGN_TIME)
         {
            m_Drivetrain.Stop();

            m_Elevator.AutoDropAtLevel4();
            m_Elevator.Execute();

            m_eState = auton04::eState::STATE_DROP_AT_LEVEL_4;
         }
      }

      else if ( m_eState == auton04::eState::STATE_DROP_AT_LEVEL_4)
      {
         // printf( "Autonomous_04 - Drop At Level 4 State.\n" );

         m_Elevator.Execute();

         if(m_Elevator.IsIdle())
         {
            m_eState = auton04::eState::STATE_DONE;
            // printf("Elevator Done\n");
         }
      }

      // *------------*
      // * Done State *
      // *------------*

      else if ( m_eState == auton04::eState::STATE_DONE )
      {

      }
   }

   else
   {
      printf( "Autonomous_06 - Null Robot I/O Pointer Encountered\n" );
   }
}
