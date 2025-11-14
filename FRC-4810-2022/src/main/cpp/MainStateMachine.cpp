//---------------------------------------------------------------------------
//
// MainStateMachine.cpp - Main State Machine Class Implementation
//
//---------------------------------------------------------------------------

#include <iostream>
#include "MainStateMachine.h"          // Main State Machine class definition
#include <frc/smartdashboard/SmartDashboard.h>
#include <string.h>

MainStateMachine::MainStateMachine()
{
   // printf( "Enter Main State Machine Constructor\n" );

	// Initialize Class Member Variables

   m_pRobotIO = nullptr;

   m_eState = RobotMain::eState::STATE_START;

   // printf( "Exit Main State Machine Constructor\n" );
}

//-------------------------------------------------------------------

void MainStateMachine::Initialize(
   RobotIO *p_pRobotIO )
{
   // printf( ">>> Enter - MainStateMachine::Initialize\n" );

   // Save a pointer to the robot I/O object, and pass the pointer to
   // the individual state machines so they can save it as well.

   m_pRobotIO = p_pRobotIO;

   m_DrivetrainStateMachine.Initialize( p_pRobotIO );
   m_IntakeStateMachine.Initialize( p_pRobotIO );
   m_MagazineStateMachine.Initialize( p_pRobotIO );
   m_ShooterStateMachine.Initialize( p_pRobotIO );
   m_ClimbStateMachine.Initialize( p_pRobotIO);
}

//-------------------------------------------------------------------
//-------------------------------------------------------------------

void MainStateMachine::Execute()
{
   // printf( ">>> Enter - MainStateMachine::Execute\n" );

   // Verify that the pointer to the robot I/O instance is not null.
   // Attempting to use the pointer if it is null will crash the program.

   if ( m_pRobotIO != nullptr )
   {
      // *-------------*
      // * Start State *
      // *-------------*

      // There is currently nothing to be done to transition from the
      // Start State, so immediately transition to the Idle State.

      if ( m_eState == RobotMain::eState::STATE_START )
      {
         printf( "Main - Enter Start State - JJB\n" );

         m_eState = RobotMain::eState::STATE_IDLE;

         // printf( "Main - Entering Idle State\n" );
      }

      // *------------*
      // * Idle State *
      // *------------*

      // Look for triggers for operations that are mutually exclusive (i.e.
      // cannot happen simultaneously because they use the same hardware).

      else if ( m_eState == RobotMain::eState::STATE_IDLE )
      {
         // printf( "Main - Enter Idle State\n" );

         // *-------------------------------------------------*
         // * Intake Lower Start - Driver Left Bumper Pressed *
         // *-------------------------------------------------*

         // If the "Left Bumper Button Pressed" event was received, call
         // the intake state machine to lower the intake.  If the intake
         // has started lowering and is not complete, then advance to the
         // "Intake On" state and wait for the opperation to finish.
         // Otherwise, if the intake is already lowered, then stay in the
         // "Idle State".

         if ( m_pRobotIO->m_DriveController.GetLeftBumperPressed() == true )
         {
            // printf( ">>> DriveController LeftBumperPressed\n" );

            m_IntakeStateMachine.Lower();
            m_eState = RobotMain::eState::STATE_INTAKE_ON;
         }

         // *--------------------------------------------------*
         // * Intake Raise Start - Driver Right Bumper Pressed *
         // *--------------------------------------------------*

         else if (  m_pRobotIO->m_DriveController.GetRightBumperPressed() == true )
         {
            // printf( ">>> DriveController RightBumperPressed\n" );

            m_IntakeStateMachine.Raise();
            m_eState = RobotMain::eState::STATE_INTAKE_ON;
         }

         // *---------------------------------------------------*
         // * Run Intake Inbound - Driver Right Trigger Pressed *
         // *---------------------------------------------------*

         else if ( m_pRobotIO->m_DriveController.GetRightTriggerAxis() )
         {
            // printf( ">>> DriveController RightTriggerAxisPressed\n" );

            m_IntakeStateMachine.RunIn();
            m_eState = RobotMain::eState::STATE_INTAKE_ON;
         }

         // *---------------------------------------------------*
         // * Run Intake Outbound - Driver Left Trigger Pressed *
         // *---------------------------------------------------*

         else if ( m_pRobotIO->m_DriveController.GetLeftTriggerAxis() )
         {
            // printf( ">>> DriveController LeftTriggerAxisPressed\n" );

            m_IntakeStateMachine.RunOut();
            m_eState = RobotMain::eState::STATE_INTAKE_ON;
         }

         // *-------------------------------------------------------*
         // * Run Magazine Inbound - Operator Right Trigger Pressed *
         // *-------------------------------------------------------*

         else if ( m_pRobotIO->m_OperatorController.GetRightTriggerAxis() )
         {
            // printf( ">>> OperatorController RightTriggerAxis Pressed\n" );

            m_MagazineStateMachine.RunIn();
            m_eState = RobotMain::eState::STATE_MAGAZINE_ON;
         }

         // *-------------------------------------------------------*
         // * Run Magazine Outbound - Operator Left Trigger Pressed *
         // *-------------------------------------------------------*

         else if ( m_pRobotIO->m_OperatorController.GetLeftTriggerAxis() )
         {
            // printf( ">>> OperatorController RightTriggerAxis Pressed\n" );

            m_MagazineStateMachine.RunOut();
            m_eState = RobotMain::eState::STATE_MAGAZINE_ON;
         }

         // *----------------------------------------------------*
         // * Turn On Shooter (High) - Operator Y Button Pressed *
         // *----------------------------------------------------*

         //-JJB - Note: Do we need to one-shot the shoot button so that the
         // driver has to release the button before shooting again?

         else if ( m_pRobotIO->m_OperatorController.GetYButtonPressed() == true )
         {
            // printf( ">>> OperatorController GetYButtonPressed\n" );

            m_ShooterStateMachine.ShootHigh();
            m_eState = RobotMain::eState::STATE_SHOOTING;
         }

         // *---------------------------------------------------*
         // * Turn On Shooter (Low) - Operator A Button Pressed *
         // *---------------------------------------------------*

         else if ( m_pRobotIO->m_OperatorController.GetAButtonPressed() == true )
         {
            // printf( ">>> OperatorController GetAButtonPressed\n" );

            m_ShooterStateMachine.ShootLow();
            m_eState = RobotMain::eState::STATE_SHOOTING;
         }

         // *--------------------------------------------------*
         // * Climb Lower Start - Operator Left Bumper Pressed *
         // *--------------------------------------------------*

         if ( m_pRobotIO->m_OperatorController.GetLeftBumperPressed() == true )
         {
            // printf( ">>> OperatorController LeftBumperPressed\n" );

            m_ClimbStateMachine.Lower();
            m_eState = RobotMain::eState::STATE_CLIMB_ON;
         }

         // *---------------------------------------------------*
         // * Climb Raise Start - Operator Right Bumper Pressed *
         // *---------------------------------------------------*

         if ( m_pRobotIO->m_OperatorController.GetRightBumperPressed() == true )
         {
            // printf( ">>> OperatorController RightBumperPressed\n" );

            m_ClimbStateMachine.Raise();
            m_eState = RobotMain::eState::STATE_CLIMB_ON;
         }

         // *-----------------------------------------------*
         // * Climb Cycle Start - Operator X Button Pressed *
         // *-----------------------------------------------*

         else if ( m_pRobotIO->m_OperatorController.GetXButtonPressed() == true )
         {
            printf( ">>> OperatorController X Button Pressed\n" );

            m_eState = RobotMain::eState::STATE_CLIMB_CYCLE_ON;
         }
      }

      // *-----------------*
      // * Intake On State *
      // *-----------------*

      // The intake is performing an operation.  Remain in this state
      // until the inkate has completed the operation.

      else if ( m_eState == RobotMain::eState::STATE_INTAKE_ON )
      {
         // https://docs.wpilib.org/en/stable/docs/software/basic-programming/joystick.html
         // You will usually want to use the pressed and released methods
         // to respond to button input.  These will return true if the
         // button has been activated since the last check.  This is
         // helpful for taking an action once when the event occurs but
         // not having to continuously do it while the button is held
         // down.

         // Call these here to "eat" any events that occur while
         // processing the intake commands.  This avoids events
         // being "Queued Up".

         m_pRobotIO->m_DriveController.GetLeftBumperPressed();
         m_pRobotIO->m_DriveController.GetRightBumperPressed();

         if ( ( m_IntakeStateMachine.IsRunningIn() ) &&
              ( m_pRobotIO->m_DriveController.GetRightTriggerAxis() == (double)0.0 ) )
         {
            m_IntakeStateMachine.Stop();
         }

         m_IntakeStateMachine.Execute();

         if ( m_IntakeStateMachine.IsOff() )
         {
            m_eState = RobotMain::eState::STATE_IDLE;
         }
      }

      // *-------------------*
      // * Magazine On State *
      // *-------------------*

      else if ( m_eState == RobotMain::eState::STATE_MAGAZINE_ON )
      {
         // printf( "Main - Enter Magazine On State\n" );

         m_MagazineStateMachine.Execute();

         // When the magazine state machine goes to the "Off State", return to
         // the Idle state.

         if ( m_MagazineStateMachine.IsOff() )
         {
            m_eState = RobotMain::eState::STATE_IDLE;
         }
      }

      // *----------------*
      // * Shooting State *
      // *----------------*

      else if ( m_eState == RobotMain::eState::STATE_SHOOTING )
      {
         // printf( "Main - Enter Shooting State\n" );

         m_ShooterStateMachine.Execute();

         // When ths shooter state machine completes it's cycle, return to
         // the Idle state.

         if ( m_ShooterStateMachine.IsOff() )
         {
            m_eState = RobotMain::eState::STATE_IDLE;
         }
      }

      // *-------------*
      // * Climb State *
      // *-------------*

      else if ( m_eState == RobotMain::eState::STATE_CLIMB_ON )
      {
         // printf( "Main - Enter Shooting State\n" );

         m_ClimbStateMachine.Execute();

         // When the climb state machine completes it's cycle, return to
         // the Idle state.

         if ( m_ClimbStateMachine.IsOff() )
         {
            m_eState = RobotMain::eState::STATE_IDLE;
         }
      }

      // *-------------------*
      // * Climb Cycle State *
      // *-------------------*

      else if ( m_eState == RobotMain::eState::STATE_CLIMB_CYCLE_ON )
      {
         // printf( "Main - Enter Climb Cycle On State\n" );

         // *-----------------------------------------------*
         // * Climb Cycle Abort - Operator B Button Pressed *
         // *-----------------------------------------------*

         if ( m_pRobotIO->m_OperatorController.GetBButtonPressed() == true )
         {
            // printf( ">>> Operator Climb Cycle Abort Pressed\n" );
         }

         else
         {
            // printf( "Main - Climb Cycle Execution\n" );
         }

         m_eState = RobotMain::eState::STATE_IDLE;
      }

//-JJB - Removing these for now, since we could wind up here and lock up the robot
//      // *-------------*
//      // * Error State *
//      // *-------------*
//
//      else if ( m_eState == RobotMain::eState::STATE_ERROR )
//      {
//         printf( "Main - Magazine Index State\n" );
//         // Error Handling Goes Here.
//      }
//
//      // *---------------*
//      // * Invalid State *
//      // *---------------*
//
//      // An undefined state was encountered.  Typically this indicates that
//      // there is a error with the state machine that needs to be corrected
//
//      else
//      {
//         printf( "Main - Invalid State Encountered\n" );
//
//         // Logic for the state goes here.
//         // Transition to the error state.
//
//         m_eState = RobotMain::eState::STATE_ERROR;
//      }

      // *-----------------------------*
      // * Non-Simultaneous Operations *
      // *-----------------------------*

      // Call the execute methods of the non-simultanous operations.

//-JJB - Test..
//      printf( "GetRightX Value:[%lf]\n", m_pRobotIO->m_DriveController.GetRightX() );
//      printf( "GetLeftY Value:[%lf]\n", m_pRobotIO->m_DriveController.GetLeftY() );

      double dForward = -.4 * m_pRobotIO->m_DriveController.GetRightX(); /* positive is right */   
      double dRotation = -.4 * m_pRobotIO->m_DriveController.GetLeftY(); /* positive is forward */ 
      //**Correction - Negative is forward -GMS

      m_DrivetrainStateMachine.Execute( dForward, dRotation );
   }

   else
   {
//-JJB - Issue error here...
   }
}
