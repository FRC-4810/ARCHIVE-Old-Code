//---------------------------------------------------------------------------
//
// MainStateMachine.cpp - Main State Machine Class Implementation
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 10-Jan-24    JJB     Initial Version.
//
//---------------------------------------------------------------------------

#include "MainStateMachine.h"          // Main State Machine class definition

MainStateMachine::MainStateMachine()
{
   // printf( "Enter Main State Machine Constructor\n" );

	// Initialize Class Member Variables

   m_pRobotIO = nullptr;
   m_eState = RobotMain::eState::STATE_START;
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
   m_Arm.Initialize( p_pRobotIO );
   m_Intake.Initialize( p_pRobotIO );
   m_Shooter.Initialize( p_pRobotIO );

   m_AutoShooter.Initialize( p_pRobotIO );

   m_pRobotIO->m_DifferentialDrive.SetSafetyEnabled( false );

   // printf( ">>> MainStateMachine::Initialize - Resetting Encoders\n" );
   m_pRobotIO->ResetEncoders();
}

//-------------------------------------------------------------------

// Update the status of all object instances associated with this class.

void MainStateMachine::UpdateStatus()
{
   // printf( ">>> Enter/Exit - MainStateMachine::Update\n" );
}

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
         // printf( "Main - Enter Start State\n" );

         // Call the subsystem execute methods to allow them to advance
         // through the idle and start states.

         m_Arm.Execute();
         m_Intake.Execute();
         m_Shooter.Execute();

         m_AutoShooter.Execute();

         // printf( "Main - Advancing To Idle State\n" );
         m_eState = RobotMain::eState::STATE_IDLE;
      }

      // *------------*
      // * Idle State *
      // *------------*

      // Look for triggers for operations that are mutually exclusive (i.e.
      // cannot happen simultaneously because they use the same hardware).

      else if ( m_eState == RobotMain::eState::STATE_IDLE )
      {
         // printf( "Main - Enter Idle State\n" );

         // *---------------------------------------*
         // * Operator Y Button Pressed - Lower Arm *
         // *---------------------------------------*

         if ( m_pRobotIO->m_OperatorController.GetYButton() == true )
         {
            // printf( "\n>>> OperatorController GetYButtonPressed\n" );

            // Set the arm command, call the execute method to initiate
            // the command, and advance to the arm active state.

            m_Arm.ManualLower();
            m_Arm.Execute();
            // printf( "Main - Advancing To Arm Lowering State\n" );
            m_eState = RobotMain::eState::STATE_ARM_LOWERING;
         }

         // *---------------------------------------*
         // * Operator A Button Pressed - Raise Arm *
         // *---------------------------------------*

         else if ( m_pRobotIO->m_OperatorController.GetAButton() == true )
         {
            // printf( "\n>>> OperatorController GetAButtonPressed\n" );

            // Set the arm command, call the execute method to initiate
            // the command, and advance to the arm active state.

            m_Arm.ManualRaise();
            m_Arm.Execute();
            // printf( "Main - Advancing To Arm Raising State\n" );
            m_eState = RobotMain::eState::STATE_ARM_RAISING;
         }

         // *--------------------------------------------------*
         // * Driver Right Bumper Pressed - Run Intake Inbound *
         // *--------------------------------------------------*

//-JJB - 29-Feb-24 - Moving to Driver
//-JJB          else if ( m_pRobotIO->m_OperatorController.GetRightBumper() == true )
         else if ( m_pRobotIO->m_DriveController.GetRightBumper() == true )
         {
            // printf( ">>> OperatorController RightBumperPressed\n" );

            m_Intake.RunInbound();
            m_Intake.Execute();
            // printf( "Main - Advancing To Intake Running Inbound State\n" );
            m_eState = RobotMain::eState::STATE_INTAKE_RUNNING_INBOUND;
         }

         // *--------------------------------------------------*
         // * Driver Left Bumper Pressed - Run Intake Outbound *
         // *--------------------------------------------------*

//-JJB - 29-Feb-24 - Moving to Driver
//-JJB          else if ( m_pRobotIO->m_OperatorController.GetLeftBumper() == true )
         else if ( m_pRobotIO->m_DriveController.GetLeftBumper() == true )
         {
            // printf( ">>> OperatorController RightLeftPressed\n" );

            m_Intake.RunOutbound();
            m_Intake.Execute();
            // printf( "Main - Advancing To Intake Running Outbound State\n" );
            m_eState = RobotMain::eState::STATE_INTAKE_RUNNING_OUTBOUND;
         }

         // *---------------------------------------------------*
         // * Operator Right Trigger Pressed - Shoot At Speaker *
         // *---------------------------------------------------*

         // Note: The trigger returns a value in the range of [0, 1]. The
         // trigger in this case is simply used as a button to invoke a
         // shooting command.  Therefore, reading a non-zero value from
         // trigger is considered a button press.

         else if ( m_pRobotIO->m_OperatorController.GetRightTriggerAxis() != (double)0.0 )
         {
            // printf( ">>> OperatorController RightTriggerAxis Pressed\n" );

            m_Shooter.ShootAtSpeaker();
            m_Shooter.Execute();
            // printf( "Main - Advancing To Shooter Shooting State\n" );
            m_eState = RobotMain::eState::STATE_MANUAL_SHOOTING;
         }

         // *----------------------------------------------*
         // * Operator Left Trigger Pressed - Shoot At Amp *
         // *-----------------------------------------s-----*

         // Note: The trigger returns a value in the range of [0, 1]. The
         // trigger in this case is simply used as a button to invoke a
         // shooting command.  Therefore, reading a non-zero value from
         // trigger is considered a button press.

         else if ( m_pRobotIO->m_OperatorController.GetLeftTriggerAxis() != (double)0.0 )
         {
            // printf( ">>> OperatorController LeftTriggerAxis Pressed\n" );

            m_Shooter.ShootAtAmp();
            m_Shooter.Execute();
            // printf( "Main - Advancing To Shooter Shooting State\n" );
            m_eState = RobotMain::eState::STATE_MANUAL_SHOOTING;
         }

         // *-------------------------------------------------------------------------*
         // * Operator Right Trigger Pressed - Automatic (One-Touch) Shoot At Speaker *
         // *-------------------------------------------------------------------------*

         // Note: The trigger returns a value in the range of [0, 1]. The
         // trigger in this case is simply used as a button to invoke a
         // shooting command.  Therefore, reading a non-zero value from
         // trigger is considered a button press.

//-JJB - 29-Feb-24 - Moving to Operator
//-JJB          else if ( m_pRobotIO->m_DriveController.GetRightTriggerAxis() != (double)0.0 )
         else if ( m_pRobotIO->m_OperatorController.GetRightBumper() != (double)0.0 )
         {
            // printf( ">>> DriveController RightTriggerAxis Pressed\n" );

            m_AutoShooter.ShootAtSpeaker();
            m_AutoShooter.Execute();
            // printf( "Main - Advancing To Automatic Shooting State\n" );
            m_eState = RobotMain::eState::STATE_AUTO_SHOOTING;
         }

         // *--------------------------------------------------------------------*
         // * Operator Left Trigger Pressed - Automatic (One-Touch) Shoot At Amp *
         // *--------------------------------------------------------------------*

         // Note: The trigger returns a value in the range of [0, 1]. The
         // trigger in this case is simply used as a button to invoke a
         // shooting command.  Therefore, reading a non-zero value from
         // trigger is considered a button press.

//-JJB - 29-Feb-24 - Moving to Operator
//-JJB          else if ( m_pRobotIO->m_DriveController.GetLeftTriggerAxis() != (double)0.0 )
         else if ( m_pRobotIO->m_OperatorController.GetLeftBumper() != (double)0.0 )
         {
            // printf( ">>> DriveController LeftTriggerAxis Pressed\n" );

            m_AutoShooter.ShootAtAmp();
            m_AutoShooter.Execute();
            // printf( "Main - Advancing To Automatic Shooting State\n" );
            m_eState = RobotMain::eState::STATE_AUTO_SHOOTING;
         }
      }

      // *---------------------------*
      // * Arm Lowering Active State *
      // *---------------------------*

      // The arm is performing an operation.  Remain in this state
      // until the arm has completed the operation (The arm has returned
      // to the idle state), or the operator has released the button.

      else if ( m_eState == RobotMain::eState::STATE_ARM_LOWERING )
      {
         // Read the value of the Y button on the operator controller.

         if ( ( m_pRobotIO->m_OperatorController.GetYButton() == false ) )
         {
            // printf( "Main - Arm Lowering Stop\n" );
            m_Arm.Stop();
         }

         m_Arm.Execute();

         if ( m_Arm.IsIdle() )
         {
            // printf( "Main - Returning To Idle State\n" );
            m_eState = RobotMain::eState::STATE_IDLE;
         }
      }

      // *--------------------------*
      // * Arm Raising Active State *
      // *--------------------------*

      // The arm is performing an operation.  Remain in this state
      // until the arm has completed the operation (The arm has returned
      // to the idle state), or the operator has released the button.

      else if ( m_eState == RobotMain::eState::STATE_ARM_RAISING )
      {
         // Read the value of the A button on the operator controller.

         if ( ( m_pRobotIO->m_OperatorController.GetAButton() == false ) )
         {
            // printf( "Main - Arm Raising Stop\n" );
            m_Arm.Stop();
         }

         m_Arm.Execute();

         if ( m_Arm.IsIdle() )
         {
            // printf( "Main - Returning To Idle State\n" );
            m_eState = RobotMain::eState::STATE_IDLE;
         }
      }

      // *------------------------------*
      // * Intake Running Inbound State *
      // *------------------------------*

      // The intake is performing an operation.  Remain in this state
      // until the operation has completed (The intake has returned to the
      // idle state), or the operator has released the trigger.

      else if ( m_eState == RobotMain::eState::STATE_INTAKE_RUNNING_INBOUND )
      {
//-JJB - 29-Feb-24 - Moving to Driver
//-JJB          if ( m_pRobotIO->m_OperatorController.GetRightBumper() == false )
         if ( m_pRobotIO->m_DriveController.GetRightBumper() == false )
         {
            m_Intake.Stop();
         }

         m_Intake.Execute();

         if ( m_Intake.IsIdle() )
         {
            // printf( "Main - Returning To Idle State\n" );
            m_eState = RobotMain::eState::STATE_IDLE;
         }
      }

      // *-------------------------------*
      // * Intake Running Outbound State *
      // *-------------------------------*

      // The intake is performing an operation.  Remain in this state
      // until the operation has completed (The intake has returned to the
      // idle state), or the operator has released the trigger.

      else if ( m_eState == RobotMain::eState::STATE_INTAKE_RUNNING_OUTBOUND )
      {
//-JJB - 29-Feb-24 - Moving to Driver
//-JJB          if ( m_pRobotIO->m_OperatorController.GetLeftBumper() == false )
         if ( m_pRobotIO->m_DriveController.GetLeftBumper() == false )
         {
            m_Intake.Stop();
         }

         m_Intake.Execute();

         if ( m_Intake.IsIdle() )
         {
            // printf( "Main - Returning To Idle State\n" );
            m_eState = RobotMain::eState::STATE_IDLE;
         }
      }

      // *-----------------------*
      // * Manual Shooting State *
      // *-----------------------*

      // The shooter is performing an operation.  Remain in this state
      // until the operation has completed (The intake has returned to the
      // idle state), or the operator has released the trigger.

      else if ( m_eState == RobotMain::eState::STATE_MANUAL_SHOOTING )
      {
         m_Shooter.Execute();

         if ( m_Shooter.IsIdle() )
         {
            // printf( "Main - Returning To Idle State\n" );
            m_eState = RobotMain::eState::STATE_IDLE;
         }
      }

      // *--------------------------*
      // * Automatic Shooting State *
      // *--------------------------*

      // The shooter is performing an operation.  Remain in this state
      // until the operation has completed (The intake has returned to the
      // idle state), or the operator has released the trigger.

      else if ( m_eState == RobotMain::eState::STATE_AUTO_SHOOTING )
      {
         m_AutoShooter.Execute();

         if ( m_AutoShooter.IsIdle() )
         {
            // printf( "Main - Returning To Idle State\n" );
            m_eState = RobotMain::eState::STATE_IDLE;
         }
      }

//-JJB - Removing this for now, since we could wind up here and lock up the robot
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
      // *---------------*
      // * Invalid State *
      // *---------------*

      // An undefined state was encountered.  Typically this indicates that
      // there is a error with the state machine that needs to be corrected

      else
      {
         // printf( "Main - Invalid State Encountered\n" );

//         // Logic for the state goes here.
//         // Transition to the error state.
//         m_eState = RobotMain::eState::STATE_ERROR;
      }

      // *-------------------------*
      // * Asynchronous Operations *
      // *-------------------------*

      // Call the execute methods of the Asynchronous operations.

//-JJB - Test..
//      printf( "GetRightX Value:[%lf]\n", m_pRobotIO->m_DriveController.GetRightX() );
//      printf( "GetLeftY Value:[%lf]\n", m_pRobotIO->m_DriveController.GetLeftY() );

//-JJB - These speeds should be constants in the header file.
      double dRotation = -.6 * m_pRobotIO->m_DriveController.GetRightX(); // Positive is right
      double dSpeed = -.75 * m_pRobotIO->m_DriveController.GetLeftY(); // Positive is forward

      m_DrivetrainStateMachine.Execute(
         dRotation,                    // Rotation (CW/CCW) rate value
         dSpeed );                     // Speed (Forward/Backward) value
   }

   else
   {
      printf( "Main - Null Robot I/O Pointer Encountered\n" );
   }
}
