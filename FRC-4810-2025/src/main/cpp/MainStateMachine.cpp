//---------------------------------------------------------------------------
//
// MainStateMachine.cpp - Main State Machine Class Implementation.
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 16-Feb-25    JJB     Initial Version.
//
//---------------------------------------------------------------------------
//
//==================================================================
//-JJB https://docs.wpilib.org/en/stable/docs/software/basic-programming/coordinate-system.html
// WPILib Coordinate System (North - West - Up - (NWU) are positive values
// Axis Rotation follows the right hand rule in the positive directions (NWU).
// When viewed with each positive axis pointing toward you,
// counter-clockwise (CCW) is a positive value and clockwise (CW)
// is a negative value.
//
// In most cases in WPILib programming, 0 degrees is aligned with the positive X axis,
// and 180 degrees is aligned with the negative X axis. CCW rotation is positive, so
// 90 degrees is aligned with the positive Y axis, and -90 degrees is aligned with
// the negative Y axis.
//
// The range is (-180, 180], meaning it is exclusive of -180° and
// inclusive of 180 degrees.
//
//                0
//                X+
//                ^
//                |
//       90 Y+ <--+--> Y- -90
//                |
//                v
//                X-
//               180
//==================================================================
// Joysticks, including the sticks on controllers, don’t use the
// same NWU coordinate system. They use the NED (North-East-Down)
// convention, where the positive X axis points ahead, the positive
// Y axis points right, and the positive Z axis points down. When
// viewed with each positive axis pointing toward you,
// counter-clockwise (CCW) is a positive value and clockwise (CW)
// is a negative value.
//
//                X+
//                ^
//                |
//          Y- <--+--> Y+
//                |
//                v
//                X-
//
// Joystick input values are rotations around an axis, not
// translations. This means:
// - Pushing forward on the joystick (toward the positive X axis)
//   is a CW rotation around the Y axis, giving a negative Y value.
// 
// - Pushing to the right (toward the positive Y axis) is a CCW
//   rotation around the X axis, giving a positive X value.
// 
// - Twisting the joystick CW (toward the positive Y axis) is a
//   CCW rotation around the Z axis, giving a positive Z value.
//==================================================================
// https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/wpilibj/XboxController.html
// https://forums.firstinspires.org/forum/general-discussions/first-programs/first-robotics-competition/competition-discussion/programming-aa/java-ad/80548-getting-joystick-axis-value-java-wpi-usb-xbox-360-controller
//
// Both Left and Right Joysticks (Sides) on the Controller.
//
// Pushing forward on the joystick (X+) produces a negative Y value.
//    (it is a CW rotation around the Y axis)
//
// double leftYJoystickYValue = m_pRobotIO->m_DriveController.GetLeftY();
//
// Pushing right on the joystick (Y+) produces a positive X value.
//    (it is a CCW rotation around the X axis)
//
// double leftXJoystickXValue = m_pRobotIO->m_DriveController.GetLeftX();
//==================================================================

#include "MainStateMachine.h"          // Main State Machine class definition

MainStateMachine::MainStateMachine()
{
   // printf( "Enter Main State Machine Constructor\n" );

	// Initialize Class Member Variables

   m_pRobotIO = nullptr;
   m_eState = RobotMain::eState::STATE_START;

   m_eDriveState = RobotMain::eDriveState::STATE_NORMAL; //Default to normal drive state
}

//-------------------------------------------------------------------

void MainStateMachine::Initialize(
   RobotIO *p_pRobotIO )
{
   // printf( ">>> Enter - MainStateMachine::Initialize\n" );

   // Save a pointer to the robot I/O object, and pass the pointer to
   // the individual state machines so they can save it as well.

   m_pRobotIO = p_pRobotIO;

   m_Drivetrain.Initialize( p_pRobotIO );
   m_Elevator.Initialize( p_pRobotIO );
   m_Intake.Initialize( p_pRobotIO );
   m_Climb.Initialize( p_pRobotIO );
   m_LimelightAlign.Initialize( p_pRobotIO, &m_Drivetrain );
}

//-------------------------------------------------------------------

// Update the status of all object instances associated with this class.

void MainStateMachine::UpdateStatus()
{
   m_Elevator.UpdateStatus();
   m_Intake.UpdateStatus();
   m_Climb.UpdateStatus();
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

         m_Elevator.Execute();
         m_Intake.Execute();
         m_Climb.Execute();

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
         // *------------------------------------------------------*
         // * Driver Y Button Pressed - Raise Climb (Run Motor In) *
         // *------------------------------------------------------*

         if ( m_pRobotIO->m_DriveController.GetYButton() == true )
         {
            printf( "\n\n>>> Main - Drive Controller - Raise Climb (Run Motor In)\n" );

            m_Climb.ManualRaise();
            m_Climb.Execute();

            printf( "Main - Advancing To Climb Raising State\n" );
            m_eState = RobotMain::eState::STATE_MANUAL_CLIMB_RAISING;
         }

         // *-------------------------------------------------------*
         // * Driver A Button Pressed - Lower Climb (Run Motor Out) *
         // *-------------------------------------------------------*

         if ( m_pRobotIO->m_DriveController.GetAButton() == true )
         {
            printf( "\n\n>>> Main - Drive Controller - Lower Climb (Run Motor Out)\n" );

            m_Climb.ManualLower();
            m_Climb.Execute();

            printf( "Main - Advancing To Climb Lowering State\n" );
            m_eState = RobotMain::eState::STATE_MANUAL_CLIMB_LOWERING;
         }

         // *-------------------------------------------------------*
         // * Operator Right Joystick Forward - Manual Raise Intake *
         // *-------------------------------------------------------*

         // Pushing forward on the joystick (X+) produces a negative Y
         // value.  Value Range [0,-1].

         if ( m_pRobotIO->m_OperatorController.GetRightY() <
                 RobotMain::SETPOINT_RIGHT_JOYSTICK_FORWARD_UPPER_THRESHOLD )
         {
            // printf( "\n\n>>> Main - Operator Controller - Manual Raise Intake\n" );

            m_Intake.ManualRaise();
            m_Intake.Execute();

            // printf( "Main - Advancing To Manual Intake Raising State\n" );
            m_eState = RobotMain::eState::STATE_MANUAL_INTAKE_RAISING;
         }

         // *-------------------------------------------------------*
         // * Operator Right Joystick Backward - Lower Raise Intake *
         // *-------------------------------------------------------*

         // Pulling backward on the joystick (X-) produces a positive Y
         // value.  Value Range [0,-1].

         if ( m_pRobotIO->m_OperatorController.GetRightY() >
                 RobotMain::SETPOINT_RIGHT_JOYSTICK_BACKWARD_UPPER_THRESHOLD )
         {
            // printf( "\n\n>>> Main - Operator Controller - Manual Lower Intake\n" );

            m_Intake.ManualLower();
            m_Intake.Execute();

            // printf( "Main - Advancing To Intake Lowering State\n" );
            m_eState = RobotMain::eState::STATE_MANUAL_INTAKE_LOWERING;
         }

         // *--------------------------------------------------------*
         // * Operator Left Joystick Forward - Manual Raise Elevator *
         // *--------------------------------------------------------*

         // Pushing forward on the joystick (X+) produces a negative Y
         // value.  Value Range [0,-1].

         if ( m_pRobotIO->m_OperatorController.GetLeftY() <
                 RobotMain::SETPOINT_LEFT_JOYSTICK_FORWARD_UPPER_THRESHOLD )
         {
            // printf( "\n>>> Main - Operator Controller - Manual Raise Elevator\n" );

            m_Elevator.ManualRaise();
            m_Elevator.Execute();

            // printf( "Main - Advancing To Elevator Raising State\n" );
            m_eState = RobotMain::eState::STATE_MANUAL_ELEVATOR_RAISING;
         }

         // *---------------------------------------------------------*
         // * Operator Left Joystick Backward - Manual Lower Elevator *
         // *---------------------------------------------------------*

         // Pulling backward on the joystick (X-) produces a positive Y
         // value.

         if ( m_pRobotIO->m_OperatorController.GetLeftY() >
                 RobotMain::SETPOINT_LEFT_JOYSTICK_BACKWARD_UPPER_THRESHOLD )
         {
            // printf( "\n>>> Operator Controller - Manual Lower Elevator\n" );

            m_Elevator.ManualLower();
            m_Elevator.Execute();

            // printf( "Main - Advancing To Elevator Lowering State\n" );
            m_eState = RobotMain::eState::STATE_MANUAL_ELEVATOR_LOWERING;
         }

         // *-------------------------------------------------------*
         // * Operator Left Joystick Button Pressed - Home Elevator *
         // *-------------------------------------------------------*

         if ( m_pRobotIO->m_OperatorController.GetLeftStickButton() == true )
         {
            // printf( "\n\n>>> Main - Operator Controller - Home Elevator\n" );

            m_Elevator.Home();
            m_Elevator.Execute();

            // printf( "Main - Advancing To Elevator Homing State\n" );
            m_eState = RobotMain::eState::STATE_ELEVATOR_HOMING;
         }

         // *--------------------------------------------------*
         // * Operator A Button Pressed - Manual Chute Release *
         // *--------------------------------------------------*

         if ( m_pRobotIO->m_OperatorController.GetAButton() == true )
         {
            // printf( "\n>>> Main - Operator Controller - Manual Chute Release\n" );

            m_Elevator.ChuteRelease();
            m_Elevator.Execute();

            // printf( "Main - Advancing To Elevator Chute Releasing State\n" );
            m_eState = RobotMain::eState::STATE_MANUAL_ELEVATOR_RELEASING;
         }

         // *-----------------------------------------------------------*
         // * Operator X Button Pressed - Elevator Auto Drop At Level 2 *
         // *-----------------------------------------------------------*

         if ( m_pRobotIO->m_OperatorController.GetXButton() == true )
         {
            // printf( "\n>>> Main - Operator Controller - Elevator Auto Drop At Level 2\n" );

            m_Elevator.AutoDropAtLevel2();
            m_Elevator.Execute();

            // printf( "Main - Advancing To Elevator Auto Drop State\n" );
            m_eState = RobotMain::eState::STATE_ELEVATOR_AUTO_DROPPING_AT_LEVEL;
         }

         // *-----------------------------------------------------------*
         // * Operator B Button Pressed - Elevator Auto Drop At Level 3 *
         // *-----------------------------------------------------------*

         if ( m_pRobotIO->m_OperatorController.GetBButton() == true )
         {
            // printf( "\n>>> Main - Operator Controller - Elevator Auto Drop At Level 3\n" );

            m_Elevator.AutoDropAtLevel3();
            m_Elevator.Execute();

            // printf( "Main - Advancing To Elevator Auto Drop State\n" );
            m_eState = RobotMain::eState::STATE_ELEVATOR_AUTO_DROPPING_AT_LEVEL;
         }

         // *-----------------------------------------------------------*
         // * Operator Y Button Pressed - Elevator Auto Drop At Level 4 *
         // *-----------------------------------------------------------*

         if ( m_pRobotIO->m_OperatorController.GetYButton() == true )
         {
            // printf( "\n>>> Main - Operator Controller - Elevator Auto Drop At Level 4\n" );

            m_Elevator.AutoDropAtLevel4();
            m_Elevator.Execute();

            // printf( "Main - Advancing To Elevator Auto Drop State\n" );
            m_eState = RobotMain::eState::STATE_ELEVATOR_AUTO_DROPPING_AT_LEVEL;
         }
      }

      // *===================================================================*
      // *                                                                   *
      // *                          Command States                           *
      // *                                                                   *
      // *===================================================================*

      // *------------------------------------*
      // * Manual Intake Raising Active State *
      // *------------------------------------*

      else if ( m_eState == RobotMain::eState::STATE_MANUAL_INTAKE_RAISING )
      {
         if ( m_pRobotIO->m_OperatorController.GetRightY() > 
                 RobotMain::SETPOINT_RIGHT_JOYSTICK_FORWARD_LOWER_THRESHOLD )
         {
            // printf( "Main - Manual Intake Raising Stop\n" );
            m_Intake.Stop();
         }

         m_Intake.Execute();

         if ( m_Intake.IsIdle() )
         {
            // printf( "Main - Returning To Idle State\n" );
            m_eState = RobotMain::eState::STATE_IDLE;
         }
      }

      // *-------------------------------------*
      // * Manual Intake Lowering Active State *
      // *-------------------------------------*

      else if ( m_eState == RobotMain::eState::STATE_MANUAL_INTAKE_LOWERING )
      {
         if ( m_pRobotIO->m_OperatorController.GetRightY() <
                 RobotMain::SETPOINT_RIGHT_JOYSTICK_BACKWARD_LOWER_THRESHOLD )
         {
            // printf( "Main - Manual Intake Lowering Stop\n" );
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
      // * Elevator Raising Active State *
      // *-------------------------------*

      // The elevator is performing an operation.  Remain in this state
      // until the elevator has completed the operation (The elevator
      // has returned to the idle state), or the operator has released
      // the button.

      else if ( m_eState == RobotMain::eState::STATE_MANUAL_ELEVATOR_RAISING )
      {
         // Read the value of the Y button on the operator controller.

         if ( m_pRobotIO->m_OperatorController.GetLeftY() > 
                 RobotMain::SETPOINT_LEFT_JOYSTICK_FORWARD_LOWER_THRESHOLD )
         {
            // printf( "Main - Elevator Raising Stop\n" );
            m_Elevator.Stop();
         }

         m_Elevator.Execute();

         if ( m_Elevator.IsIdle() )
         {
            // printf( "Main - Returning To Idle State\n" );
            m_eState = RobotMain::eState::STATE_IDLE;
         }
      }

      // *--------------------------------*
      // * Elevator Lowering Active State *
      // *--------------------------------*

      // The elevator is performing an operation.  Remain in this state
      // until the elevator has completed the operation (The elevator
      // has returned to the idle state), or the operator has released
      // the button.

      else if ( m_eState == RobotMain::eState::STATE_MANUAL_ELEVATOR_LOWERING )
      {
         // Read the value of the A button on the operator controller.

         if ( m_pRobotIO->m_OperatorController.GetLeftY() <
                 RobotMain::SETPOINT_LEFT_JOYSTICK_BACKWARD_LOWER_THRESHOLD )
         {
            // printf( "Main - Elevator Lowering \n" );
            m_Elevator.Stop();
         }

         m_Elevator.Execute();

         if ( m_Elevator.IsIdle())
         {
            // printf( "Main - Returning To Idle State\n" );
            m_eState = RobotMain::eState::STATE_IDLE;
         }
      }

      // *------------------------------*
      // * Elevator Homing Active State *
      // *------------------------------*

      // Look for Elevator Idle due to reaching limit or time out.

      else if ( m_eState == RobotMain::eState::STATE_ELEVATOR_HOMING )
      {
         // printf( "Main - Enter Elevator Homing State\n" );

         //-GMS - Start button while homing - abort
         if(m_pRobotIO->m_OperatorController.GetStartButtonPressed())
         {
            m_Elevator.Stop();
         }

         m_Elevator.Execute();

         if ( m_Elevator.IsIdle() )
         {
            // printf( "Main - Returning To Idle State\n" );
            m_eState = RobotMain::eState::STATE_IDLE;
         }
      }

      // *---------------------------------------*
      // * Elevator Chute Releasing Active State *
      // *---------------------------------------*

      else if ( m_eState == RobotMain::eState::STATE_MANUAL_ELEVATOR_RELEASING )
      {
         if ( m_pRobotIO->m_OperatorController.GetAButton() == false )
         {
            // printf( "Main - Elevator Chute Releasing Stop\n" );
            m_Elevator.Stop();
         }

         m_Elevator.Execute();

         if ( m_Elevator.IsIdle())
         {
            // printf( "Main - Returning To Idle State\n" );
            m_eState = RobotMain::eState::STATE_IDLE;
         }
      }

      // *-------------------------------------------------*
      // * Elevator Auto Dropping At Specified Level State *
      // *-------------------------------------------------*

      else if ( m_eState == RobotMain::eState::STATE_ELEVATOR_AUTO_DROPPING_AT_LEVEL )
      {
         // printf( "Main - Enter Elevator Auto Dropping At Specified Level State\n" );
         //-GMS - elevator Abort homing
         if(m_Elevator.IsHoming() && m_pRobotIO->m_OperatorController.GetStartButtonPressed())
         {
            m_Elevator.Stop();
         }

         m_Elevator.Execute();

         if ( m_Elevator.IsIdle() )
         {
            // printf( "Main - Returning To Idle State\n" );
            m_eState = RobotMain::eState::STATE_IDLE;
         }
      }

      // *----------------------------*
      // * Manual Climb Raising State *
      // *----------------------------*

      else if ( m_eState == RobotMain::eState::STATE_MANUAL_CLIMB_RAISING )
      {
         // printf( "Main - Enter Manual Climb Raising State\n" );

         if ( m_pRobotIO->m_DriveController.GetYButton() == false )
         {
            printf( "Main - Manual Climb Raising Stop\n" );
            m_Climb.Stop();
         }

         m_Climb.Execute();

         if ( m_Climb.IsIdle())
         {
            printf( "Main - Returning To Idle State\n" );
            m_eState = RobotMain::eState::STATE_IDLE;
         }
      }

      // *-----------------------------*
      // * Manual Climb Lowering State *
      // *-----------------------------*

      else if ( m_eState == RobotMain::eState::STATE_MANUAL_CLIMB_LOWERING )
      {
         // printf( "Main - Enter Manual Climb Lowering State\n" );

         if ( m_pRobotIO->m_DriveController.GetAButton() == false )
         {
            printf( "Main - Manual Climb Lowering Stop\n" );
            m_Climb.Stop();
         }

         m_Climb.Execute();

         if ( m_Climb.IsIdle())
         {
            printf( "Main - Returning To Idle State\n" );
            m_eState = RobotMain::eState::STATE_IDLE;
         }
      }

      // *-------------------------*
      // * Asynchronous Operations *
      // *-------------------------*

      // Call the execute methods of the Asynchronous operations.

      // *--------------------*
      // * Driving Operations *
      // *--------------------*

      // Driver control to toggle field relative. Useful if Gyro gets offset or disconnected.

      if ( m_pRobotIO->m_DriveController.GetStartButtonPressed() )
      {
         m_Drivetrain.ToggleFieldRelative();
      }
      if( m_pRobotIO->m_DriveController.GetBackButtonPressed() )
      {
         m_Drivetrain.ResetOdometry();
      }

      // If driver controller disconects, stop drivetrain and don't run anything else

      if ( ! m_pRobotIO->m_DriveController.IsConnected() )
      {
         m_Drivetrain.Execute(0, 0, 0);
      }
      else if(m_eDriveState == RobotMain::eDriveState::STATE_NORMAL) // Normal drive state/drive by joysticks
      {
      
         if(m_pRobotIO->m_DriveController.GetBButton())
         {
            m_Drivetrain.DriveBotRelative(0, 0.1, 0);
         }
         else if(m_pRobotIO->m_DriveController.GetXButton())
         {
            m_Drivetrain.DriveBotRelative(0, -0.1, 0);
         }
         else
         {
            m_Drivetrain.Execute(m_pRobotIO->m_DriveController.GetLeftY(), m_pRobotIO->m_DriveController.GetLeftX(), m_pRobotIO->m_DriveController.GetRightX());
         }

         // *--------------------------------*
         // * Driver Left Bumper - Reef Left *
         // *--------------------------------*
         if(m_pRobotIO->m_DriveController.GetLeftBumperButton())
         {
            m_LimelightAlign.ResetState();
            m_LimelightAlign.Reef();
            m_LimelightAlign.SetOffsetLeft();
            m_LimelightAlign.Execute();

            // printf("Enter Align Left\n");

            m_eDriveState = RobotMain::eDriveState::STATE_LIMELIGHT_ALIGN_LEFT;
         }

         // *----------------------------------*
         // * Driver Right Bumper - Reef Right *
         // *----------------------------------*
         else if(m_pRobotIO->m_DriveController.GetRightBumperButton())
         {
            m_LimelightAlign.ResetState();
            m_LimelightAlign.Reef();
            m_LimelightAlign.SetOffsetRight();
            m_LimelightAlign.Execute();

            // printf("Enter Align Right\n");

            m_eDriveState = RobotMain::eDriveState::STATE_LIMELIGHT_ALIGN_RIGHT;
         }

         // *-----------------------------------*
         // * Driver Left Trigger - Source Left *
         // *-----------------------------------*
         else if(m_pRobotIO->m_DriveController.GetLeftTriggerAxis() > 0.1)
         {
            //Check Alliance
            m_LimelightAlign.ResetState();
            m_LimelightAlign.SetStationRedLeft();
            m_LimelightAlign.Station();

            m_LimelightAlign.Execute();

            m_eDriveState = RobotMain::eDriveState::STATE_LIMELIGHT_ALIGN_LOADING_LEFT;
         }

         // *-------------------------------------*
         // * Driver Right Trigger - Source Right *
         // *-------------------------------------*
         else if(m_pRobotIO->m_DriveController.GetRightTriggerAxis() > 0.1)
         {
            //Check Alliance
            m_LimelightAlign.ResetState();
            m_LimelightAlign.SetStationRedRight();
            m_LimelightAlign.Station();

            m_LimelightAlign.Execute();

            m_eDriveState = RobotMain::eDriveState::STATE_LIMELIGHT_ALIGN_LOADING_RIGHT;
         }

      }

      // *****************************
      // * Limelight Reef Left State *
      // *****************************
      else if(m_eDriveState == RobotMain::eDriveState::STATE_LIMELIGHT_ALIGN_LEFT)
      {
         if(!(m_pRobotIO->m_DriveController.GetLeftBumperButton()))
         {
            m_Drivetrain.Execute(0, 0, 0);
            m_eDriveState = RobotMain::eDriveState::STATE_NORMAL;
            // printf("Exit Align Left\n");
         }
         else
         {
            m_LimelightAlign.Execute();
         }
      }

      // ******************************
      // * Limelight Reef Right State *
      // ******************************
      else if(m_eDriveState == RobotMain::eDriveState::STATE_LIMELIGHT_ALIGN_RIGHT)
      {
         if(!(m_pRobotIO->m_DriveController.GetRightBumperButton()))
         {
            m_Drivetrain.Execute(0, 0, 0);
            m_eDriveState = RobotMain::eDriveState::STATE_NORMAL;
            
            // printf("Exit Align Right\n");
         }
         else
         {
            m_LimelightAlign.Execute();
         }
      }

      // ********************************
      // * Limelight Station Left State *
      // ********************************
      else if(m_eDriveState == RobotMain::eDriveState::STATE_LIMELIGHT_ALIGN_LOADING_LEFT)
      {
         if(m_pRobotIO->m_DriveController.GetLeftTriggerAxis() < 0.1)
         {
            m_Drivetrain.Execute(0, 0, 0);
            m_eDriveState = RobotMain::eDriveState::STATE_NORMAL;
         }
         else
         {
            m_LimelightAlign.Execute();
         }
      }
      // *********************************
      // * Limelight Station Right State *
      // *********************************
      else if(m_eDriveState == RobotMain::eDriveState::STATE_LIMELIGHT_ALIGN_LOADING_RIGHT)
      {
         if(m_pRobotIO->m_DriveController.GetRightTriggerAxis() < 0.1)
         {
            
            m_Drivetrain.Execute(0, 0, 0);
            m_eDriveState = RobotMain::eDriveState::STATE_NORMAL;
         }
         else
         {
            m_LimelightAlign.Execute();
         }
      }
   }

   else
   {
      printf( "Main - Null Robot I/O Pointer Encountered\n" );
//-JJB - This should never happen after development is done. So probably don't need this.
//      frc::Alert alert{"Null Robot I/O Pointer Main State machine", frc::Alert::AlertType::kError};
//      alert.Set(true);
   }
}
