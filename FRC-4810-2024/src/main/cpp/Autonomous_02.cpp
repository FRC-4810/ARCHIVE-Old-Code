//---------------------------------------------------------------------------
//
// Autonomous_02.cpp - Autonomous State Machine Class Implementation
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 10-Jan-24    JJB     Initial Version.
//
//---------------------------------------------------------------------------

#include "Autonomous_02.h"             // Autonomous Routine #1 State
                                       //    Machine class definition

Autonomous_02::Autonomous_02()
{
   // printf( "Enter Autonomous Constructor\n" );

	// Initialize Class Member Variables

   m_pRobotIO = nullptr;
   m_eState = auton02::eState::STATE_START;

   m_pMoveTimer = new frc::Timer();
   m_pMoveTimer->Reset();
}

//-------------------------------------------------------------------

void Autonomous_02::Initialize(
   RobotIO *p_pRobotIO )
{
   // printf( ">>> Enter - Autonomous_02::Initialize\n" );

   // Save a pointer to the robot I/O object, and pass the pointer to
   // the individual state machines so they can save it as well.

   m_pRobotIO = p_pRobotIO;

   m_DrivetrainStateMachine.Initialize( p_pRobotIO );
   m_AutoShooter.Initialize( p_pRobotIO );
   m_Arm.Initialize( p_pRobotIO );
   m_Intake.Initialize( p_pRobotIO );

   // https://docs.wpilib.org/en/stable/docs/software/hardware-apis/motors/wpi-drive-classes.html
   // A watchdog is a Motor Safety timer.
   // Motor Safety is a mechanism in WPILib that takes the concept of a
   // watchdog and breaks it out into one watchdog for each individual
   // actuator. Note that this protection mechanism is in addition to the
   // System Watchdog which is controlled by the Network Communications
   // code and the FPGA and will disable all actuator outputs if it does
   // not receive a valid data packet for 125ms.

   // The purpose of the Motor Safety mechanism is the same as the purpose
   // of a watchdog timer, to disable mechanisms which may cause harm to
   // themselves, people or property if the code locks up and does not
   // properly update the actuator output. Motor Safety breaks this
   // concept out on a per actuator basis so that you can appropriately
   // determine where it is necessary and where it is not. 

   m_pRobotIO->m_DifferentialDrive.SetSafetyEnabled( false );

   // Set the state to the start state so Autonomous resets itself each
   // time the driver station moves to disabled.

   m_eState = auton02::eState::STATE_START;
}

//-------------------------------------------------------------------

// Update the status of all object instances associated with this class.

void Autonomous_02::UpdateStatus()
{
   // printf( ">>> Enter/Exit - Autonomous::Update\n" );
}

//-------------------------------------------------------------------

void Autonomous_02::Execute()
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

      if ( m_eState == auton02::eState::STATE_START )
      {
         // printf( ">>> Autonomous_02 - Enter Start State\n" );

         m_Arm.Home();
         m_Arm.Execute();
         // printf( ">>> Autonomous_02 - Advancing To Homing State\n" );
         m_eState = auton02::eState::STATE_HOMING;
      }

      // *--------------*
      // * Homing State *
      // *--------------*

      else if ( m_eState == auton02::eState::STATE_HOMING )
      {
         m_Arm.Execute();

         if ( m_Arm.IsIdle() )
         {
            m_AutoShooter.ShootAtSpeaker();
            m_AutoShooter.Execute();
            // printf( ">>> Autonomous_02 - Advancing To First Shot State\n" );
            m_eState = auton02::eState::STATE_FIRST_SHOT;
         }
      }

      // *------------------*
      // * First Shot State *
      // *------------------*

      else if ( m_eState == auton02::eState::STATE_FIRST_SHOT )
      {
         m_AutoShooter.Execute();

         if ( m_AutoShooter.IsIdle() )
         {
            m_Arm.Home();
            m_Arm.Execute();
            // printf( ">>> Autonomous_02 - Advancing To Homing 2 State.\n" );
            m_eState = auton02::eState::STATE_HOMING_02;
         }
      }

      // *--------------*
      // * Homing State *
      // *--------------*

      else if ( m_eState == auton02::eState::STATE_HOMING_02 )
      {
         m_Arm.Execute();

         if ( m_Arm.IsIdle() )
         {
            double dSpeed = auton02::SETPOINT_FIRST_MOVE_SPEED;
            double dRotation = 0.0;

            // Start The Intake.

            m_Intake.RunInbound();
            m_Intake.Execute();

            m_DrivetrainStateMachine.Execute(
               dRotation,              // Rotation (CW/CCW) rate value
               dSpeed );               // Speed (Forward/Backward) value

            // Set the move timer to the current time so that all timer
            // reads are relative to the time right now.

            m_pMoveTimer->Reset();
            m_pMoveTimer->Start();

            // printf( ">>> Autonomous_02 - Advancing To First Move State\n" );
            m_eState = auton02::eState::STATE_MOVE_01;
         }
      }

      // *-------------------------*
      // * First Move (Back) State *
      // *-------------------------*

      else if ( m_eState == auton02::eState::STATE_MOVE_01 )
      {
         // printf( ">>> Autonomous_02 - Enter Move 1 State\n" );

         // Note: Check the move termination criteria before calling the execute
         // method, so that the termination can be processed immediately.

         bool bOperationTimeout = false;
         units::time::second_t dCurrentTime = m_pMoveTimer->Get();
         // printf( ">>> Autonomous_02 - Move 1 Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)auton02::AUTON_MOVE_TIMEOUT )
         {
            bOperationTimeout = true;
            // printf( ">>> Autonomous_02 - Move 1 Timeout: [%f]\n", (double)dCurrentTime );
         }

         m_Intake.Execute();

         if ( bOperationTimeout )
         {
            // Stop the intake.

            m_Intake.Stop();
            m_Intake.Execute();

            m_DrivetrainStateMachine.Execute(
               0.0,                    // Rotation (CW/CCW) rate value
               0.0 );                  // Speed (Forward/Backward) value

            m_pMoveTimer->Stop();

            // Initiate Second Move.

            double dSpeed = auton02::SETPOINT_SECOND_MOVE_SPEED;
            double dRotation = 0.0;

            // Start The Intake.

            m_Intake.RunInbound();
            m_Intake.Execute();

            m_DrivetrainStateMachine.Execute(
               dRotation,              // Rotation (CW/CCW) rate value
               dSpeed );               // Speed (Forward/Backward) value

            // Set the move timer to the current time so that all timer
            // reads are relative to the time right now.

            m_pMoveTimer->Reset();
            m_pMoveTimer->Start();

            // printf( ">>> Autonomous_02 - Advancing To Second Move State\n" );
            m_eState = auton02::eState::STATE_MOVE_02;
         }
      }

      // *-----------------------------*
      // * Second Move (Forward) State *
      // *-----------------------------*

      else if ( m_eState == auton02::eState::STATE_MOVE_02 )
      {
         // printf( ">>> Autonomous_02 - Enter Move 2 State\n" );

         // Note: Check the move termination criteria before calling the execute
         // method, so that the termination can be processed immediately.

         bool bOperationTimeout = false;
         units::time::second_t dCurrentTime = m_pMoveTimer->Get();
         // printf( ">>> Autonomous_02 - Move 1 Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)auton02::AUTON_MOVE_TIMEOUT )
         {
            bOperationTimeout = true;
            // printf( ">>> Autonomous_02 - Move 2 Timeout: [%f]\n", (double)dCurrentTime );
         }

         if ( bOperationTimeout )
         {
            // Stop the intake.

            m_Intake.Stop();
            m_Intake.Execute();

            m_DrivetrainStateMachine.Execute(
               0.0,                    // Rotation (CW/CCW) rate value
               0.0 );                  // Speed (Forward/Backward) value

            m_pMoveTimer->Stop();

            // Take Second Shot.

            m_AutoShooter.ShootAtSpeaker();
            m_AutoShooter.Execute();
            // printf( ">>> Autonomous_02 - Advancing To Second Shot State\n" );
            m_eState = auton02::eState::STATE_SECOND_SHOT;
         }
      }

      // *-------------------*
      // * Second Shot State *
      // *-------------------*

      else if ( m_eState == auton02::eState::STATE_SECOND_SHOT )
      {
         m_AutoShooter.Execute();

         if ( m_AutoShooter.IsIdle() )
         {
            // printf( ">>> Autonomous_02 - Advancing To Done State.\n" );
            m_eState = auton02::eState::STATE_DONE;
         }
      }

      // *------------*
      // * Done State *
      // *------------*

      else if ( m_eState == auton02::eState::STATE_DONE )
      {
         // printf( ">>> Autonomous_02 - Done State.\n" );
      }
   }

   else
   {
      printf( "Autonomous_02 - Null Robot I/O Pointer Encountered\n" );
   }
}
