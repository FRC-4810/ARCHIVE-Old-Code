//---------------------------------------------------------------------------
//
// Autonomous_01.cpp - Autonomous State Machine Class Implementation
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 10-Jan-24    JJB     Initial Version.
//
//---------------------------------------------------------------------------

#include "Autonomous_01.h"             // Autonomous Routine #1 State
                                       //    Machine class definition

Autonomous_01::Autonomous_01()
{
   // printf( "Enter Autonomous Constructor\n" );

	// Initialize Class Member Variables

   m_pRobotIO = nullptr;
   m_eState = auton01::eState::STATE_START;

   m_pMoveTimer = new frc::Timer();
   m_pMoveTimer->Reset();
}

//-------------------------------------------------------------------

void Autonomous_01::Initialize(
   RobotIO *p_pRobotIO )
{
   // printf( ">>> Enter - Autonomous_01::Initialize\n" );

   // Save a pointer to the robot I/O object, and pass the pointer to
   // the individual state machines so they can save it as well.

   m_pRobotIO = p_pRobotIO;

   m_DrivetrainStateMachine.Initialize( p_pRobotIO );
   m_AutoShooter.Initialize( p_pRobotIO );
   m_Arm.Initialize( p_pRobotIO );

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

   m_eState = auton01::eState::STATE_START;
}

//-------------------------------------------------------------------

// Update the status of all object instances associated with this class.

void Autonomous_01::UpdateStatus()
{
   // printf( ">>> Enter/Exit - Autonomous::Update\n" );
}

//-------------------------------------------------------------------

void Autonomous_01::Execute()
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

      if ( m_eState == auton01::eState::STATE_START )
      {
         // printf( ">>> Autonomous_01 - Enter Start State\n" );

         m_Arm.Home();
         m_Arm.Execute();
         // printf( ">>> Autonomous_01 - Advancing To Homing State\n" );
         m_eState = auton01::eState::STATE_HOMING;
      }

      // *--------------*
      // * Homing State *
      // *--------------*

      else if ( m_eState == auton01::eState::STATE_HOMING )
      {
         m_Arm.Execute();

         if ( m_Arm.IsIdle() )
         {
            m_AutoShooter.ShootAtSpeaker();
            m_AutoShooter.Execute();
            // printf( ">>> Autonomous_01 - Advancing To First Shot State\n" );
            m_eState = auton01::eState::STATE_FIRST_SHOT;
         }
      }

      // *------------------*
      // * First Shot State *
      // *------------------*

      else if ( m_eState == auton01::eState::STATE_FIRST_SHOT )
      {
         m_AutoShooter.Execute();

         if ( m_AutoShooter.IsIdle() )
         {
            double dSpeed = auton01::SETPOINT_FIRST_MOVE_SPEED;
            double dRotation = 0.0;

            m_DrivetrainStateMachine.Execute(
               dRotation,              // Rotation (CW/CCW) rate value
               dSpeed );               // Speed (Forward/Backward) value

            // Set the move timer to the current time so that all timer
            // reads are relative to the time right now.

            m_pMoveTimer->Reset();
            m_pMoveTimer->Start();

            // printf( ">>> Autonomous_01 - Advancing To First Move State\n" );
            m_eState = auton01::eState::STATE_MOVE_01;
         }
      }

      // *---------------------------*
      // * Move Back Past Line State *
      // *---------------------------*

      else if ( m_eState == auton01::eState::STATE_MOVE_01 )
      {
         // printf( ">>> Autonomous_01 - Enter Move 1 State\n" );

         // Note: Check the move termination criteria before calling the execute
         // method, so that the termination can be processed immediately.

         bool bOperationTimeout = false;
         units::time::second_t dCurrentTime = m_pMoveTimer->Get();
         // printf( ">>> Autonomous_01 - Move 1 Timer Value: [%f]\n", (double)dCurrentTime );

         if ( dCurrentTime >= (units::time::second_t)auton01::AUTON_MOVE_TIMEOUT )
         {
            bOperationTimeout = true;
            // printf( ">>> Autonomous_01 - Move 1 Timeout: [%f]\n", (double)dCurrentTime );
         }

         if ( bOperationTimeout )
         {
            // printf( ">>> Autonomous_01 - Move 1 Timeout: [%f]\n", (double)dCurrentTime );

            m_DrivetrainStateMachine.Execute(
               0.0,                    // Rotation (CW/CCW) rate value
               0.0 );                  // Speed (Forward/Backward) value

            m_pMoveTimer->Stop();

//-JJB - Temporary...
            // printf( ">>> Autonomous_01 - Advancing To Done State.\n" );
            m_eState = auton01::eState::STATE_DONE;
         }
      }

      // *------------*
      // * Done State *
      // *------------*

      else if ( m_eState == auton01::eState::STATE_DONE )
      {
         // printf( ">>> Autonomous_01 - Done State.\n" );
      }
   }

   else
   {
      printf( "Autonomous_01 - Null Robot I/O Pointer Encountered\n" );
   }
}
