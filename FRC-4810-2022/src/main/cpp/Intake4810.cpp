//---------------------------------------------------------------------------
//
// Intake4810.cpp - Intake Class Implementation.
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 15-Feb-22  JJB       Added file header with revision log.
//                      Eliminated unused autoconveyor.
//                      Eliminated the _Conveyor motor.
//                      Eliminated the _FeederWheel motor.
//                      Eliminated the hatchintake motor.
// 25-Feb-22            Added Movement function.
//---------------------------------------------------------------------------

#include "Intake4810.h"

Intake4810::Intake4810()
{
   // printf( "Enter Intake Constructor\n" );

   // Initialize Class Member Variables

   m_pRobotIO = nullptr;
   m_eState = Intake::eState::STATE_START;
   m_eOperation = Intake::INTAKE_OFF;
}

//-------------------------------------------------------------------

void Intake4810::Initialize(
   RobotIO *p_pRobotIO )
{
   //printf( ">>> Enter - Intake4810::Initialize\n" );

   m_pRobotIO = p_pRobotIO;

   m_pLowerTimer = new frc::Timer();
   m_pLowerTimer->Reset();

   m_pRaiseTimer = new frc::Timer();
   m_pRaiseTimer->Reset();

   m_pOutboundTimer = new frc::Timer();
   m_pOutboundTimer->Reset();
}

//-------------------------------------------------------------------

void Intake4810::Execute()
{
   // printf( ">>> Enter - Intake4810::Execute\n" );

   // Verify that the pointer to the robot I/O instance is not null.
   // Attempting to use the pointer if it is null will crash the program.

   if ( m_pRobotIO != nullptr )
   {
      // *-------------*
      // * Start State *
      // *-------------*

      // There is currently nothing to be done to transition from the
      // Start State, so immediately transition to the Idle State.

      if ( m_eState == Intake::eState::STATE_START )
      {
         //printf( ">>> Intake - Enter Start State\n" );

         m_eState = Intake::eState::STATE_IDLE;
      }

      // *------------*
      // * Idle State *
      // *------------*

      else if ( m_eState == Intake::eState::STATE_IDLE )
      {
         // printf( ">>> Intake - Enter Idle State\n" );

         // *--------------*
         // * Lower Intake *
         // *--------------*

         // If a lower command was received and the intake is not already
         // in the lowered position, then start the lower intake timeout
         // timer and advance to the "Lowering" state.

         if ( m_eOperation == Intake::INTAKE_LOWER )
//-JJB - Add limit switch check
         {
            //printf( ">>> Intake - Lowering Intake\n" );

            // Set the lower timer to the current time so that all timer
            // reads are relative to the time right now.

            m_pLowerTimer->Reset();
            m_pLowerTimer->Start();

            m_pRobotIO->m_IntakeRaiseLowerMotorLF.Set( ControlMode::PercentOutput, -1*0.4 );
            m_pRobotIO->m_IntakeRaiseLowerMotorRF.Set( ControlMode::PercentOutput, 1*0.4 );

            m_eState = Intake::eState::STATE_LOWERING;
         }

         // *--------------*
         // * Raise Intake *
         // *--------------*

         // If a raise command was received and the intake is not already
         // in the raised position, then start the raise intake timeout
         // timer and advance to the "Raising" state.

         if ( m_eOperation == Intake::INTAKE_RAISE )
//-JJB - Add limit switch check
         {
            //printf( ">>> Intake - Raising Intake\n" );

            // Set the raise timer to the current time so that all timer
            // reads are relative to the time right now.

            m_pRaiseTimer->Reset();
            m_pRaiseTimer->Start();

            m_pRobotIO->m_IntakeRaiseLowerMotorLF.Set( ControlMode::PercentOutput, 1*0.3);
            m_pRobotIO->m_IntakeRaiseLowerMotorRF.Set( ControlMode::PercentOutput, -1*0.3) ;

            m_eState = Intake::eState::STATE_RAISING;
         }

         // *------------------------*
         // * Run Intake In (Intake) *
         // *------------------------*

         else if ( m_eOperation == Intake::INTAKE_RUN_IN )
         {
            // printf( ">>> Intake - Running Intake Inbound\n" );

//-JJB - Eliminated...
//-JJB             if ( ( m_pRobotIO->m_DriveController.GetRightTriggerAxis() == (double)0.0 ) ||
            if ( ( m_eOperation == Intake::INTAKE_STOP ) ||
                 ( m_pRobotIO->MagazineFull() == true ) )
            {
               // printf( ">>> Intake - Stopping Intake Inbound\n" );

               m_eOperation = Intake::INTAKE_OFF;
               m_eState = Intake::eState::STATE_IDLE;
            }

            else
            {
               // printf( ">>> Intake - Starting Intake Motor\n" );

               m_pRobotIO->m_IntakeMotor.Set( ControlMode::PercentOutput, 60 );

               m_eOperation = Intake::INTAKE_RUNNING_IN;
               m_eState = Intake::eState::STATE_START_RUN_IN;
            }
         }

         // *------------------------*
         // * Run Intake Out (Eject) *
         // *------------------------*

         else if ( m_eOperation == Intake::INTAKE_RUN_OUT )
         {
            // printf( ">>> Intake - Running Intake Outbound\n" );

            // Set the lower timer to the current time so that all timer
            // reads are relative to the time right now.

            m_pOutboundTimer->Reset();
            m_pOutboundTimer->Start();

            m_pRobotIO->m_IntakeMotor.Set( ControlMode::PercentOutput, -50) ;

            m_eOperation = Intake::INTAKE_RUNNING_OUT;
            m_eState = Intake::eState::STATE_RUN_OUT;
         }
      }

      // *-----------------------*
      // * Intake Lowering State *
      // *-----------------------*

      else if ( m_eState == Intake::eState::STATE_LOWERING )
      {
         // printf( ">>> Intake - Enter Lowering State\n" );

         units::time::second_t dCurrentTime = m_pLowerTimer->Get();
         // printf( ">>> Lower Timer Value: [%f]\n", (double)dCurrentTime );

         // If the intake low postition has been reached, or the operation
         // timeout has been exceeded, then turn off the motor, clear the
         // operation, and return to the Idle State.

         if ( dCurrentTime >= (units::time::second_t)INTAKE_LOWER_TIMEOUT )
         {
            // printf( ">>> Intake Lowering Timeout: [%f]\n", (double)dCurrentTime );

            m_pRobotIO->m_IntakeRaiseLowerMotorLF.Set( ControlMode::PercentOutput, 0 );
            m_pRobotIO->m_IntakeRaiseLowerMotorRF.Set( ControlMode::PercentOutput, 0 );

            m_pLowerTimer->Stop();
            m_eOperation = Intake::INTAKE_OFF;
            m_eState = Intake::eState::STATE_IDLE;
         }
      }

      // *----------------------*
      // * Intake Raising State *
      // *----------------------*

      else if ( m_eState == Intake::eState::STATE_RAISING )
      {
         // printf( ">>> Intake - Enter Raising State\n" );

         units::time::second_t dCurrentTime = m_pRaiseTimer->Get();
         // printf( ">>> Raise Timer Value: [%f]\n", (double)dCurrentTime );

         // If the intake high postition has been reached, or the operation
         // timeout has been exceeded, then turn off the motor, clear the
         // operation, and return to the Idle State.

         if ( dCurrentTime >= (units::time::second_t)INTAKE_RAISE_TIMEOUT )
         {
            //printf( ">>> Intake Raising Timeout: [%f]\n", (double)dCurrentTime );

            m_pRobotIO->m_IntakeRaiseLowerMotorLF.Set( ControlMode::PercentOutput, 0 );
            m_pRobotIO->m_IntakeRaiseLowerMotorRF.Set( ControlMode::PercentOutput, 0 );

            m_pRaiseTimer->Stop();
            m_eOperation = Intake::INTAKE_OFF;
            m_eState = Intake::eState::STATE_IDLE;
         }
      }

      // *-----------------------------------*
      // * Start Intake Running Inward State *
      // *-----------------------------------*

      else if ( m_eState == Intake::eState::STATE_START_RUN_IN )
      {
         // printf( ">>> Intake - Enter Running In State\n" );

         // The intake is on and running inbound.  If the operator
         // has release the shoot trigger, or the magazine is full (i.e.
         // both of the magazine positions contain a ball), then shut of
         // the intake (turn off the intake and return to idle).

//-JJB - Original...
//-JJB          if ( m_pRobotIO->m_DriveController.GetRightTriggerAxis() == (double)0.0 )

//-JJB - Eliminated...
//-JJB          if ( ( m_pRobotIO->m_DriveController.GetRightTriggerAxis() == (double)0.0 ) ||
         if ( ( m_eOperation == Intake::INTAKE_STOP ) ||
              ( m_pRobotIO->MagazineFull() == true ) )
         {
            // printf( ">>> Intake Run Inbound Stopping\n" );

            m_pRobotIO->m_MagazinePosition1Motor.Set(
               ControlMode::PercentOutput,
               0 );

            m_pRobotIO->m_IntakeMotor.Set(
               ControlMode::PercentOutput,
               0 );

            m_eOperation = Intake::INTAKE_OFF;
            m_eState = Intake::eState::STATE_IDLE;
         }

         // Otherwise, determine if the Magazine Position 1 motor should
         // be running.

         else
         {
            // If there is no ball in position 2, then run the Magazine
            // Position 1 motor along with the intake motor so any ball
            // picked up is indexed into position 2 of the magazine.

            // Otherwise, there is already a ball in Position 2 of the
            // Magazine.  Just run the Inake motor until another ball is
            // in the Magazine or the operator releases the button.

            if ( m_pRobotIO->BallPresentPosition2() == false )
            {
               m_pRobotIO->m_MagazinePosition1Motor.Set(
                  ControlMode::PercentOutput,
                  INTAKE_POS_1_MOTOR_SPEED );
            }

            m_eState = Intake::eState::STATE_RUN_IN_AND_INDEX;
         }
      }

      // *------------------------------------------*
      // * Intake Running Inward And Indexing State *
      // *------------------------------------------*

      else if ( m_eState == Intake::eState::STATE_RUN_IN_AND_INDEX )
      {
         // printf( ">>> Intake - Enter Run In And Index State\n" );

//-JJB - Eliminated...
//-JJB          if ( ( m_pRobotIO->m_DriveController.GetRightTriggerAxis() == (double)0.0 ) ||
         if ( ( m_eOperation == Intake::INTAKE_STOP ) ||
              ( m_pRobotIO->MagazineFull() == true ) )
         {
            //printf( ">>> Intake Run Inbound Stopping\n" );

            m_pRobotIO->m_MagazinePosition1Motor.Set(
               ControlMode::PercentOutput,
               0 );

            m_pRobotIO->m_IntakeMotor.Set(
               ControlMode::PercentOutput,
               0 );

            m_eOperation = Intake::INTAKE_OFF;
            m_eState = Intake::eState::STATE_IDLE;
         }

         // Determine if the Magazine Position 1 motor should be running.

         else if ( m_pRobotIO->BallPresentPosition2() == true )
         {
            m_pRobotIO->m_MagazinePosition1Motor.Set(
               ControlMode::PercentOutput,
               0 );

            m_eState = Intake::eState::STATE_RUN_IN;
         }
      }

      // *-----------------------------*
      // * Intake Running Inward State *
      // *-----------------------------*

      else if ( m_eState == Intake::eState::STATE_RUN_IN )
      {
         // printf( ">>> Intake - Enter Running In State\n" );

//-JJB - Eliminated...
//-JJB          if ( ( m_pRobotIO->m_DriveController.GetRightTriggerAxis() == (double)0.0 ) ||
         if ( ( m_eOperation == Intake::INTAKE_STOP ) ||
              ( m_pRobotIO->MagazineFull() == true ) )
         {
            // printf( ">>> Intake Run Inbound Stopping\n" );

            m_pRobotIO->m_MagazinePosition1Motor.Set(
               ControlMode::PercentOutput,
               0 );

            m_pRobotIO->m_IntakeMotor.Set(
               ControlMode::PercentOutput,
               0 );

            m_eOperation = Intake::INTAKE_OFF;
            m_eState = Intake::eState::STATE_IDLE;
         }
      }

      // *------------------------------*
      // * Intake Running Outward State *
      // *------------------------------*

      // One-touch ejection of balls.  Do not require the operator to hold
      // the button down until the ball is ejected.  Just run it based on
      // a timer.

      else if ( m_eState == Intake::eState::STATE_RUN_OUT )
      {
         // printf( ">>> Intake - Enter Running Out State\n" );

         units::time::second_t dCurrentTime = m_pOutboundTimer->Get();
         // printf( ">>> Run Outbound Timer Value: [%f]\n", (double)dCurrentTime );

         // If the operation timeout has been exceeded, then turn off the
         // motor, clear the operation, and return to the Idle State.

         if ( dCurrentTime >= (units::time::second_t)INTAKE_RUN_OUT_TIMEOUT )
         {
            //printf( ">>> Intake Run Outbound Timeout: [%f]\n", (double)dCurrentTime );

            m_pRobotIO->m_IntakeMotor.Set( ControlMode::PercentOutput, 0 );

            m_pOutboundTimer->Stop();
            m_eOperation = Intake::INTAKE_OFF;
            m_eState = Intake::eState::STATE_IDLE;
         }
      }
   }
}
