//---------------------------------------------------------------------------
//
// CLimb4810.cpp
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 26-Feb-22  SAN       Added file header with revision log.
// 8-MARCH-22 SS        Climb added states                   
//
//---------------------------------------------------------------------------

#include "Climb4810.h"

Climb4810::Climb4810()
{
   // printf( "Enter Climb Constructor\n" );

	// Initialize Class Member Variables

   m_pRobotIO = nullptr;
   m_eState = Climb::eState::STATE_START;
   m_eOperation = Climb::CLIMB_OFF;
}

//-------------------------------------------------------------------

void Climb4810::Initialize(
   RobotIO *p_pRobotIO )
{
   m_pRobotIO = p_pRobotIO;
}

//-------------------------------------------------------------------

void Climb4810::Execute()
{
   // Verify that the pointer to the robot I/O instance is not null.
   // Attempting to use the pointer if it is null will crash the program.

   if ( m_pRobotIO != nullptr )
   {
      // *-------------*
      // * Start State *
      // *-------------*

      // There is currently nothing to be done to transition from the
      // Start State, so immediately transition to the Idle State.

      if ( m_eState == Climb::eState::STATE_START )
      {
         //printf( ">>> Climb - Enter Start State\n" );

         m_eState = Climb::eState::STATE_IDLE;
      }

      // *------------*
      // * Idle State *
      // *------------*

      else if ( m_eState == Climb::eState::STATE_IDLE )
      {
         // printf( ">>> Climb - Enter Idle State\n" );

         // *--------------*
         // * Lower Climb *
         // *--------------*

         // If a lower command was received and the Climb is not already
         // in the lowered position, then turn on the motors and advance
         // to the "Lowering" state.

         if ( m_eOperation == Climb::CLIMB_LOWER )
//-JJB - Add limit switch check
         {
            // printf( ">>> Lowering Climb\n" );

//-JJB - 15-Sep-22 - Apparently the motot polarity has been switched on
//-JJB   the robot.  So these are being switched.
//-JJB             m_pRobotIO->m_ClimbMotor.Set( ControlMode::PercentOutput, -1 * CLIMB_LOWER_SPEED );
//-JJB             m_pRobotIO->m_ClimbMotorFollower.Set( ControlMode::PercentOutput, 1 * CLIMB_LOWER_SPEED );
            m_pRobotIO->m_ClimbMotor.Set( ControlMode::PercentOutput, 1 * CLIMB_LOWER_SPEED );
            m_pRobotIO->m_ClimbMotorFollower.Set( ControlMode::PercentOutput, -1 * CLIMB_LOWER_SPEED );

            m_eState = Climb::eState::STATE_LOWERING;
         }

         // *--------------*
         // * Raise Climb *
         // *--------------*

         // If a raise command was received and the Climb is not already
         // in the raised position, then turn on the motors and advance
         // to the "Raising" state.

         if ( m_eOperation == Climb::CLIMB_RAISE )
//-JJB - Add limit switch check
         {
            // printf( ">>> Raising Climb\n" );

//-JJB - 15-Sep-22 - Apparently the motot polarity has been switched on
//-JJB   the robot.  So these are being switched.
//-JJB             m_pRobotIO->m_ClimbMotor.Set( ControlMode::PercentOutput, 1 * CLIMB_RAISE_SPEED );
//-JJB             m_pRobotIO->m_ClimbMotorFollower.Set( ControlMode::PercentOutput, -1 * CLIMB_RAISE_SPEED ) ;
            m_pRobotIO->m_ClimbMotor.Set( ControlMode::PercentOutput, -1 * CLIMB_RAISE_SPEED );
            m_pRobotIO->m_ClimbMotorFollower.Set( ControlMode::PercentOutput, 1 * CLIMB_RAISE_SPEED ) ;

            m_eState = Climb::eState::STATE_RAISING;
         }
      }

      // *----------------------*
      // * Climb Lowering State *
      // *----------------------*

      else if ( m_eState == Climb::eState::STATE_LOWERING )
      {
         // printf( ">>> Climb - Enter Lowering State\n" );

         // If the bumper button has been released, or the climb low
         // postition has been reached, then turn off the motor, clear the
         // operation, and return to the Idle State.

//-JJB          if ( m_pRobotIO->m_DriveController.GetLeftBumper() == false )
         if ( m_pRobotIO->m_OperatorController.GetLeftBumper() == false )
//-JJB - Add limit switch check
         {
           // printf( ">>> Climb Lowering Stop\n" );

            m_pRobotIO->m_ClimbMotor.Set( ControlMode::PercentOutput, 0 );
            m_pRobotIO->m_ClimbMotorFollower.Set( ControlMode::PercentOutput, 0 );

            m_eOperation = Climb::CLIMB_OFF;
            m_eState = Climb::eState::STATE_IDLE;
         }
      }

      // *---------------------*
      // * Climb Raising State *
      // *---------------------*

      else if ( m_eState == Climb::eState::STATE_RAISING )
      {
         // printf( ">>> Climb - Enter Raising State\n" );

         // If the bumper button has been released, or the climb high
         // postition has been reached, then turn off the motor, clear the
         // operation, and return to the Idle State.

//-JJB          if ( m_pRobotIO->m_DriveController.GetRightBumper() == false )
         if ( m_pRobotIO->m_OperatorController.GetRightBumper() == false )
//-JJB - Add limit switch check
         {
            // printf( ">>> Climb Raising Stop\n" );

            m_pRobotIO->m_ClimbMotor.Set( ControlMode::PercentOutput, 0 );
            m_pRobotIO->m_ClimbMotorFollower.Set( ControlMode::PercentOutput, 0 );

            m_eOperation = Climb::CLIMB_OFF;
            m_eState = Climb::eState::STATE_IDLE;
         }
      }
   }

   else
   {
//-JJB - Add an assertion or tracing here to indicate we have a problem.
   }
}
