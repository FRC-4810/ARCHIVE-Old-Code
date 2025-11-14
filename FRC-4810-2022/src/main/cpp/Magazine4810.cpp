//---------------------------------------------------------------------------
//
// Magazine4810.cpp
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 16-Feb-22  JJB       Class created.
//
//---------------------------------------------------------------------------

#include "Magazine4810.h"

#include <frc/smartdashboard/SmartDashboard.h>

Magazine4810::Magazine4810()
{
   // printf( "Enter Magazine Constructor\n" );

   // Initialize Class Member Variables

   m_pRobotIO = nullptr;
   m_eState = Magazine::eState::STATE_START;
   m_eOperation = Magazine::eOperation::MAGAZINE_OFF;
}

//-------------------------------------------------------------------

void Magazine4810::Initialize(
   RobotIO *p_pRobotIO )
{
   m_pRobotIO = p_pRobotIO;
}

//-------------------------------------------------------------------

void Magazine4810::Execute()
{
   // Verify that the pointer to the robot I/O instance is not null.
   // Attempting to use the pointer if it is null will crash the program.

   if ( m_pRobotIO != nullptr )
   {
      // *-------------*
      // * Start State *
      // *-------------*

      // There is currently nothing to be done to transition from the
      // Start state, so immediately transition to the Idle State.

      if ( m_eState == Magazine::eState::STATE_START )
      {
         // printf( ">>> Magazine - Enter Start State\n" );

         m_eState = Magazine::eState::STATE_IDLE;
      }

      // *------------*
      // * Idle State *
      // *------------*

      else if ( m_eState == Magazine::eState::STATE_IDLE )
      {
         // printf( ">>> Magazine - Enter Idle State\n" );

         // *----------------------------------*
         // * Run Magazine In (Toward Shooter) *
         // *----------------------------------*

         if ( m_eOperation == Magazine::eOperation::MAGAZINE_RUN_IN )
         {
            // printf( ">>> Running Magazine Inbound\n" );

            m_pRobotIO->m_MagazinePosition2Motor.Set( ControlMode::PercentOutput, 50);

            m_eState = Magazine::eState::STATE_RUN_IN;
         }

         // *----------------------------------*
         // * Run Magazine Out (Toward Intake) *
         // *----------------------------------*

         else if ( m_eOperation == Magazine::eOperation::MAGAZINE_RUN_OUT )
         {
            // printf( ">>> Running Magazine Outbound\n" );

            m_pRobotIO->m_MagazinePosition2Motor.Set( ControlMode::PercentOutput, -50 );

            m_eState = Magazine::eState::STATE_RUN_OUT;
         }
      }

      // *------------------------------------------------*
      // * Magazine Running Inward (Toward Shooter) State *
      // *------------------------------------------------*

      else if ( m_eState == Magazine::eState::STATE_RUN_IN )
      {
         // std::cout << ">>> Magazine - Enter Running In State\n";

         // Look for the release of the magazine "Run In" button.  If the
         // magazine is on and running inboound, and the button is released,
         // turn off the magazine and return to idle.

         if ( m_pRobotIO->m_OperatorController.GetRightTriggerAxis() == (double)0.0 )
         {
            // printf( ">>> Magazine Run Inbound Stopping\n");

            m_pRobotIO->m_MagazinePosition2Motor.Set( ControlMode::PercentOutput, 0 );

            m_eOperation = Magazine::eOperation::MAGAZINE_OFF;
            m_eState = Magazine::eState::STATE_IDLE;
         }
      }

      // *------------------------------------------------*
      // * Magazine Running Outward (Toward Intake) State *
      // *------------------------------------------------*

      else if ( m_eState == Magazine::eState::STATE_RUN_OUT )
      {
         // std::cout << ">>> Magazine - Enter Running Out State\n";

         // Look for the release of the magazine "Run Out" button.  If the
         // magazine is on and running inboound, and the button is released,
         // turn off the magazine and return to idle.

         if ( m_pRobotIO->m_OperatorController.GetRightTriggerAxis() == (double)0.0 )
         {
            // printf( ">>> Magazine Run Outbound Stopping\n");

            m_pRobotIO->m_MagazinePosition2Motor.Set( ControlMode::PercentOutput, 0 );

            m_eOperation = Magazine::eOperation::MAGAZINE_OFF;
            m_eState = Magazine::eState::STATE_IDLE;
         }
      }
   }
}
