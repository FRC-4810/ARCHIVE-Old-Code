//---------------------------------------------------------------------------
//
// Spin4810.cpp
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 2/26/2022   SAN      created new state machine
// 2/26/2022   CS       spin functionality with encoders
// 30-Mar-22   JJB      Completed spin operation based on timers and arcade
//                      drive, and dialed in 180 degree spin.
//
//---------------------------------------------------------------------------

#include "Spin4810.h"

Spin4810::Spin4810()
{
   m_pRobotIO = nullptr;
   m_eState = Spin::eState::STATE_START;
   m_eOperation = Spin::SPIN_OFF;
}

//-------------------------------------------------------------------

void Spin4810::Initialize( RobotIO *p_pRobotIO )
{
    m_pRobotIO = p_pRobotIO;    

    m_pSpinTimer = new frc::Timer();
    m_pSpinTimer->Reset();
}

//-------------------------------------------------------------------

void Spin4810::Execute()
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

      if ( m_eState == Spin::eState::STATE_START )
      {
         // printf( ">>> Spin - Enter Start State\n" );

         m_eState = Spin::eState::STATE_IDLE;

         // printf( "Spin - Entering Idle State\n" );
      }

      // *------------*
      // * Idle State *
      // *------------*

      else if ( m_eState == Spin::eState::STATE_IDLE )
      {
         // printf( ">>> Spin - Enter Idle State\n" );

         if ( m_eOperation == Spin::SPIN_ON )
         {
            // motor call

            m_pSpinTimer->Reset();
            m_pSpinTimer->Start();

            double dRotation = SPIN_ROTATION_SPEED;   // Positive is right
            double dForward = SPIN_FORWARD_SPEED;     // Positive is forward

            m_pRobotIO->m_DifferentialDrive.ArcadeDrive(
               dRotation,              // Z-Axis Rotation Speed
               dForward,               // X-Axis (Forward/Backward) Speed
               true );                 // Decrease the input sensitivity at slow speeds

            m_eState = Spin::eState::STATE_SPIN;
         }
      }

      // *------------*
      // * Spin State *
      // *------------*

      else if ( m_eState == Spin::eState::STATE_SPIN )
      {
         units::time::second_t dCurrentTime = m_pSpinTimer->Get();

         if ( dCurrentTime >= (units::time::second_t)SPIN_TIMEOUT )
         {
            // printf( ">>> Spin - Spin Complete\n" );

            m_pRobotIO->m_DifferentialDrive.ArcadeDrive(
               0,                      // Z-Axis Rotation Speed
               0,                      // X-Axis (Forward/Backward) Speed
               true );                 // Decrease the input sensitivity at slow speeds

            m_pSpinTimer->Stop();

            m_eOperation = Spin::SPIN_OFF;
            m_eState = Spin::eState::STATE_IDLE;
         }
      }
   }

   else
   {
//-JJB - Issue error here...
   }
}
