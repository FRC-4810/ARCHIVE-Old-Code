//---------------------------------------------------------------------------
//
// Autonomous_07.cpp - Autonomous Routine #5 State Machine Class Implementation
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 22-Jul-25    GMS     Initial Version.
//
//---------------------------------------------------------------------------

#include "Autonomous_07.h"             // Autonomous Routine #7 State
                                       //    Machine class definition


Autonomous_07::Autonomous_07()
{
   m_pRobotIO = nullptr;
}

//-------------------------------------------------------------------

void Autonomous_07::Initialize(
   RobotIO *p_pRobotIO )
{
   m_pRobotIO = p_pRobotIO;
   m_Drivetrain.Initialize( p_pRobotIO );

   if(m_Trajectory.has_value())
   {
      // Get the initial pose of the trajectory
      if(auto initialPose = m_Trajectory.value().GetInitialPose(m_pRobotIO->IsRedAlliance()))
      {
         m_Drivetrain.ResetOdometry(initialPose.value());
      }
   }
   m_pTimer->Restart();
}

//-------------------------------------------------------------------

void Autonomous_07::Execute()
{
   // printf( "Enter - Autonomous::Execute\n" );

   // Verify that the pointer to the robot I/O instance is not null.
   // Attempting to use the pointer if it is null will crash the program.

   // Verify that the trajectory was found. If not, this will feed empty 
   // values to drivetrain

   if ( m_pRobotIO != nullptr && m_Trajectory.has_value() )
   {
      if(auto sample = m_Trajectory.value().SampleAt(m_pTimer->Get(), m_pRobotIO->IsRedAlliance()))
      {
         m_Drivetrain.FollowTrajectory(sample.value());
      }
   }

   else
   {
      printf( "Autonomous_07 - Null Robot I/O Pointer Encountered or Trajectory Not Loaded\n" );
   }
}
