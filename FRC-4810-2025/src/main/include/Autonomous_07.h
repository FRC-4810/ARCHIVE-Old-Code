//---------------------------------------------------------------------------
//
// Autonomous_07.h - Autonomous Routine #7 State Machine Class Definition
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 22-Jul-25    GMS     Initial Version.
//
//---------------------------------------------------------------------------

#pragma once

#include <frc/Timer.h>
#include <choreo/Choreo.h>

#include "RobotIO.h"                   // Controlled hardware class definition

#include "Drivetrain.h"

namespace auton07
{
   
}

class Autonomous_07
{
   public:

      // Constructor/Destructor.

      Autonomous_07();
      ~Autonomous_07()
         { }

      // Class Methods.

      void Initialize( RobotIO *p_pRobotIO );
      void UpdateStatus();
      void Execute();

   private:
      RobotIO *m_pRobotIO;             // Pointer to Robot I/O Class Instance
      Drivetrain m_Drivetrain;


      std::optional<choreo::Trajectory<choreo::SwerveSample>> m_Trajectory = choreo::Choreo::LoadTrajectory<choreo::SwerveSample>("Path1");
      frc::Timer *m_pTimer;
};