//---------------------------------------------------------------------------
//
// Robot.h - Robot Class Definition.
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 15-Feb-22  JJB       Added file header with revision log.
// 29-Sep-22  JJB       Original Test Chassis version.
//
//---------------------------------------------------------------------------
//
// Description:
//    This class provides the following functions which are called by the
// main loop at the appropriate times.
//
// Documentation:
// https://first.wpi.edu/wpilib/allwpilib/docs/release/cpp/classfrc_1_1_iterative_robot_base.html
// https://docs.wsr.studica.com/en/latest/docs/Software/programming/base-project-outline/robot.html
//
//---------------------------------------------------------------------------

#pragma once

#include <string>

#include <frc/TimedRobot.h>
#include <frc/smartdashboard/SendableChooser.h>

#include "RobotIO.h"                   // Controlled hardware class definition
#include "MainStateMachine.h"          // Main State Machine class definition
#include "Autonomous_01.h"             // Autonomous Routine #1 State
                                       //    Machine class definition
#include "Autonomous_02.h"             // Autonomous Routine #2 State
                                       //    Machine class definition

#include "MathIATest.h"


class Robot : public frc::TimedRobot
{
   public:

      void RobotInit() override;
      void RobotPeriodic() override;
      void AutonomousInit() override;
      void AutonomousPeriodic() override;
      void TeleopInit() override;
      void TeleopPeriodic() override;
      void DisabledInit() override;
      void DisabledPeriodic() override;
      void TestInit() override;
      void TestPeriodic() override;

   private:

      RobotIO m_RobotIO;                     // Robot I/O Control Devices

      MainStateMachine m_MainStateMachine;   // Main Robot State Machine
      Autonomous_01 m_Autonomous_01;         // Autonomous Routine #1 State Machine
      Autonomous_02 m_Autonomous_02;         // Autonomous Routine #2 State Machine

      MathIA m_MathIA;

      // Autonomous Mode.

      frc::SendableChooser<std::string> m_chooser;
      const std::string AUTON_ROUTINE_01 = "Left Auton";
      const std::string AUTON_ROUTINE_02 = "Center Auton";
      std::string m_autoSelected;
};
