//---------------------------------------------------------------------------
//
// Robot.h - Robot Class Definition.
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 15-Feb-22  JJB       Added file header with revision log.
//                      Rearranged header files to eliminate circular and
//                      missing dependency issues.
//                      Eliminated Limelight support.
//                      Eliminated unused solenoid support.
//                      Removed RackandPin and associated hardware.
//                      Eliminated the _shooterFollower motor.
//                      Eliminated the _Conveyor motor.
//                      Eliminated the _FeederWheel motor.
//                      Added the Magazine4810 class.
//                      Added the MainStateMachine class.
//
//---------------------------------------------------------------------------

#pragma once

#include <string>

#include <frc/TimedRobot.h>
#include <frc/smartdashboard/SendableChooser.h>

#include "RobotIO.h"                   // Controlled hardware class definition
#include "MainStateMachine.h"          // Main State Machine class definition
#include "Autonomous4810.h"            // Autonomous State Machine class definition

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

      RobotIO m_RobotIO;                     // Robot I/O Control Devices.
      MainStateMachine m_MainStateMachine;   // Main Robot State Machine
      Autonomous m_AutonomousStateMachine;   // Autonomous Robot State Machine

      // Autonomous Mode.

      frc::SendableChooser<std::string> m_chooser;
      const std::string kAutoNameDefault = "Default";
      const std::string kAutoNameCustom = "My Auto";
      std::string m_autoSelected;
};
