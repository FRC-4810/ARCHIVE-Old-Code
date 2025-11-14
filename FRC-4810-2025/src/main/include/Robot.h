//---------------------------------------------------------------------------
//
// Robot.h - Robot Class Definition.
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 28-Feb-25  JJB       Added file header with revision log.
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

#include <numbers>

#include <frc/MathUtil.h>
#include <frc/TimedRobot.h>
#include <frc/smartdashboard/SendableChooser.h>
#include <frc/filter/SlewRateLimiter.h>
#include <frc/XboxController.h>
#include <ctre/phoenix6/TalonFX.hpp>

#include <frc/controller/PIDController.h>
#include <frc/controller/ProfiledPIDController.h>
#include <frc/controller/SimpleMotorFeedforward.h>
#include <frc/kinematics/SwerveModulePosition.h>
#include <frc/kinematics/SwerveModuleState.h>

#include <frc/kinematics/SwerveModuleState.h>

#include "RobotIO.h"                   // Controlled hardware class definition
#include "MainStateMachine.h"          // Main State Machine class definition
#include "Autonomous_01.h"             // Autonomous Routine #1 State
                                       //    Machine class definition
#include "Autonomous_02.h"             // Autonomous Routine #2 State
                                       //    Machine class definition
#include "Autonomous_03.h"             // Autonomous Routine #3 State
                                       //    Machine class definition
#include "Autonomous_04.h"             // Autonomous Routine #4 State
                                       //    Machine class definition
#include "Autonomous_05.h"             // Autonomous Routine #5 State
                                       //    Machine class definition
#include "Autonomous_06.h"             // Autonomous Routine #6 State
                                       //    Machine class definition
#include "Autonomous_07.h"             // Autonomous Routine #7 State
                                       //    Machine class definition

using namespace ctre::phoenix6;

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
      Autonomous_03 m_Autonomous_03;         // Autonomous Routine #3 State Machine
      Autonomous_04 m_Autonomous_04;         // Autonomous Routine #4 State Machine
      Autonomous_05 m_Autonomous_05;         // Autonomous Routine #5 State Machine
      Autonomous_06 m_Autonomous_06;         // Autonomous Routine #6 State Machine
      Autonomous_07 m_Autonomous_07;         // Autonomous Routine #7 State Machine

      // Autonomous Mode.

      frc::SendableChooser<std::string> m_chooser;
      const std::string AUTON_ROUTINE_01 = "01 - Move Out";
      const std::string AUTON_ROUTINE_02 = "02 - Center Limelight L4";
      const std::string AUTON_ROUTINE_03 = "03 - Left Angled L4";
      const std::string AUTON_ROUTINE_04 = "04 - Right Angled L4";
      const std::string AUTON_ROUTINE_05 = "05 - Left Angled L4 & Algae";
      const std::string AUTON_ROUTINE_06 = "06 - Right Angled L4 & Algae";
      const std::string AUTON_ROUTINE_07 = "07 - Trajectory Testing DO NOT USE";
      std::string m_autoSelected;


      // Motion Magic testing
      ctre::phoenix6::controls::MotionMagicVoltage m_elevatorRequest{0_tr};

      units::turn_t kL4Height = 5.5_tr;
      units::turn_t kL3Height = 3.3_tr;
      units::turn_t kL2Height = 2_tr;
      units::turn_t kLoweredHeight = 0.3_tr;

      ctre::phoenix6::configs::TalonFXConfiguration m_elevatorMasterMotorConfigs{};
      ctre::phoenix6::configs::TalonFXConfiguration m_elevatorFollowerMotorConfigs{};

      bool m_bIsBraking = true;
};
