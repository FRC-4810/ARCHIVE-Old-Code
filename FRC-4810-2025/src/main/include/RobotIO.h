//---------------------------------------------------------------------------
//
// RobotIO.h
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 17-Feb-22  JJB       Class created.
//
//---------------------------------------------------------------------------

#pragma once

#include <frc/XboxController.h>        // Driver/Operator Station Controllers

#include <frc/motorcontrol/PWMTalonFX.h>
#include <frc/DigitalInput.h>          // Digital I/O (Photo Eyes, Limit Switches, Encoders)

#include <frc/DriverStation.h>  

#include "ctre/Phoenix.h"              // 
#include <ctre/phoenix6/TalonFX.hpp>

//-JJB #include <units/units.h>        // Catch-all.  Use individual headers
#include "units/velocity.h"            // For velocity calculations
#include "units/length.h"              // For distance calculations
#include <units/angle.h>               // For angle representations
#include <units/angular_velocity.h>    // For angular velocity representations

// https://www.chiefdelphi.com/t/include-wpi-numbers-not-working-after-we-updated-wpilib-to-the-2023-version/424267
// As mentioned at New for 2023 — FIRST Robotics Competition documentation 6,
// the std numbers header should be used instead (ie #include <numbers>).
// https://docs.wpilib.org/en/stable/docs/yearly-overview/yearly-changelog.html
//-JJB #include <numbers>
#include <numbers>

using namespace ctre::phoenix6;

class RobotIO
{
   public:

      // Constructor/Destructor.

      RobotIO();
      ~RobotIO()
         { }

      // Device Initialization.

      void RobotInit();
      void UpdateInputStatus();

      // Accessor Methods.

      inline bool ElevatorAtLowerLimit()
         { return { m_bElevatorLowerFrontLS || m_bElevatorLowerRearLS }; }

      inline bool ElevatorAtUpperLimit()
         { return { m_bElevatorUpperFrontLS || m_bElevatorUpperRearLS }; }

      inline bool CoralPresent()
         { return { m_bCoralPresent }; }

      inline void ZeroElevatorEncoder()
         { m_LeftElevatorMotor_Master.SetPosition(units::turn_t{0}); }

      inline double GetElevatorPosition()
         { return( m_LeftElevatorMotor_Master.GetPosition().GetValueAsDouble() * 2048 ); }



      // Keep this
      inline bool IsRedAlliance()
         { return( frc::DriverStation::GetAlliance().value_or(frc::DriverStation::kBlue) == frc::DriverStation::kRed ); }

      // Xbox Controllers

      frc::XboxController m_DriveController{ 0 };
      frc::XboxController m_OperatorController{ 1 };

      // *----------*
      // * Elevator *
      // *----------*

      hardware::TalonFX m_LeftElevatorMotor_Master{ 14 };
      hardware::TalonFX m_RightElevatorMotor_Follower{ 15 };
      WPI_TalonSRX m_ChuteReleaseMotor{ 17 };

      frc::DigitalInput m_ChutePhotoEye{ 8 };
      bool m_bCoralPresent;

      frc::DigitalInput m_ElevatorLowerFrontLimitSwitch{ 1 };
      frc::DigitalInput m_ElevatorLowerRearLimitSwitch{ 2 };
      frc::DigitalInput m_ElevatorUpperFrontLimitSwitch{ 0 };
      frc::DigitalInput m_ElevatorUpperRearLimitSwitch{ 3 };

      bool m_bElevatorLowerFrontLS;    // Elevator Lower Front Limit Switch Flag
      bool m_bElevatorLowerRearLS;     // Elevator Lower Rear Limit Switch Flag
      bool m_bElevatorUpperFrontLS;    // Elevator Upper Front Limit Switch Flag
      bool m_bElevatorUpperRearLS;     // Elevator Upper Rear Limit Switch Flag

      // *-----------*
      // * Algae Arm *
      // *-----------*

      WPI_TalonSRX m_AlgaeArmRaiseLowerMotor{ 18 };

      // *-------*
      // * Climb *
      // *-------*

      hardware::TalonFX m_ClimbMotor{ 16 };
};
