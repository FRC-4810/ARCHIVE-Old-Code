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
#include <frc/motorcontrol/MotorControllerGroup.h>
#include <frc/drive/DifferentialDrive.h>
#include <frc/DigitalInput.h>          // Digital I/O (Photo Eyes, Limit Switches, Encoders)
#include <frc/DutyCycleEncoder.h>      // Duty Cycle Encoders

#include "ctre/Phoenix.h"              // 
#include "ctre/phoenix/motorcontrol/FeedbackDevice.h"

//-GMS - Phoenix 6
#include <ctre/phoenix6/TalonFX.hpp>


//-JJB #include <units/units.h>        // Catch-all.  Use individual headers
#include "units/velocity.h"            // For velocity calculations
#include "units/length.h"              // For distance calculations
#include <units/angle.h>               // For angle representations
#include <units/angular_velocity.h>    // For angular velocity representations

//#include <photon/PhotonCamera.h>

// https://www.chiefdelphi.com/t/include-wpi-numbers-not-working-after-we-updated-wpilib-to-the-2023-version/424267
// As mentioned at New for 2023 — FIRST Robotics Competition documentation 6,
// the std numbers header should be used instead (ie #include <numbers>).
// https://docs.wpilib.org/en/stable/docs/yearly-overview/yearly-changelog.html
//-JJB #include <wpi/numbers>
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

      inline bool NotePresentPosition()
         { return( m_bNotePresentPosition == true ); }

      inline double GetCurrentArmPosition()
         { return( m_RightArmMotor_Master.GetSelectedSensorPosition() ); }

      inline void ZeroArmPosition()
         { m_RightArmMotor_Master.SetSelectedSensorPosition( 0.0 ); }

      inline bool ArmAtUpperLimit()
         {
            return( ( m_bArmRaisedRightLS == true ) ||
                    ( m_bArmRaisedLeftLS == true ) );
         }

      inline bool ArmAtLowerLimit()
         {
            return( ( m_bArmLoweredRightLS == true ) ||
                    ( m_bArmLoweredLeftLS == true ) );
         }

      // Set the IntegratedSensor reported position.  Typically this is
      // used to "zero" the sensor. This only works with IntegratedSensor.
      // To set the selected sensor position regardless of what type it
      // is, see SetSelectedSensorPosition in the motor controller class.

      inline void ResetEncoders()
         {
            m_LeftFrontMotor_Master.SetPosition(units::angle::turn_t{0.0});
            m_LeftRearMotor_Follower.SetPosition(units::angle::turn_t{0.0});
            m_RightRearMotor_Master.SetPosition(units::angle::turn_t{0.0});
            m_RightFrontMotor_Follower.SetPosition(units::angle::turn_t{0.0});
         }

      // Methods.

      double GetShooterVelocityMetersPerSecond();

      // Xbox Controllers

      frc::XboxController m_DriveController{ 0 };
      frc::XboxController m_OperatorController{ 1 };

      // *------------------------------------------*
      // * Drive Train Motors/MotorControllerGroups *
      // *------------------------------------------*

      // https://docs.wpilib.org/en/stable/docs/software/hardware-apis/motors/wpi-drive-classes.html
      // Many FRC drivetrains have more than 1 motor on each side. In
      // order to use these with DifferentialDrive, the motors on each
      // side have to be collected into a single MotorController,
      // using the MotorControllerGroup class. This robot uses a 4 motor
      // (2 per side) drivetrain. To extend to more motors, simply create
      // the additional controllers and pass them all into the
      // MotorController group constructor (it takes an arbitrary number
      // of inputs).

      // Note: The parameter is the CAN device ID corresponding to the
      // motor controller.

      // Create the right side Motor and MotorControllerGroup instances.
      // A motor controller group allows multiple MotorController objects
      // to be linked together.

      
// *******************
// * GMS - Phoenix 6 *
// *******************

//      WPI_TalonFX m_RightRearMotor_Master{ 1 };
//      WPI_TalonFX m_RightFrontMotor_Follower{ 2 };

      hardware::TalonFX m_RightRearMotor_Master{ 1 };
      hardware::TalonFX m_RightFrontMotor_Follower{ 2 };

      frc::MotorControllerGroup m_RightMotortCtrlGroup {
         m_RightRearMotor_Master,
         m_RightFrontMotor_Follower };

      // Create the left side Motor and MotorControllerGroup instances.
      // A motor controller group allows multiple MotorController objects
      // to be linked together.

//      WPI_TalonFX m_LeftFrontMotor_Master{ 3 };
//      WPI_TalonFX m_LeftRearMotor_Follower{ 4 };

      hardware::TalonFX m_LeftFrontMotor_Master{ 3 };
      hardware::TalonFX m_LeftRearMotor_Follower{ 4 };

      frc::MotorControllerGroup m_LeftMotortCtrlGroup {
         m_LeftFrontMotor_Master,
         m_LeftRearMotor_Follower };

      // *-------------------------------*
      // * Drivetrain Differential Drive *
      // *-------------------------------*

      // Create a Differential Drive.  A differential drive class is a
      // class for driving differential drive/skid-steer drive platforms
      // such as the Kit of Parts drive base, "tank drive", or West Coast
      // Drive.

      // These drive bases typically have drop-center / skid-steer with
      // two or more wheels per side (e.g., 6WD or 8WD).  This class takes
      // a MotorController per side.  For four and six motor drivetrains,
      // construct and pass in MotorControllerGroup instances.

      // A differential drive robot has left and right wheels separated by
      // an arbitrary width.  To pass multiple motors per side, use a
      // MotorControllerGroup.  If a motor needs to be inverted, do so
      // before passing it in.

      // Each Drive() function provides different inverse kinematic
      // relations for a differential drive robot.  Motor outputs for the
      // right side are negated, so motor direction inversion by the user
      // is usually unnecessary.

      // The positive X axis points ahead, the positive Y axis points to
      // the right, and the positive Z axis points down.  Rotations follow
      // the right-hand rule, so clockwise rotation around the Z axis is
      // positive (i.e. Rotation to the right).

      // Inputs smaller then 0.02 will be set to 0, and larger values will
      // be scaled so that the full range is still used.  This deadband
      // value can be changed with SetDeadband().

      //-JJB - This came from the DifferentialDrive.h class header.
      // If a motor needs to be inverted, do so before passing it in.

      frc::DifferentialDrive m_DifferentialDrive{
         m_LeftMotortCtrlGroup,        // Left side motor controller group
         m_RightMotortCtrlGroup };     // Right side motor controller group

      // *----------------------------------------------*
      // * Arm Raise/Lower Motors/MotorControllerGroups *
      // *----------------------------------------------*

      // Note: The parameter is the CAN device ID corresponding to the
      // motor controller.

      // Create the right and left Motor and MotorControllerGroup instances.
      // A motor controller group allows multiple MotorController objects
      // to be linked together.

      WPI_TalonFX m_RightArmMotor_Master{ 5 };
      WPI_TalonFX m_LeftArmMotor_Follower{ 6 };

      // Green is Lowering, Red is Raising.

      frc::MotorControllerGroup m_ArmMotortCtrlGroup {
         m_RightArmMotor_Master,
         m_LeftArmMotor_Follower };

      // *--------------*
      // * Intake Motor *
      // *--------------*

      WPI_TalonSRX m_IntakeMotor{ 7 };

      // *-------------------------------------*
      // * Shooter Motors/MotorControllerGroup *
      // *-------------------------------------*

      // Note: The parameter is the CAN device ID corresponding to the
      // motor controller.

      // Create the right and left Motor and MotorControllerGroup instances.
      // A motor controller group allows multiple MotorController objects
      // to be linked together.

      WPI_TalonFX m_RightShooterMotor_Master{ 10 };
      WPI_TalonFX m_LeftShooterMotor_Follower{ 11 };

      frc::MotorControllerGroup m_ShooterMotortCtrlGroup {
         m_RightShooterMotor_Master,
         m_LeftShooterMotor_Follower };

      static constexpr units::inch_t SHOOTER_WHEEL_RADIUS_IN_INCHES = 3_in;
      static constexpr units::meter_t SHOOTER_WHEEL_RADIUS_IN_METERS = SHOOTER_WHEEL_RADIUS_IN_INCHES;


      // Sensor Type:         Talon FX Integrated Sensor
      // Units per Rotation:  2048

      static constexpr int TALON_FX_COUNTS_PER_REVOLUTION = 2048;
                                       // Talon FX encoder counts per
                                       // revolution of the motor shaft

      // *---------------------*
      // * Duty Cycle Encoders *
      // *---------------------*

      frc::DutyCycleEncoder m_LeftArmStaticEncoder{ 0 };        // Arm Left Side Encoder
      frc::DutyCycleEncoder m_RightArmStaticEncoder{ 1 };       // Arm Right Side Encoder

      // *----------------*
      // * Limit Switches *
      // *----------------*

      frc::DigitalInput m_bArmLoweredLeftLimitSwitch{ 2 };      // Arm Lowered Left Limit Switch
      frc::DigitalInput m_bArmLoweredRightLimitSwitch{ 5 };     // Arm Lowered Right Limit Switch
      frc::DigitalInput m_bArmRaisedRightLimitSwitch{ 4 };      // Arm Raised Right Limit Switch
      frc::DigitalInput m_bArmRaisedLeftLimitSwitch{ 3 };       // Arm Raised Left Limit Switch
//-JJB - These need accessor methods
      bool m_bArmLoweredLeftLS;             // Arm Lowered Left Limit Switch Flag
      bool m_bArmLoweredRightLS;            // Arm Lowered Right Limit Switch Flag
      bool m_bArmRaisedRightLS;             // Arm Raised Right Limit Switch Flag
      bool m_bArmRaisedLeftLS;              // Arm Raised Left Limit Switch Flag

      // *--------------------*
      // * Magazine Photoeyes *
      // *--------------------*

      // IMPORTANT NOTE.  PLEASE READ.
      // Note: The photoeyes are configured to be normally closed (NO)
      // which means the sensor will return a value of true (1) when the
      // position is empty, and a false (0) when there is a ball in the
      // position.

      frc::DigitalInput m_PhotoEye{ 8 };    // Photoeye

      bool m_bNotePresentPosition;          // Note present in position 2 flag

      //photon::PhotonCamera m_Camera{"cam1"};

      
   private:
};
