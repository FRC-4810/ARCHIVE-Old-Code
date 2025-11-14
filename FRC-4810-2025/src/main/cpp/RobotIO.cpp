//---------------------------------------------------------------------------
//
// RobotIO.cpp
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 17-Feb-22  JJB       Class created.
// 
//---------------------------------------------------------------------------
//
// References:
// com.ctre.phoenix.motorcontrol.can.WPI_TalonFX Class Reference
// https://store.ctr-electronics.com/content/api/java/html/classcom_1_1ctre_1_1phoenix_1_1motorcontrol_1_1can_1_1_w_p_i___talon_f_x.html
//
// com.ctre.phoenix.motorcontrol.can.TalonFX Class Reference
// https://store.ctr-electronics.com/content/api/java/html/classcom_1_1ctre_1_1phoenix_1_1motorcontrol_1_1can_1_1_talon_f_x.html
//
// Notes:
// https://docs.ctre-phoenix.com/en/latest/ch14_MCSensor.html#sensor-check-with-motor-drive
// Sensor phase describes the relationship between the motor output
// direction (positive vs negative) and sensor velocity (positive vs
// negative).  For soft-limits and closed-loop features to function
// correctly, the sensor measurement and motor output must be “in-phase”.
//
// Note: Talon FX automatically phases your sensor for you.  It will
// always be correct, provided you use the getSelected* API and have
// configured the selected feedback type to be integrated sensor.
//---------------------------------------------------------------------------

#include "RobotIO.h"                   // Controlled hardware class definition

#include <frc/smartdashboard/SmartDashboard.h>

// https://www.chiefdelphi.com/t/include-wpi-numbers-not-working-after-we-updated-wpilib-to-the-2023-version/424267
// As mentioned at New for 2023 — FIRST Robotics Competition documentation 6, the std numbers header should be used instead (ie #include <numbers>).
// https://docs.wpilib.org/en/stable/docs/yearly-overview/yearly-changelog.html
//-JJB #include <numbers>
#include <numbers>

//-JJB C:\Users\iamro\.gradle\caches\8.11\transforms\be4aaa728fdcee242249e072e2efdf40\transformed\tools-25.1.0-headers\ctre\phoenix6\signals\SpnEnums.hpp

//-JJB - Phoenix V6 API .PDF
//-JJB https://v6.docs.ctr-electronics.com/_/downloads/en/stable/pdf/

#include "ctre/phoenix6/signals/SpnEnums.hpp"
#include "ctre/phoenix6/spns/SpnValue.hpp"

using namespace ctre::phoenix6;

//-------------------------------------------------------------------

RobotIO::RobotIO()
{
   // printf( "Enter RobotIO Constructor\n" );
}

//-------------------------------------------------------------------

// Initialize all devices on the robot.

void RobotIO::RobotInit()
{
   // *---------------------------------*
   // * Chassis Hardware Initialization *
   // *---------------------------------*

   // Done in SwerveModule.cpp 

   // *----------------------------------*
   // * Elevator Hardware Initialization *
   // *----------------------------------*

   // *------------------------------------------*
   // * Configure Left Motor Talon FX Controller *
   // *------------------------------------------*

   // Source:
   // https://v6.docs.ctr-electronics.com/en/2024/docs/hardware-reference/talonfx/index.html
   // Directions are defined as looking down the shaft toward the motor
   // casing (The "face of the motor").
   // Clockwise 

   // Talon FX motor controllers by default spin in a counterclockwise
   // direction when considered from the front of the motor, meaning a
   // positive motor output will result in counterclockwise rotation. 

   // Key points about Talon FX spin direction:
   // Counterclockwise is positive. Setting a positive value to the motor
   // will rotate it counterclockwise.


   // https://v5.docs.ctr-electronics.com/en/stable/ch13_MC.html

   // You can use Talon FX’s ConfigStatorCurrentLimit method to dial in how strong the brake is.

   // Configure TalonFX Controller. Restore Factory Defaults.

   configs::TalonFXConfiguration leftMotor_MasterConfig{};

   // Set the duty cycle ramp up period (Takes 0.8s to go from 0 to 100%), and
   // limit the supply current to a maximum of 35 amps (40A fuse).

   leftMotor_MasterConfig.OpenLoopRamps.WithDutyCycleOpenLoopRampPeriod( 0.8_s );
   leftMotor_MasterConfig.CurrentLimits.WithSupplyCurrentLimit( 35_A );
   leftMotor_MasterConfig.MotorOutput.Inverted =
      phoenix6::signals::InvertedValue::CounterClockwise_Positive;

   // *-------------------------------------------*
   // * Configure Right Motor Talon FX Controller *
   // *-------------------------------------------*

   // Configure TalonFX Controller. Restore Factory Defaults.

   configs::TalonFXConfiguration rightMotor_FollowerConfig{};

   // Set the duty cycle ramp up period (Takes 0.8s to go from 0 to 100%), and
   // limit the supply current to a maximum of 35 amps (40A fuse).

   rightMotor_FollowerConfig.OpenLoopRamps.WithDutyCycleOpenLoopRampPeriod( 0.8_s );
   rightMotor_FollowerConfig.CurrentLimits.WithSupplyCurrentLimit( 35_A );

   // Apply the Motor Controller Configurations.

   m_LeftElevatorMotor_Master.GetConfigurator().Apply( leftMotor_MasterConfig );
   m_RightElevatorMotor_Follower.GetConfigurator().Apply( rightMotor_FollowerConfig );

   // Set the right motor Talon to follow the left motor Talon's output
   // while ignoring the master's invert setting.

   m_RightElevatorMotor_Follower.SetControl(
      controls::Follower{
         m_LeftElevatorMotor_Master.GetDeviceID(),
                                       // Master ID - Device ID of Master to follow
         false});                      // OpposeMasterDirection
                                       // false - Motor invert to match the master's
                                       //    configured Invert. Typical when master
                                       //    and follower are mechanically linked and
                                       //    spin in the same direction.
                                       // true - Motor invert to oppose the master's
                                       //    configured Invert. Typical when the the
                                       //    master and follower mechanically spin in
                                       //    opposite directions.

   // *----------------------------------------------------*
   // * Configure Chute Release Motor Talon SRX Controller *
   // *----------------------------------------------------*

   // Set Neutral Mode Configuration
   // When the motor output transitions to neutral, the motors free spin
   // (coast) in the last direction they were driven.  If the Talon is set
   // to "coast" neutral mode, then this is expected.  The neutral mode
   // can also be set to "brake" to electrically common the motor leads
   // during neutral, causing a deceleration that combats the spinning
   // motor motion.

//-JJB - These notes refer to the Talon SX.  See if there is a corresponding one for the SRX
   // SetNeutralMode() can be used to change the neutral mode on the fly.
   // The Talon FX's ConfigStatorCurrentLimit method can be used to dial
   // in how strong the brake is.

   m_ChuteReleaseMotor.SetNeutralMode( NeutralMode::Coast );

   // Set Ramping Configuration
   // The motor controller can be set to honor a ramp rate to prevent
   // instantaneous changes in throttle.  This ramp rate is in effect
   // regardless of which mode is selected (throttle, follower, or
   // closed-loop).

   m_ChuteReleaseMotor.ConfigOpenloopRamp( 0.8 );

   // *------------------------------------------------------------*
   // * Configure Algae Arm Raise/Lower Motor Talon SRX Controller *
   // *------------------------------------------------------------*

   // Set Neutral Mode Configuration
   // When the motor output transitions to neutral, the motors free spin
   // (coast) in the last direction they were driven.  If the Talon is set
   // to "coast" neutral mode, then this is expected.  The neutral mode
   // can also be set to "brake" to electrically common the motor leads
   // during neutral, causing a deceleration that combats the spinning
   // motor motion.

   m_AlgaeArmRaiseLowerMotor.SetNeutralMode( NeutralMode::Coast );

   // Set Ramping Configuration
   // The motor controller can be set to honor a ramp rate to prevent
   // instantaneous changes in throttle.  This ramp rate is in effect
   // regardless of which mode is selected (throttle, follower, or
   // closed-loop).

   m_AlgaeArmRaiseLowerMotor.ConfigOpenloopRamp( 0.8 );

   // *-------------------------------------------*
   // * Configure Climb Motor Talon SX Controller *
   // *-------------------------------------------*

   // Configure TalonFX Controller. Restore Factory Defaults.

   configs::TalonFXConfiguration ClimbMotorConfig{};

   // Set the duty cycle ramp up period (Takes 0.8s to go from 0 to 100%), and
   // limit the supply current to a maximum of 35 amps (40A fuse).

   ClimbMotorConfig.OpenLoopRamps.WithDutyCycleOpenLoopRampPeriod( 0.8_s );
   ClimbMotorConfig.CurrentLimits.WithSupplyCurrentLimit( 35_A );

   // Apply the Motor Controller Configurations.

   m_ClimbMotor.GetConfigurator().Apply( ClimbMotorConfig );
}

//-------------------------------------------------------------------

// Update the status of all input devices on the robot.

void RobotIO::UpdateInputStatus()
{
   // *------------------------------*
   // * Update Discrete Input Status *
   // *------------------------------*

   // Note: The photoeyes are configured to be normally open (NO). The 
//-JJB - Finish this...

   // which
   // means the sensor will return a value of true (1) when the position
   // is empty, and a false (0) when there is a ball in the position.

   // Elevator Lowered Front Limit Switch.

   if ( m_ElevatorLowerFrontLimitSwitch.Get() == true )
   {
      m_bElevatorLowerFrontLS = false;
   }

   else
   {
      m_bElevatorLowerFrontLS = true;
   }

   // Elevator Lower Rear Limit Switch.

   if ( m_ElevatorLowerRearLimitSwitch.Get() == true )
   {
      m_bElevatorLowerRearLS = false;
   }

   else
   {
      m_bElevatorLowerRearLS = true;
   }

   // Elevator Raised Front Limit Switch.

   if ( m_ElevatorUpperFrontLimitSwitch.Get() == true )
   {
      m_bElevatorUpperFrontLS = false;
   }

   else
   {
      m_bElevatorUpperFrontLS = true;
   }

   // Elevator Raised Rear Limit Switch.

   if ( m_ElevatorUpperRearLimitSwitch.Get() == true )
   {
      m_bElevatorUpperRearLS = false;
   }

   else
   {
      m_bElevatorUpperRearLS = true;
   }

   // *------------------------------*
   // * Chute Coral Present Photoeye *
   // *------------------------------*

   if ( m_ChutePhotoEye.Get() == true )
   {
      m_bCoralPresent = false;
   }

   else
   {
      m_bCoralPresent = true;
   }

   // *------------------------------*
   // * Update Discrete Input Status *
   // *------------------------------*

   frc::SmartDashboard::PutBoolean(
      "Lower Front Limit",             // Key name
      m_bElevatorLowerFrontLS );       // Value

   frc::SmartDashboard::PutBoolean(
      "Lower Rear Limit",              // Key name
       m_bElevatorLowerRearLS );       // Value

   frc::SmartDashboard::PutBoolean(
      "Upper Front Limit",             // Key name
      m_bElevatorUpperFrontLS );       // Value

   frc::SmartDashboard::PutBoolean(
      "Upper Rear Limit",              // Key name
      m_bElevatorUpperRearLS );        // Value

   frc::SmartDashboard::PutBoolean(
      "Chute Coral Present",           // Key name
      m_bCoralPresent );               // Value

   frc::SmartDashboard::PutNumber(
      "Elevator Position",             // Key name
      GetElevatorPosition() );         // Value
}
