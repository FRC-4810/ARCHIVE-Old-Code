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

   // *--------------------------*
   // * Restore Factory Defaults *
   // *--------------------------*

   // Configure all persistent settings to their default values to ensure
   // the motor controllers is restored to a known state.  This prevents
   // unexpected behavior, and leads to only configuring the setting that
   // will be intentionally changed.
   configs::TalonFXConfiguration driveMotorsConfig = configs::TalonFXConfiguration{};

   driveMotorsConfig.OpenLoopRamps.WithDutyCycleOpenLoopRampPeriod( 0.8 );
   driveMotorsConfig.Feedback.WithFeedbackSensorSource(ctre::phoenix6::signals::FeedbackSensorSourceValue::RotorSensor);

   m_RightFrontMotor_Follower.GetConfigurator().Apply(driveMotorsConfig);
   m_RightRearMotor_Master.GetConfigurator().Apply(driveMotorsConfig);

   m_LeftFrontMotor_Master.GetConfigurator().Apply(driveMotorsConfig);
   m_LeftRearMotor_Follower.GetConfigurator().Apply(driveMotorsConfig);

   m_RightArmMotor_Master.ConfigFactoryDefault();
   m_LeftArmMotor_Follower.ConfigFactoryDefault();

   m_RightShooterMotor_Master.ConfigFactoryDefault();
   m_LeftShooterMotor_Follower.ConfigFactoryDefault();

   // *-----------------------------------*
   // * Set Master/Follower Configuration *
   // *-----------------------------------*

   // Since the chassis drive system requires multiple motors, there are
   // multiple motor controllers. The Follower feature of the Talon FX/SRX
   // (and Victor SPX) is a convenient method to keep two or more motor
   // controller outputs consistent.

   // Set the control mode and output value so that this motor controller
   // will follow another motor controller (Currently supports following
   // Victor SPX and Talon SRX).

   m_RightFrontMotor_Follower.SetControl(controls::Follower{m_RightRearMotor_Master.GetDeviceID(), false});  //Set Follower to follow leader, false = don't invert.
   m_LeftRearMotor_Follower.SetControl(controls::Follower{m_LeftFrontMotor_Master.GetDeviceID(), false});;

   m_LeftArmMotor_Follower.Follow( m_RightArmMotor_Master );

   m_LeftShooterMotor_Follower.Follow( m_RightShooterMotor_Master );

   // *----------------------------------------*
   // * Set Rotational Direction Configuration *
   // *----------------------------------------*

   // Note: Clockwise/Counter-Clockwise are based on looking at the motor
   // from the end of the shaft towards the motor casing.

   // Therefore, on the 4810 Differential Drive Chassis, the right-side
   // motors should be turning Counter-Clockwise (CCW) to go forward and
   // the left-side motors should be turning Clockwise (CW) to go forward.

   // Note: Motors are currently spinning counter-clockwise.
   // Counter-Clockwise (CCW) is when the motor is positive (and
   // displaying green).

   // Inverts the hbridge output of the motor controller in relation to
   // the master if present.  This does not impact sensor phase and
   // should not be used to correct sensor polarity.

//-JJB --------------------------------------------------------------
//-JJB - WARNING: These settings cause things not to work.
//-JJB   See the notes regarding the DifferentialDrive class inverting the
//-JJB   right side motors (Motor outputs for the right side are negated,
//-JJB   so motor direction inversion by the user is usually unnecessary.
//
//   m_RightRearMotor_Master.SetInverted( TalonFXInvertType::CounterClockwise );
//   m_RightFrontMotor_Follower.SetInverted( TalonFXInvertType::FollowMaster );
//
//   m_LeftFrontMotor_Master.SetInverted( TalonFXInvertType::Clockwise );
//   m_LeftRearMotor_Follower.SetInverted( TalonFXInvertType::FollowMaster );
//-JJB - WARNING: These settings cause things not to work.
//-JJB --------------------------------------------------------------

   // Flashing Green With This
   // Forward throttle is applied. Blink rate is proportional to Duty Cycle 
//-JJB - Running Backwards as on Monday 2/12 - What happened?
//-JJB    m_RightArmMotor_Master.SetInverted( TalonFXInvertType::Clockwise );
   m_RightArmMotor_Master.SetInverted( TalonFXInvertType::CounterClockwise );

   m_RightShooterMotor_Master.SetInverted( TalonFXInvertType::Clockwise );
   m_LeftShooterMotor_Follower.SetInverted( TalonFXInvertType::Clockwise );

   // *--------------------------------*
   // * Set Neutral Mode Configuration *
   // *--------------------------------*

   // When the motor output transitions to neutral, the motors free spin
   // (coast) in the last direction they were driven.  If the Talon is set
   // to “coast” neutral mode, then this is expected.  The neutral mode
   // can also be set to “brake” to electrically common the motor leads
   // during neutral, causing a deceleration that combats the spinning
   // motor motion.

   // SetNeutralMode() can be used change the neutral mode on the fly.
   // The Talon FX’s ConfigStatorCurrentLimit method to dial in how
   // strong the brake is.

   m_IntakeMotor.SetNeutralMode( NeutralMode::Coast );
   m_RightShooterMotor_Master.SetNeutralMode( NeutralMode::Coast );
   m_LeftShooterMotor_Follower.SetNeutralMode( NeutralMode::Coast );

   // *---------------------------*
   // * Set Ramping Configuration *
   // *---------------------------*

   // The motor controller can be set to honor a ramp rate to prevent
   // instantaneous changes in throttle.  This ramp rate is in effect
   // regardless of which mode is selected (throttle, follower, or
   // closed-loop).

   // Set the ramp by setting the time from neutral to full.

//-GMS - Moved to Configs setting

//   m_RightRearMotor_Master.ConfigOpenloopRamp( 0.8 );
//   m_RightFrontMotor_Follower.ConfigOpenloopRamp( 0.8 );

//   m_LeftFrontMotor_Master.ConfigOpenloopRamp( 0.8 );
//   m_LeftRearMotor_Follower.ConfigOpenloopRamp( 0.8 );

   m_RightArmMotor_Master.ConfigOpenloopRamp( 0.8 );
   m_LeftArmMotor_Follower.ConfigOpenloopRamp( 0.8 );

   m_IntakeMotor.ConfigOpenloopRamp( 0.2 );

   m_RightShooterMotor_Master.ConfigOpenloopRamp( 0.8 );
   m_LeftShooterMotor_Follower.ConfigOpenloopRamp( 0.8 );

   // *------------------------------*
   // * Initialize The Feedback Type *
   // *------------------------------*

   // https://www.chiefdelphi.com/t/falcon-500-encoder-problems/376257

   // When you are setting up the Falcon, set the FeedbackDevice to
   // FeedbackDevice.IntegratedSensor.  After that you should be able
   // to get/set values with the SelectedSensor methods.

//-GMS - moved to configuration setting

//   m_RightRearMotor_Master.ConfigSelectedFeedbackSensor(
//      ctre::phoenix::motorcontrol::FeedbackDevice::IntegratedSensor );

//   m_LeftFrontMotor_Master.ConfigSelectedFeedbackSensor(
//      ctre::phoenix::motorcontrol::FeedbackDevice::IntegratedSensor );

   m_RightArmMotor_Master.ConfigSelectedFeedbackSensor(
      ctre::phoenix::motorcontrol::FeedbackDevice::IntegratedSensor );

   m_RightShooterMotor_Master.ConfigSelectedFeedbackSensor(
      ctre::phoenix::motorcontrol::FeedbackDevice::IntegratedSensor );

   // *---------------------------------*
   // * Initialize The Position Sensors *
   // *---------------------------------*

   // Set the sensor position of the two master motors to 0 (in raw sensor
   // units).

//-GMS - phoenix 6

//   m_RightRearMotor_Master.SetSelectedSensorPosition( 0.0 );
     m_RightRearMotor_Master.SetPosition(units::angle::turn_t{0.0});
//   m_LeftFrontMotor_Master.SetSelectedSensorPosition( 0.0 );
     m_LeftFrontMotor_Master.SetPosition(units::angle::turn_t{0.0});


   ZeroArmPosition();

   m_RightShooterMotor_Master.SetSelectedSensorPosition( 0.0 );

   // *---------------------------*
   // * Reset Arm Position Sensor *
   // *---------------------------*

   // Note: Will be using the left sensor to control the arm.

//-JJB    m_LeftArmStaticEncoder.Reset();

//-JJB    m_RightArmStaticEncoder.Reset();
}

//-------------------------------------------------------------------

// Update the status of all input devices on the robot.

void RobotIO::UpdateInputStatus()
{
   // *------------------------------*
   // * Update Discrete Input Status *
   // *------------------------------*

   // Note: The photoeyes are configured to be normally closed (NO) which
   // means the sensor will return a value of true (1) when the position
   // is empty, and a false (0) when there is a ball in the position.

   // Intake Photoeye.

   if ( m_PhotoEye.Get() == true )
   {
      m_bNotePresentPosition = false;
   }

   else
   {
      m_bNotePresentPosition = true;
   }

   // Arm Lowered Left Limit Switch.

   if ( m_bArmLoweredLeftLimitSwitch.Get() == true )
   {
      m_bArmLoweredLeftLS = false;
   }

   else
   {
      m_bArmLoweredLeftLS = true;
   }

   // Arm Lowered Right Limit Switch.

   if ( m_bArmLoweredRightLimitSwitch.Get() == true )
   {
      m_bArmLoweredRightLS = false;
   }

   else
   {
      m_bArmLoweredRightLS = true;
   }

   // Arm Raised Right Limit Switch.

   if ( m_bArmRaisedRightLimitSwitch.Get() == true )
   {
      m_bArmRaisedRightLS = false;
   }

   else
   {
      m_bArmRaisedRightLS = true;
   }

   // Arm Raised Left Limit Switch.

   if ( m_bArmRaisedLeftLimitSwitch.Get() == true )
   {
      m_bArmRaisedLeftLS = false;
   }

   else
   {
      m_bArmRaisedLeftLS = true;
   }

   // *-------------------------------*
   // * Update Smart Dashboard Status *
   // *-------------------------------*

   // The Talon FX has a sensor integrated into the controller.  This is
   // necessary for the brushless commutation and allows the user to use
   // the Talon FX with a high resolution sensor without attaching any
   // extra hardware.

   // *-------------------------*
   // * Get Right Side Position *
   // *-------------------------*

   // Get the selected sensor position (in raw sensor units).

//-GMS - note, new method returns encoder values as rotations, not counts
   double rightMasterSensorCounts = m_RightRearMotor_Master.GetPosition().GetValueAsDouble();

   frc::SmartDashboard::PutNumber(
      "Right Chassis Sensor Counts",        // Key name
      (double)rightMasterSensorCounts );    // Value (double)

   // *------------------------*
   // * Get Left Side Position *
   // *------------------------*

   // Get the selected sensor position (in raw sensor units).

//-GMS - note, new method returns encoder values as rotations, not counts
   double leftMasterSensorCounts = m_LeftFrontMotor_Master.GetPosition().GetValueAsDouble();

   frc::SmartDashboard::PutNumber(
      "Left Chassis Sensor Counts",         // Key name
      (double)leftMasterSensorCounts );     // Value (double)

   // *---------------------*
   // * Intake Note Present *
   // *---------------------*

   frc::SmartDashboard::PutBoolean(
      "Intake Note Present",                // Key name
      m_bNotePresentPosition );             // Value

   // *-------------------------------*
   // * Arm Lowered Left Limit Switch *
   // *-------------------------------*

   frc::SmartDashboard::PutBoolean(
      "Arm Lowered Left LS",                // Key name
      m_bArmLoweredLeftLS );                // Value

   // *--------------------------------*
   // * Arm Lowered Right Limit Switch *
   // *--------------------------------*

   frc::SmartDashboard::PutBoolean(
      "Arm Lowered Right LS",               // Key name
      m_bArmLoweredRightLS );               // Value

   // *-------------------------------*
   // * Arm Raised Right Limit Switch *
   // *-------------------------------*

   frc::SmartDashboard::PutBoolean(
      "Arm Raised Right LS",                // Key name
      m_bArmRaisedRightLS );                // Value

   // *--------------------------------------*
   // * Arm Raised Left Limit Switch (DIO x) *
   // *--------------------------------------*

   frc::SmartDashboard::PutBoolean(
      "Arm Raised Left LS",                 // Key name
      m_bArmRaisedLeftLS );                 // Value

   // *-----------------------------*
   // * Arm Left Duty Cycle Encoder *
   // *-----------------------------*

   // Get if the sensor is connected. Uses the duty cycle frequency to
   // determine if the sensor is connected. By default, a value of
   // 100 Hz is used as the threshold, and this value can be changed
   // with SetConnectedFrequencyThreshold.

   frc::SmartDashboard::PutBoolean(
      "Arm Left Side Encoder Connected",         // Key name
      m_LeftArmStaticEncoder.IsConnected() );    // Value

   // *------------------------------*
   // * Arm Right Duty Cycle Encoder *
   // *------------------------------*

   // Get if the sensor is connected. Uses the duty cycle frequency to
   // determine if the sensor is connected. By default, a value of
   // 100 Hz is used as the threshold, and this value can be changed
   // with SetConnectedFrequencyThreshold.

   frc::SmartDashboard::PutBoolean(
      "Arm Right Side Encoder Connected",        // Key name
      m_RightArmStaticEncoder.IsConnected() );   // Value

   // *------------------------------*
   // * Arm Left Duty Cycle Position *
   // *------------------------------*

   // GetDistance - Get the distance the sensor has driven since the last
   // reset as scaled by the value from SetDistancePerRotation.

   // GetAbsolutePosition - Get the absolute position of the duty cycle
   // encoder encoder.  Will give an encoder absolute position relative
   // to the last reset. This could potentially be negative, which needs
   // to be accounted for.  This will not account for rollovers, and will
   // always be just the raw absolute position.

   // GetPositionOffset - Get the offset of position relative to the last
   // reset.  Will give an encoder absolute position relative to the last
   // reset. This could potentially be negative, which needs to be accounted
   //  for.

   frc::SmartDashboard::PutNumber(
      "Arm Left Side Encoder Position",               // Key name
//-JJB       m_LeftArmStaticEncoder.GetPositionOffset() );   // Value (double)
//-JJB - Eliminated...
      m_LeftArmStaticEncoder.GetDistance() );   // Value (double)

   frc::SmartDashboard::PutNumber(
      "Arm Left Side Encoder Absolute Position",      // Key name
      m_LeftArmStaticEncoder.GetAbsolutePosition() ); // Value (double)
//-JJB - Eliminated...
//-JJB       m_LeftArmStaticEncoder.GetDistance() );   // Value (double)

   // *-------------------------------*
   // * Arm Right Duty Cycle Position *
   // *-------------------------------*

   frc::SmartDashboard::PutNumber(
      "Arm Right Side Encoder Position",              // Key name
//-JJB - This doesn't seem to do anything with this sensor.  No values are displayed.
//-JJB       m_RightArmStaticEncoder.GetPositionOffset() );  // Value (double)
      m_RightArmStaticEncoder.GetDistance() );        // Value (double)

   // *------------------------*
   // * Get Talon Arm Position *
   // *------------------------*

   // Get the selected sensor position (in raw sensor units).

   double talonArmSensorCounts = m_RightArmMotor_Master.GetSelectedSensorPosition();

   frc::SmartDashboard::PutNumber(
      "Talon Arm Sensor Counts",        // Key name
      (double)talonArmSensorCounts );   // Value (double)

   // *------------------------*
   // * Get Shooter Current Velocity *
   // *------------------------*

   double CurrentVelocityMetersPerSecond = GetShooterVelocityMetersPerSecond();

   frc::SmartDashboard::PutNumber(
      "Current Shooter Speed",                        // Key name
      CurrentVelocityMetersPerSecond );               // Value
}

//-------------------------------------------------------------------

double RobotIO::GetShooterVelocityMetersPerSecond()
{
   // Get the current velocity of the shooter motor in encoder units (raw
   // sensor units) per 100ms.

   double talonShooterSensorVelocity =
      m_RightShooterMotor_Master.GetSelectedSensorVelocity();

   // Convert raw sensor (encoder) units per 100ms to units per second

   double velocityUnitsPerSecond = talonShooterSensorVelocity * 10.0;

   // Calculate the number of rotations per second (The Talon FX
   // Integrated Sensor has 2048 units per rotation).

   double rotationsUnitsPerSecond =
      velocityUnitsPerSecond / TALON_FX_COUNTS_PER_REVOLUTION;

   // Calculate the velocity in meters per second using the wheel radius.

   double VelocityMetersPerSecond =
      rotationsUnitsPerSecond *
      (2 * std::numbers::pi * SHOOTER_WHEEL_RADIUS_IN_METERS.value() );

   return( VelocityMetersPerSecond );
}
