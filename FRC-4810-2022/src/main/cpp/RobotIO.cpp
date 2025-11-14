//---------------------------------------------------------------------------
//
// RobotIO.cpp
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 17-Feb-22  JJB       Class created.
// 26-Feb-22  SS        Magazine / Intake Motors added
// 26-feb-22  SS        Climb Motors Added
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
//#include <numbers>


//-------------------------------------------------------------------

RobotIO::RobotIO()
{
   // printf( "Enter RobotIO Constructor\n" );

   m_bBallPresentPosition1 = false;
   m_bBallPresentPosition2 = false;

   m_bLeftClimbInLowerPosition = false;
   m_bLeftClimbInRaisedPosition = false;
   m_bRightClimbInLowerPosition = false;
   m_bRightClimbInRaisedPosition = false;

   // Initialize Timers.

   m_pPos1DebounceTimer = new frc::Timer();
   m_pPos1DebounceTimer->Reset();

   m_pPos2DebounceTimer = new frc::Timer();
   m_pPos2DebounceTimer->Reset();
}

//-------------------------------------------------------------------

// Initialize all devices on the robot.

void RobotIO::DeviceInitialization()
{
   ChassisHardwareInitialization();

/*
   // *--------*
   // * Intake *
   // *--------*

   m_IntakeMotor.ConfigOpenloopRamp( 0.2 );
   m_IntakeRaiseLowerMotorLF.ConfigOpenloopRamp( 0.8 );
   m_IntakeRaiseLowerMotorRF.ConfigOpenloopRamp( 0.8 );

   // *----------*
   // * Magazine *
   // *----------*

    m_MagazinePosition2Motor.ConfigOpenloopRamp( 0.2 );

   // *---------*
   // * Shooter *
   // *---------*

   // Set Motion Magic gains in slot0 - see documentation
   m_ShooterMotor.SelectProfileSlot( 0, 0 );

   m_ShooterMotor.ConfigOpenloopRamp( 0.8 );

   // *---------*
   // * CLIMB
   // *---------*

   m_ClimbMotor.SelectProfileSlot( 0, 0 );

   m_ClimbMotor.ConfigOpenloopRamp( 0.8 );
   m_ClimbMotorFollower.ConfigOpenloopRamp( 0.8 );
*/
}

//-------------------------------------------------------------------

void RobotIO::ChassisHardwareInitialization()
{
   // *--------------------------*
   // * Restore Factory Defaults *
   // *--------------------------*

   // Configure all persistent settings to their default values to ensure
   // the motor controllers is restored to a known state.  This prevents
   // unexpected behavior, and leads to only configuring the setting that
   // will be intentionally changed.

   m_RightFrontMotor_Follower.ConfigFactoryDefault();
   m_RightRearMotor_Master.ConfigFactoryDefault();

   m_LeftFrontMotor_Master.ConfigFactoryDefault();
   m_LeftRearMotor_Follower.ConfigFactoryDefault();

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

   m_RightFrontMotor_Follower.Follow( m_RightRearMotor_Master );
   m_LeftRearMotor_Follower.Follow( m_LeftFrontMotor_Master );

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

//-JJB - Check these before enabling.
//   m_RightRearMotor_Master.SetNeutralMode( NeutralMode.Brake );

   // *---------------------------*
   // * Set Rampimg Configuration *
   // *---------------------------*

   // The motor controller can be set to honor a ramp rate to prevent
   // instantaneous changes in throttle.  This ramp rate is in effect
   // regardless of which mode is selected (throttle, follower, or
   // closed-loop).

   // Set the ramp by setting the time from neutral to full.

   m_RightRearMotor_Master.ConfigOpenloopRamp( 0.8 );
   m_RightFrontMotor_Follower.ConfigOpenloopRamp( 0.8 );

   m_LeftFrontMotor_Master.ConfigOpenloopRamp( 0.8 );
   m_LeftRearMotor_Follower.ConfigOpenloopRamp( 0.8 );

   // *------------------------------*
   // * Initialize The Feedback Type *
   // *------------------------------*

   // https://www.chiefdelphi.com/t/falcon-500-encoder-problems/376257

   // When you are setting up the Falcon, set the FeedbackDevice to
   // FeedbackDevice.IntegratedSensor.  After that you should be able
   // to get/set values with the SelectedSensor methods.

   m_RightRearMotor_Master.ConfigSelectedFeedbackSensor(
      ctre::phoenix::motorcontrol::FeedbackDevice::IntegratedSensor );

   m_LeftFrontMotor_Master.ConfigSelectedFeedbackSensor(
      ctre::phoenix::motorcontrol::FeedbackDevice::IntegratedSensor );

   // *---------------------------------*
   // * Initialize The Position Sensors *
   // *---------------------------------*

   // Set the sensor position of the two master motors to 0 (in raw sensor
   // units).

   m_RightRearMotor_Master.SetSelectedSensorPosition( 0.0 );
   m_LeftFrontMotor_Master.SetSelectedSensorPosition( 0.0 );

   // Sets the phase of the sensor.  Use when controller forward/reverse
   // output doesn't correlate to appropriate forward/reverse reading of
   // sensor. Pick a value so that positive PercentOutput yields a
   // positive change in sensor.  After setting this, user can freely
   // call SetInverted() with any value.
//-JJB - This does nothing
//-JJB    m_LeftFrontMotor_Master.SetSensorPhase( true );



}

//-------------------------------------------------------------------

// Update the status of all input devices on the robot.

// Note: The photoeyes are configured to be normally closed (NO) which
// means the sensor will return a value of true (1) when the position
// is empty, and a false (0) when there is a ball in the position.

void RobotIO::UpdateInputStatus()
{
   // The Talon FX has a sensor integrated into the controller.  This is
   // necessary for the brushless commutation and allows the user to use
   // the Talon FX with a high resolution sensor without attaching any
   // extra hardware.

   // *-------------------------*
   // * Get Right Side Position *
   // *-------------------------*

   // Get the selected sensor position (in raw sensor units).

   double rightMasterSensorCounts = m_RightRearMotor_Master.GetSelectedSensorPosition();

   frc::SmartDashboard::PutNumber(
      "Right Chassis Sensor Counts",    // Key name
      (double)rightMasterSensorCounts ); // Value (double)

   units::meter_t rightDistanceInMeters = RobotIO::NativeUnitsToDistanceMeters(
      rightMasterSensorCounts );

   frc::SmartDashboard::PutNumber(
      "Right Chassis Position (m)",    // Key name
      (double)rightDistanceInMeters ); // Value (double)

   // *------------------------*
   // * Get Left Side Position *
   // *------------------------*

   // Get the selected sensor position (in raw sensor units).

   double leftMasterSensorCounts = m_LeftFrontMotor_Master.GetSelectedSensorPosition();

   frc::SmartDashboard::PutNumber(
      "Left Chassis Sensor Counts",    // Key name
      (double)leftMasterSensorCounts ); // Value (double)

   units::meter_t leftDistanceInMeters = RobotIO::NativeUnitsToDistanceMeters(
      leftMasterSensorCounts );

   frc::SmartDashboard::PutNumber(
      "Left Chassis Position (m)",     // Key name
      (double)leftDistanceInMeters );  // Value (double)











   // Photoeye 1.

   if ( PhotoEye1.Get() == true )
   {
      m_bBallPresentPosition1 = false;
   }

   else
   {
      m_bBallPresentPosition1 = true;
   }

   // Photoeye 2.

   if ( PhotoEye2.Get() == true )
   {
      m_bBallPresentPosition2 = false;
   }

   else
   {
      m_bBallPresentPosition2 = true;
   }

   // *-------------------------------------------------------------------------*
   // * Left Side Lower Prox (When Facing forward) - Normally Closed NC Contact *
   // *-------------------------------------------------------------------------*

   if ( Prox_01.Get() == false )
   {
      if ( m_bLeftClimbInLowerPosition == false )
      {
         // printf( ">>> Prox 01 - Left Lowered On.\n" );
      }

      m_bLeftClimbInLowerPosition = true;
   }

   else // if ( Prox_01.Get() == true )
   {
      if ( m_bLeftClimbInLowerPosition == true )
      {
         // printf( ">>> Prox 01 - Left Lowered Off.\n" );
      }

      m_bLeftClimbInLowerPosition = false;
   }

   // *-------------------------------------------------------------------------*
   // * Left Side Raise Prox (When Facing forward) - Normally Closed NC Contact *
   // *-------------------------------------------------------------------------*

   if ( Prox_02.Get() == false )
   {
      if ( m_bLeftClimbInLowerPosition == false )
      {
         // printf( ">>> Prox 02 - Left Raised On.\n" );
      }

      m_bLeftClimbInRaisedPosition = true;
   }

   else // if ( Prox_01.Get() == true )
   {
      if ( m_bLeftClimbInLowerPosition == true )
      {
         // printf( ">>> Prox 01 - Left Lowered Off.\n" );
      }

      m_bLeftClimbInLowerPosition = false;
   }





//   m_bRightClimbInLowerPosition = false;
//   m_bRightClimbInRaisedPosition = false;




   if ( Prox_03.Get() == false )       // Right Lower (When facing forward)
   {
      // printf( ">>> Prox 03 - Right Lower On.\n" );
   }

   if ( Prox_04.Get() == false )       // Right Raise (When Facing Forward)
   {
      // printf( ">>> Prox 04 - Right Raise On.\n" );
   }
}

//-------------------------------------------------------------------

// Measured:  1 rotation of a 3 inch wheel = 19 3/8 inches (19.375)
//
//    19.375 inches = 49.2125 Centimeters
//    49.2125 Centimeters = 0.492125 meters
//
// Therefore, one turn of a 3 inch drive wheel is just under half a meter

// There is an 8:1 ration of the pinion gear to the drive gear
// Therefore, the shaft of the motor will have turned 8 times, so the
// number of sensor counts would be 1024 x 8 = Roughly 8192 counts


units::meter_t RobotIO::NativeUnitsToDistanceMeters(
   double p_dSensorCounts )               // Native unit count from sensor
{
	double motorRotations = (double)p_dSensorCounts / COUNTS_PER_REVOLUTION;
	double wheelRotations = motorRotations / SENSOR_GEAR_RATIO;
	units::meter_t position = wheelRotations * ( 2 * std::numbers::pi * WHEEL_RADIUS_IN_INCHES );
	return( position );
}
