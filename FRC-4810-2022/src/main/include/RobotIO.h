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
//
// https://stackoverflow.com/questions/45583473/include-errors-detected-in-vscode
//
//
// References:
// C:\Users\jjbra\.gradle\caches\transforms-3\83a53c18c19df5f914abde33ca4309b0\transformed\wpilibc-cpp-2022.4.1-headers\frc\motorcontrol\PWMTalonFX.h
// C:\Users\jjbra\.gradle\caches\transforms-3\420c57612dbce78ee5e4e08cf1f6bdd3\transformed\api-cpp-5.20.2-headers\ctre\Phoenix.h
// C:\Users\jjbra\.gradle\caches\transforms-3\17a99466af8cff96c5bdf9625cad0ad3\transformed\cci-sim-5.20.2-headers\ctre\phoenix\motorcontrol\FeedbackDevice.h
//---------------------------------------------------------------------------

#pragma once

#include <frc/XboxController.h>

#include <frc/motorcontrol/PWMTalonFX.h>
#include <frc/motorcontrol/MotorControllerGroup.h>
#include <frc/drive/DifferentialDrive.h>

#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/core.hpp>

#include "ctre/Phoenix.h"
#include "ctre/phoenix/motorcontrol/FeedbackDevice.h"

//#include "rev/ColorSensorV3.h"
//#include "rev/ColorMatch.h"

#include <frc/DigitalInput.h>
#include <frc/Encoder.h>
#include <frc/GenericHID.h>
#include <frc/Compressor.h>            // Climb Pneumatics Compressor
#include <frc/DoubleSolenoid.h>        // Climb Double Solenoid


#include "cameraserver/CameraServer.h"

#include <units/velocity.h> 

class RobotIO
{
   public:

      // Constructor/Destructor.

      RobotIO();
      ~RobotIO()
         { }

      // Device Initialization.

      void DeviceInitialization();

      void UpdateInputStatus();

      // Accessor Methods.

      inline bool BallPresentPosition1()
         { return( m_bBallPresentPosition1 == true ); }

      inline bool BallPresentPosition2()
         { return( m_bBallPresentPosition2 == true ); }

      inline bool MagazineFull()
         { return( ( m_bBallPresentPosition1 == true ) &&
                   ( m_bBallPresentPosition2 == true )  ); }

      inline void EnableCompressor()
         { m_Compressor.EnableDigital(); }

      inline void DisableCompressor()
         { m_Compressor.Disable(); }

      // Xbox Controllers

      frc::XboxController m_DriveController{ 0 };
      frc::XboxController m_OperatorController{ 1 };

      // *------------------------------------------*
      // * Drive Train Motors/MotorControllerGroups *
      // *------------------------------------------*

      // Note: The parameter is the CAN device ID corresponding to the
      // motor controller.

      // Create the right side Motor and MotorControllerGroup instances.
      // A motor controller group allows multiple MotorController objects
      // to be linked together.

      WPI_TalonFX m_RightRearMotor_Master{ 1 };
      WPI_TalonFX m_RightFrontMotor_Follower{ 2 };

      frc::MotorControllerGroup m_RightMotortCtrlGroup {
         m_RightRearMotor_Master,
         m_RightFrontMotor_Follower };

      // Create the left side Motor and MotorControllerGroup instances.
      // A motor controller group allows multiple MotorController objects
      // to be linked together.

      WPI_TalonFX m_LeftFrontMotor_Master{ 3 };
      WPI_TalonFX m_LeftRearMotor_Follower{ 4 };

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

      frc::DifferentialDrive m_DifferentialDrive{
         m_LeftMotortCtrlGroup,        // Left side motor controller group
         m_RightMotortCtrlGroup };     // Right side motor controller group









      // Intake Section.
      // Note:  will need to be plugged into port 1 on DIO on rio -SS

      WPI_TalonSRX m_IntakeMotor{7};        // Intake motor
      WPI_TalonSRX m_IntakeRaiseLowerMotorLF{5};
      WPI_TalonSRX m_IntakeRaiseLowerMotorRF{6};

      // Magazine Section.

      WPI_TalonSRX m_MagazinePosition1Motor{9};       // Magazine position 1 motor
                                                      //    Closest to intake
      WPI_TalonSRX m_MagazinePosition2Motor{8};       // Magazine position 2 motor
                                                      //    Closest to shooter

      // Shooter Section.

      WPI_TalonFX m_ShooterMotor{ 12 };               // Shooter motor

      // Climb Section

      WPI_TalonFX m_ClimbMotor{14};
      WPI_TalonFX m_ClimbMotorFollower{13};

      // *-------------------------------------*
      // * Climb Tilt Compressor And Solenoids *
      // *-------------------------------------*

      frc::Compressor m_Compressor{
         15,                                    // CAN module ID
         frc::PneumaticsModuleType::CTREPCM };  // Module type

//-JJB - Temporary - Avoiding error messages on driver station
/*
      // DoubleSolenoid class for running 2 channels of high voltage
      // Digital Output on a pneumatics module.

      frc::DoubleSolenoid m_LeftClimbSolenoid{
         0,                                     // Module of the solenoid module
         frc::PneumaticsModuleType::CTREPCM,    // Module type
         1,                                     // Module forward channel
         2 };                                   // Module reverse channel

      // DoubleSolenoid class for running 2 channels of high voltage
      // Digital Output on a pneumatics module.

      frc::DoubleSolenoid m_RightClimbSolenoid{
         1,                                     // Module of the solenoid module
         frc::PneumaticsModuleType::CTREPCM,    // Module type
         1,                                     // Module forward channel
         2 };                                   // Module reverse channel
*/

//-JJB - https://first.wpi.edu/wpilib/allwpilib/docs/release/cpp/classfrc_1_1_compressor.html
//pcmCompressor.EnableDigital();
//pcmCompressor.Disable();
//
//bool enabled = pcmCompressor.Enabled();
//bool pressureSwitch = pcmCompressor.GetPressureSwitchValue();
//double current = pcmCompressor.GetCompressorCurrent();


//-JJB - https://first.wpi.edu/wpilib/allwpilib/docs/release/cpp/classfrc_1_1_double_solenoid.html

      // *--------------------*
      // * Magazine Photoeyes *
      // *--------------------*

      // IMPORTANT NOTE.  PLEASE READ.
      // Note: The photoeyes are configured to be normally closed (NO)
      // which means the sensor will return a value of true (1) when the
      // position is empty, and a false (0) when there is a ball in the
      // position.

      frc::DigitalInput PhotoEye1{ 0 };// Photoeye on digital input 1
      frc::DigitalInput PhotoEye2{ 1 };// Photoeye on digital input 2

      // When facing forwardPWM

      frc::DigitalInput Prox_01{ 6 };  // Climb Left Lower Proximity Sensor (Digital Input 6)
      frc::DigitalInput Prox_02{ 7 };  // Climb Left Raise Proximity Sensor (Digital Input 7)
      frc::DigitalInput Prox_03{ 8 };  // Climb Right Lower Proximity Sensor (Digital Input 3)
      frc::DigitalInput Prox_04{ 9 };  // Climb Right Raise Proximity Sensor (Digital Input 4)


      WPI_TalonSRX m_VerticalElevatorMotor{ 1 };
      frc::DigitalInput VerticalElevatorBottomLS { 2 };
      frc::DigitalInput VerticalElevatorTopLS { 3 };

      WPI_TalonSRX m_GripperMotor1{ 2 };
      WPI_TalonSRX m_GripperMotor2{ 3 };
      frc::DigitalInput GripperHomeLimitSwitch1 { 4 };
      frc::DigitalInput GripperHomeLimitSwitch2 { 5 };



      bool m_bLeftClimbInLowerPosition;
      bool m_bLeftClimbInRaisedPosition;
      bool m_bRightClimbInLowerPosition;
      bool m_bRightClimbInRaisedPosition;

   private:

      frc::Timer *m_pPos1DebounceTimer;// Position 1 photoeye debounce timer
      frc::Timer *m_pPos2DebounceTimer;// Position 2 photoeye debounce timer

      bool m_bBallPresentPosition1;    // Ball present in position 1 flag
      bool m_bBallPresentPosition2;    // Ball present in position 2 flag







      // Sensor Type:         Talon FX Integrated Sensor
      // Units per Rotation:  2048

      // These numbers are an example AndyMark Drivetrain with some additional weight.  This is a fairly light robot.
      // Note you can utilize results from robot characterization instead of theoretical numbers.
      // https://docs.wpilib.org/en/stable/docs/software/wpilib-tools/robot-characterization/introduction.html#introduction-to-robot-characterization

      const int COUNTS_PER_REVOLUTION = 2048;   // Encoder counts per revolution of the motor shaft.
      const double SENSOR_GEAR_RATIO = 1;       // Gear ratio is the ratio between the "encoder" and
                                                //    the wheels.  On the AndyMark drivetrain,
                                                //    encoders mount 1:1 with the gearbox shaft.
//-JJB - This is wrong:
//-JJB       const double GEAR_RATIO = 10.71;          // Switch SENSOR_GEAR_RATIO to this gear ratio if
      const double GEAR_RATIO = 0.117;          // Switch SENSOR_GEAR_RATIO to this gear ratio if
                                                //    encoder is on the motor instead of on the gearbox.
      const units::inch_t WHEEL_RADIUS_IN_INCHES = 3_in;
      const int k100MS_PER_SECOND = 10;

      void ChassisHardwareInitialization();

	   // Methods to convert between meters and native units.

	   int DistanceToNativeUnits(units::meter_t position);
      int VelocityToNativeUnits(units::meters_per_second_t velocity);
	   units::meter_t NativeUnitsToDistanceMeters(double sensorCounts);
};
