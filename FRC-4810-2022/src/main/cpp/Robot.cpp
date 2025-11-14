//---------------------------------------------------------------------------
//
// Robot.h - Robot Class Definition.
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 01-Sep-22  JJB       Added file header with revision log.
//
//---------------------------------------------------------------------------

#include "Robot.h"

#include <iostream>

#include <frc/smartdashboard/SmartDashboard.h>

#include <networktables/NetworkTable.h>
#include <networktables/NetworkTableInstance.h>

// Provides initialization at robot power-on.

// Robot-wide initialization code goes here, which will be executed when
// the robot is first powered on.  It will be called exactly one time.

// Warning: the Driver Station "Robot Code" light and FMS "Robot Ready"
// indicators will be off until RobotInit() exits.  Code in RobotInit()
// that waits for enable will cause the robot to never indicate that
// the code is ready, causing the robot to be bypassed in a match.

void Robot::RobotInit()
{
  m_chooser.SetDefaultOption(kAutoNameDefault, kAutoNameDefault);
  m_chooser.AddOption(kAutoNameCustom, kAutoNameCustom);
  frc::SmartDashboard::PutData("Auto Modes", &m_chooser);

   // Camera Section
   // Creates UsbCamera and MjpegServer [1] and connects them
   cs::MjpegServer mjpegServer1("serve_USB Camera 0", 1181);
   cs::MjpegServer mjpegServer2("serve_USB Camera 1", 1182);
   cs::MjpegServer mjpegServer3("serve_USB Camera 2", 1183);

   m_RobotIO.DeviceInitialization();













   // Set the starting value of the climb solenoids.

//-JJB    m_LeftClimbSolenoid.Set( Forward );

//-JJB    void frc::DoubleSolenoid::Set(	Value 	value	)	
//-JJB svalue	The value to set (Off, Forward or Reverse)



   // Enable the climb compressor.

//-JJB    printf( "Turning on climb compressor\n" );
//-JJB    m_RobotIO.EnableCompressor();
   m_RobotIO.DisableCompressor();
}

/**
 * This function is called every robot packet, no matter the mode. Use
 * this for items like diagnostics that you want ran during disabled,
 * autonomous, teleoperated and test.
 *
 * <p> This runs after the mode specific periodic functions, but before
 * LiveWindow and SmartDashboard integrated updating.
 */
void Robot::RobotPeriodic()
{
}

/**
 * This autonomous (along with the chooser code above) shows how to select
 * between different autonomous modes using the dashboard. The sendable chooser
 * code works with the Java SmartDashboard. If you prefer the LabVIEW Dashboard,
 * remove all of the chooser code and uncomment the GetString line to get the
 * auto name from the text box below the Gyro.
 *
 * You can add additional auto modes by adding additional comparisons to the
 * if-else structure below with additional strings. If using the SendableChooser
 * make sure to add them to the chooser code above as well.
 */

void Robot::AutonomousInit()
{
   m_AutonomousStateMachine.Initialize( &m_RobotIO );
}

void Robot::AutonomousPeriodic()
{
   m_RobotIO.UpdateInputStatus();
   m_AutonomousStateMachine.Execute();
}

void Robot::TeleopInit() 
{
    m_MainStateMachine.Initialize(&m_RobotIO);
}

void Robot::TeleopPeriodic() 
{
   m_RobotIO.UpdateInputStatus();
   m_MainStateMachine.Execute();
}

void Robot::DisabledInit()
{
}

void Robot::DisabledPeriodic()
{
}

void Robot::TestInit()
{
}

void Robot::TestPeriodic()
{
}

#ifndef RUNNING_FRC_TESTS
int main() {
  return frc::StartRobot<Robot>();
}
#endif
