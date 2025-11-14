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

#include <fmt/core.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <frc/shuffleboard/Shuffleboard.h>

// Provides initialization at robot power-on.

// Robot-wide initialization code goes here, which will be executed when
// the robot is first powered on.  It will be called exactly one time.

// Warning: the Driver Station "Robot Code" light and FMS "Robot Ready"
// indicators will be off until RobotInit() exits.  Code in RobotInit()
// that waits for enable will cause the robot to never indicate that
// the code is ready, causing the robot to be bypassed in a match.

void Robot::RobotInit()
{
   m_chooser.SetDefaultOption( AUTON_ROUTINE_01, AUTON_ROUTINE_01 );
   m_chooser.AddOption( AUTON_ROUTINE_01, AUTON_ROUTINE_01 );
   m_chooser.AddOption( AUTON_ROUTINE_02, AUTON_ROUTINE_02 );
   m_chooser.AddOption( AUTON_ROUTINE_03, AUTON_ROUTINE_03 );
   m_chooser.AddOption( AUTON_ROUTINE_04, AUTON_ROUTINE_04 );
   m_chooser.AddOption( AUTON_ROUTINE_05, AUTON_ROUTINE_05 );
   m_chooser.AddOption( AUTON_ROUTINE_06, AUTON_ROUTINE_06 );

   frc::SmartDashboard::PutData( "Auton Modes", &m_chooser );

   m_RobotIO.RobotInit();
}

//-------------------------------------------------------------------

/**
 * This function is called every 20 ms, no matter the mode. Use
 * this for items like diagnostics that you want ran during disabled,
 * autonomous, teleoperated and test.
 *
 * <p> This runs after the mode specific periodic functions, but before
 * LiveWindow and SmartDashboard integrated updating.
 */

void Robot::RobotPeriodic()
{
   m_RobotIO.UpdateInputStatus();

//-JJB - This might need to be moved.
   m_MainStateMachine.UpdateStatus();
}

//-------------------------------------------------------------------

// Method called once every time the Autonomous mode is entered from
// another mode.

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
   frc::Shuffleboard::SelectTab("Auton");

   // printf( "\nEnter Robot::AutonomousInit\n" );

   m_autoSelected = m_chooser.GetSelected();
//-JJB    printf( "Autonomous Routine Selected: [%s]\n", m_autoSelected );
   // fmt::print( "\n>>> AutonomousInit -  Routine Selected: {}\n", m_autoSelected);

   // *-------------------------------------*
   // * Display Selected Autonomous Routine *
   // *-------------------------------------*

   frc::SmartDashboard::PutString(
      "Selected Auton Routine",             // Key name
      m_autoSelected );                     // Value

   if(m_autoSelected == AUTON_ROUTINE_01 ) { m_Autonomous_01.Initialize( &m_RobotIO ); }
   else if(m_autoSelected == AUTON_ROUTINE_02 ) { m_Autonomous_02.Initialize( &m_RobotIO ); }
   else if(m_autoSelected == AUTON_ROUTINE_03 ) { m_Autonomous_03.Initialize( &m_RobotIO ); }
   else if(m_autoSelected == AUTON_ROUTINE_04 ) { m_Autonomous_04.Initialize( &m_RobotIO ); }
   else if(m_autoSelected == AUTON_ROUTINE_05 ) { m_Autonomous_05.Initialize( &m_RobotIO ); }
   else if(m_autoSelected == AUTON_ROUTINE_06 ) { m_Autonomous_06.Initialize( &m_RobotIO ); }
   else if(m_autoSelected == AUTON_ROUTINE_07 ) { m_Autonomous_07.Initialize( &m_RobotIO ); }
}

//-------------------------------------------------------------------

void Robot::AutonomousPeriodic()
{
   // 01 - Move Out

   if ( m_autoSelected == AUTON_ROUTINE_01 )
   {
      m_Autonomous_01.Execute();
   }

   // 02 - Center Move Out-Drop

   else if ( m_autoSelected == AUTON_ROUTINE_02 )
   {
      m_Autonomous_02.Execute();
   }

   // 03 - Center Move Out-Drop At Level 2 (For Trough)

   else if ( m_autoSelected == AUTON_ROUTINE_03 )
   {
      m_Autonomous_03.Execute();
   }

   // 04 - Center Move Out-Drop At Level 4 (For Trough)

   else if ( m_autoSelected == AUTON_ROUTINE_04 )
   {
      m_Autonomous_04.Execute();
   }

   // 05 - Left Angled Auton L4

   else if ( m_autoSelected == AUTON_ROUTINE_05 )
   {
      m_Autonomous_05.Execute();
   }

   // 06 - Right Angled Auton L4

   else if ( m_autoSelected == AUTON_ROUTINE_06 )
   {
      m_Autonomous_06.Execute();
   }

   // 07 - Trajectory Testing

   else if ( m_autoSelected == AUTON_ROUTINE_07 )
   {
      m_Autonomous_07.Execute();
   }
}

//-------------------------------------------------------------------

// Method called once every time the Teleop mode is entered from another
// mode,

void Robot::TeleopInit()
{
   // printf( "\nEnter Robot::TeleopInit\n" );

   m_MainStateMachine.Initialize( &m_RobotIO );
   frc::Shuffleboard::SelectTab("Tele-Op");
}

//-------------------------------------------------------------------

void Robot::TeleopPeriodic()
{
   m_MainStateMachine.Execute();
}

//-------------------------------------------------------------------

// Method called once every time the Disabled mode is entered from another
// mode,

void Robot::DisabledInit()
{
   //  printf( "\nEnter Robot::DisabledInit\n" );
}

//-------------------------------------------------------------------

void Robot::DisabledPeriodic()
{
}

//-------------------------------------------------------------------

// Method called once every time the Test mode is entered from another
// mode,

void Robot::TestInit()
{
   m_elevatorMasterMotorConfigs.Slot0.kV = 1.12;
   m_elevatorMasterMotorConfigs.Slot0.kG = 0.3;
   m_elevatorMasterMotorConfigs.Slot0.kP = 5.0;

   m_elevatorMasterMotorConfigs.MotionMagic.MotionMagicCruiseVelocity = 8_tps;
   m_elevatorMasterMotorConfigs.MotionMagic.MotionMagicAcceleration = 15_tr_per_s_sq;
   m_elevatorMasterMotorConfigs.MotionMagic.MotionMagicJerk = units::turns_per_second_cubed_t{45};

   m_elevatorMasterMotorConfigs.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Brake;

   m_elevatorMasterMotorConfigs.CurrentLimits.StatorCurrentLimit = 40_A;
   m_elevatorMasterMotorConfigs.CurrentLimits.SupplyCurrentLimit = 40_A;
   m_elevatorMasterMotorConfigs.CurrentLimits.StatorCurrentLimitEnable = true;
   m_elevatorMasterMotorConfigs.CurrentLimits.SupplyCurrentLimitEnable = true;

   m_elevatorMasterMotorConfigs.Voltage.PeakForwardVoltage = 11_V;
   m_elevatorMasterMotorConfigs.Voltage.PeakReverseVoltage = -11_V;

   m_elevatorMasterMotorConfigs.Feedback.SensorToMechanismRatio = 7.75;
   
   m_RobotIO.m_LeftElevatorMotor_Master.GetConfigurator().Apply(m_elevatorMasterMotorConfigs);
   
   m_elevatorFollowerMotorConfigs.CurrentLimits.StatorCurrentLimit = 40_A;
   m_elevatorFollowerMotorConfigs.CurrentLimits.SupplyCurrentLimit = 40_A;
   m_elevatorFollowerMotorConfigs.CurrentLimits.StatorCurrentLimitEnable = true;
   m_elevatorFollowerMotorConfigs.CurrentLimits.SupplyCurrentLimitEnable = true;
   
   m_elevatorFollowerMotorConfigs.Voltage.PeakForwardVoltage = 11_V;
   m_elevatorFollowerMotorConfigs.Voltage.PeakReverseVoltage = -11_V;

   m_elevatorFollowerMotorConfigs.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Brake;


   m_RobotIO.m_RightElevatorMotor_Follower.GetConfigurator().Apply(m_elevatorFollowerMotorConfigs);

   m_RobotIO.m_RightElevatorMotor_Follower.SetControl(controls::Follower{m_RobotIO.m_LeftElevatorMotor_Master.GetDeviceID(), false});
   
}

//-------------------------------------------------------------------

void Robot::TestPeriodic()
{
   if(m_RobotIO.m_OperatorController.GetYButtonPressed())   // Y button, raise to top height
   {
      printf("L4 Height\n");
      m_RobotIO.m_LeftElevatorMotor_Master.SetControl(m_elevatorRequest.WithPosition(kL4Height));
   }
   else if(m_RobotIO.m_OperatorController.GetBButtonPressed())   // B button, raise to L3 height
   {
      printf("L3 Height\n");
      m_RobotIO.m_LeftElevatorMotor_Master.SetControl(m_elevatorRequest.WithPosition(kL3Height));
   }
   else if(m_RobotIO.m_OperatorController.GetXButtonPressed())   // X button, raise to L2 height
   {
      printf("L2 Height\n");
      m_RobotIO.m_LeftElevatorMotor_Master.SetControl(m_elevatorRequest.WithPosition(kL2Height));
   }
   else if(m_RobotIO.m_OperatorController.GetAButtonPressed())   // A button, lower to homed height
   {
      printf("Lowered Height\n");
      m_RobotIO.m_LeftElevatorMotor_Master.SetControl(m_elevatorRequest.WithPosition(kLoweredHeight));
   }

   else if(m_RobotIO.m_OperatorController.GetStartButtonPressed())
   {
      m_RobotIO.m_LeftElevatorMotor_Master.SetControl(ctre::phoenix6::controls::NeutralOut{});
      printf("Neutral Mode\n");
   }
   else if(m_RobotIO.m_OperatorController.GetBackButtonPressed())
   {
      if(m_bIsBraking)
      {
         m_elevatorMasterMotorConfigs.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Coast;
         m_RobotIO.m_LeftElevatorMotor_Master.GetConfigurator().Apply(m_elevatorMasterMotorConfigs);

         m_elevatorFollowerMotorConfigs.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Coast;
         m_RobotIO.m_RightElevatorMotor_Follower.GetConfigurator().Apply(m_elevatorFollowerMotorConfigs);

         m_bIsBraking = false;
         printf("Breaking Off\n");
      }
      else
      {
         m_elevatorMasterMotorConfigs.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Brake;
         m_RobotIO.m_LeftElevatorMotor_Master.GetConfigurator().Apply(m_elevatorMasterMotorConfigs);

         m_elevatorFollowerMotorConfigs.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Brake;
         m_RobotIO.m_RightElevatorMotor_Follower.GetConfigurator().Apply(m_elevatorFollowerMotorConfigs);

         m_bIsBraking = true;
         printf("Breaking On\n");
      }
   }


   if(m_RobotIO.m_OperatorController.GetRightTriggerAxis() > 0.1)
   {
      m_RobotIO.m_ChuteReleaseMotor.Set(
            ControlMode::PercentOutput,
            0.3 );
   }
   else
   {
      m_RobotIO.m_ChuteReleaseMotor.Set(
            ControlMode::PercentOutput,
            0.0 );
   }
}

//-------------------------------------------------------------------

#ifndef RUNNING_FRC_TESTS
int main() {
  return frc::StartRobot<Robot>();
}
#endif
