//---------------------------------------------------------------------------
//
// DriveTrain4810.cpp
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 29-Sep-22  JJB       Added file header with revision log.
// 
//---------------------------------------------------------------------------

#include "DriveTrain4810.h"            // Drivetrain state machine class definition

//-JJB #include <networktables/NetworkTable.h>
//-JJB #include <networktables/NetworkTableInstance.h>

Drivetrain4810::Drivetrain4810()
{
   m_pRobotIO = nullptr;
}

//-------------------------------------------------------------------

void Drivetrain4810::Initialize( RobotIO *p_pRobotIO )
{
   m_pRobotIO = p_pRobotIO;
}

//-------------------------------------------------------------------

void Drivetrain4810::Execute(
   double p_dForwardValue,             // (Forward/Backward) Speed
   double p_dTurnValue )               // Rotation Speed
{
   // Arcade drive method for the differential drive platform.

   m_pRobotIO->m_DifferentialDrive.ArcadeDrive(
      p_dForwardValue,                 // X-Axis (Forward/Backward) Speed
                                      //    The speed at which the robot
                                       //    should drive along the X axis
                                       //    [-1.0..1.0]. Forward is
                                       //    positive
      p_dTurnValue,                    // Z-Axis Rotation Speed
                                       //    The rotation rate of the
                                       //    robot around the Z axis
                                       //    [-1.0..1.0]. Clockwise is
                                       //    positive
      true );                          // Decrease the input sensitivity at slow speeds
                                       //    If set, decreases the input
                                       //    sensitivity at low speeds
}
