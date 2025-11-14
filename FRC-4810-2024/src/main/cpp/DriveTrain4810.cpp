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

//#include <photon/PhotonUtils.h>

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
   double p_dRotationValue,            // Rotation (CW/CCW) rate
   double p_dSpeedValue              // Speed (Forward/Backward)
)
{
   // Arcade drive method for the differential drive platform.

   // if ( ( p_dRotationValue != 0.0 ) ||  ( p_dSpeedValue != 0.0 ) )
   // {
   //    printf( "Driver Station Values Forward:[%lf] Rotation:[%lf]\n",  p_dSpeedValue, p_dRotationValue );
   // }

      m_pRobotIO->m_DifferentialDrive.ArcadeDrive(
         p_dRotationValue,                //  Z-Axis Rotation Rate
                                          //    The rotation rate of the
                                          //    robot around the Z axis
                                          //    [-1.0..1.0]. Clockwise is
                                          //    positive
         p_dSpeedValue,                   // X-Axis (Forward/Backward) Speed
                                          //    The speed at which the robot
                                          //    should drive along the X axis
                                          //    [-1.0..1.0]. Forward is
                                          //    positive
         true );                          // Decrease the input sensitivity at slow speeds
                                          //    If set, decreases the input
                                          //    sensitivity at low speeds
   //}
}
