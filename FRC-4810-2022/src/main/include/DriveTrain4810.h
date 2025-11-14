//---------------------------------------------------------------------------
//
// DriveTrain4810.h
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 15-Feb-22  JJB       Added file header with revision log.
//                      Removed Robot.h include to eliminate circular
//                      dependency issues.
//                      Added the XboxController.h header include.
//                      Eliminated Limelight support.
//
//---------------------------------------------------------------------------

#pragma once

#include "RobotIO.h"                   // Controlled hardware class definition

class Drivetrain4810
{
   public:

      // Constructor/Destructor.

      Drivetrain4810();
      ~Drivetrain4810()
      { }

      // Class Methods.

      void Initialize( RobotIO *p_pRobotIO );
      void Execute( double p_dForwardValue, double p_dTurnValue );

   private:

      RobotIO *m_pRobotIO;             // Pointer to Robot I/O Class Instance
};
