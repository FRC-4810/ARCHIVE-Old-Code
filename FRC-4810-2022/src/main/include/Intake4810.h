//---------------------------------------------------------------------------
//
// Intake4810.h - Intake Class Definition.
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 15-Feb-22  JJB       Added file header with revision log.
//                      Removed Robot.h include to eliminate circular
//                      dependency issues.
//                      Added the XboxController.h header include.
//                      Eliminated unused solenoid support.
//                      Eliminated unused autoconveyor.
//                      Eliminated the _Conveyor motor.
//                      Eliminated the _FeederWheel motor.
//                      Eliminated the hatchintake motor.
//
//---------------------------------------------------------------------------

#pragma once

#include <frc/Timer.h>

#include "RobotIO.h"                   // Controlled hardware class definition

namespace Intake
{
   // *-------------------------------*
   // * State Machine Enumerated Type *
   // *-------------------------------*

   enum eState
   {
      STATE_START = 0,
      STATE_IDLE = 1,
      STATE_LOWERING = 2,
      STATE_RAISING = 3,
      STATE_START_RUN_IN = 4,
      STATE_RUN_IN_AND_INDEX = 5,
      STATE_RUN_IN = 6,
      STATE_RUN_OUT = 7
   };

   // *----------------------------------*
   // * Intake Operation Enumerated Type *
   // *----------------------------------*

   enum eOperation
   {
      INTAKE_OFF = 0,
      INTAKE_RAISE,
      INTAKE_LOWER,
      INTAKE_RUN_IN,
      INTAKE_RUNNING_IN,
      INTAKE_RUN_OUT,
      INTAKE_RUNNING_OUT,
      INTAKE_STOP
   };
}

#define INTAKE_POS_1_MOTOR_SPEED     ( 0.40 )

// Timeout Timer Setpoints.

#define INTAKE_LOWER_TIMEOUT      0.5       // Maximum intake lowering operation timeout
#define INTAKE_RAISE_TIMEOUT      2.0       // Maximum intake raising operation timeout

#define INTAKE_RUN_OUT_TIMEOUT    0.5       // Maximum intake run outbound operation timeout

class Intake4810
{
   public:

      // Constructor/Destructor.

      Intake4810();
      ~Intake4810()
         { }

      // Accessor Methods.

      inline void Off()
         { m_eOperation = Intake::INTAKE_OFF; }

      inline void Raise()
         { m_eOperation = Intake::INTAKE_RAISE; }

      inline void Lower()
         { m_eOperation = Intake::INTAKE_LOWER; }

      inline void RunIn()
         { m_eOperation = Intake::INTAKE_RUN_IN; }

      inline bool IsRunningIn()
         { return( m_eOperation == Intake::INTAKE_RUNNING_IN ); }

      inline void RunOut()
         { m_eOperation = Intake::INTAKE_RUN_OUT; }

      inline bool IsRunningOut()
         { return( m_eOperation == Intake::INTAKE_RUNNING_OUT ); }

      inline void Stop()
         { m_eOperation = Intake::INTAKE_STOP; }

      inline bool IsOff()
         { return( m_eOperation == Intake::INTAKE_OFF ); }

      // Class Methods.

      void Initialize( RobotIO *p_pRobotIO );
      void Execute();

   private:

      Intake::eState m_eState;         // Current state
      RobotIO *m_pRobotIO;             // Pointer to Robot I/O Class Instance

      Intake::eOperation m_eOperation; // Intake operation to perform

      frc::Timer *m_pLowerTimer;       // Lower intake timeout timer
      frc::Timer *m_pRaiseTimer;       // Raise intake timeout timer
      frc::Timer *m_pOutboundTimer;    // Run outbound (eject) timer
};
