//---------------------------------------------------------------------------
//
// CLimb4810.h
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 10-Mar-22  JJB       Added file header with revision log.
//
//---------------------------------------------------------------------------

#pragma once

#include "RobotIO.h"                   // Controlled hardware class definition

namespace Climb
{
   // *-------------------------------*
   // * State Machine Enumerated Type *
   // *-------------------------------*

   enum eState
   {
      STATE_START = 0,
      STATE_IDLE = 1,
      STATE_RUNNING = 2,
      STATE_LOWERING = 3,
      STATE_RAISING = 4
   };

   enum eOperation
   {
      CLIMB_OFF = 0,
      CLIMB_RAISE,
      CLIMB_LOWER
   };
}

#define CLIMB_LOWER_SPEED  ( 1.0 )
#define CLIMB_RAISE_SPEED  ( 1.0 )

#define CLIMB_LOWER_TIMEOUT            2.7
#define CLIMB_RAISE_TIMEOUT            2.7

class Climb4810
{
   public:

      // Constructor/Destructor.

      Climb4810();
      ~Climb4810()
         { }

      // Class Methods.

      void Initialize( RobotIO *p_pRobotIO );
      void Execute();

      // Accessor Methods.

      inline void Off()
         { m_eOperation = Climb::CLIMB_OFF; }

      inline void Raise()
         { m_eOperation = Climb::CLIMB_RAISE; }

      inline void Lower()
         { m_eOperation = Climb::CLIMB_LOWER; }

      inline bool IsOff()
         { return( m_eOperation == Climb::CLIMB_OFF ); }

   private:

      Climb::eState m_eState;          // Current state
      RobotIO *m_pRobotIO;             // Pointer to Robot I/O Class Instance

      Climb::eOperation m_eOperation;  // Climb operation to perform
};
