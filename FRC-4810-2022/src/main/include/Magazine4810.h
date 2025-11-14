//---------------------------------------------------------------------------
//
// Magazine4810.h
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 16-Feb-22  JJB       Class created.
//
//---------------------------------------------------------------------------

#pragma once

#include "RobotIO.h"                   // Controlled hardware class definition

namespace Magazine
{
   // *-------------------------------*
   // * State Machine Enumerated Type *
   // *-------------------------------*

   enum eState
   {
      STATE_START = 0,
      STATE_IDLE = 1,
      STATE_RUN_IN = 2,
      STATE_RUN_OUT = 3
   };

   // *------------------------------------*
   // * Magazine Operation Enumerated Type *
   // *------------------------------------*

   enum eOperation
   {
      MAGAZINE_OFF = 0,
      MAGAZINE_RUN_IN,
      MAGAZINE_RUN_OUT
   };
}

class Magazine4810
{
   public:

      // Constructor/Destructor.

      Magazine4810();
      ~Magazine4810()
         { }

      // Accessor Methods

      inline void Off()
         { m_eOperation = Magazine::eOperation::MAGAZINE_OFF; }

      inline void RunIn()
         { m_eOperation = Magazine::eOperation::MAGAZINE_RUN_IN; }

      inline void RunOut()
         { m_eOperation = Magazine::eOperation::MAGAZINE_RUN_OUT; }

      inline bool IsOff()
         { return( m_eOperation == Magazine::eOperation::MAGAZINE_OFF ); }

      // Class Methods.

      void Initialize( RobotIO *p_pRobotIO );
      void Execute();

   private:

      Magazine::eState m_eState;       // Current state
      RobotIO *m_pRobotIO;             // Pointer to Robot I/O Class Instance

      Magazine::eOperation m_eOperation; // Magazine operation to perform
};
