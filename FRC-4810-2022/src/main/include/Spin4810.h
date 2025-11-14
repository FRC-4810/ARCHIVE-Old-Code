//---------------------------------------------------------------------------
//
// Spin4810.h
//
//---------------------------------------------------------------------------
//
// Date       Name      Changes
// ---------  --------  -------------------------------------------
// 2/26/2022   SAN      
// 2/26/2022   CS       
// 30-Mar-22   JJB      Completed spin operation based on timers and arcade
//                      drive, and dialed in 180 degree spin.
//
//---------------------------------------------------------------------------

#pragma once 

#include "RobotIO.h"

namespace Spin
{
   enum eState
   {
      STATE_START = 0,
      STATE_IDLE = 1,
      STATE_SPIN = 2,
   };

   enum eOperation
   {
      SPIN_OFF = 0,
      SPIN_ON,
   };
}

#define SPIN_ROTATION_SPEED            ( -0.475 )     // Spin operation rotation speed
                                                      // Positive is right
#define SPIN_FORWARD_SPEED             ( 0.0 )        // Spin operation forward speed
                                                      // Positive is forward

// Timeout timer setpoints.

// Note: This value is susceptable to the battery charge.

//-JJB - Not enough during Auton.  Need more rotation
//-JJB #define SPIN_TIMEOUT                   ( 1.34 )       // Spin operation timeout
//-JJB #define SPIN_TIMEOUT                   ( 1.36 )       // Spin operation timeout
//-JJB #define SPIN_TIMEOUT                   ( 1.37 )       // Spin operation timeout
//-JJB #define SPIN_TIMEOUT                   ( 1.38 )       // Spin operation timeout
//-JJB #define SPIN_TIMEOUT                   ( 1.39 )       // Spin operation timeout
//-JJB #define SPIN_TIMEOUT                   ( 1.40 )       // Spin operation timeout
#define SPIN_TIMEOUT                   ( 1.41 )       // Spin operation timeout

class Spin4810
{
    public:

    Spin4810();
    ~Spin4810()
        { } 

    void Initialize( RobotIO *p_pRobotIO );
    void Execute();

    inline void Off()
         { m_eOperation = Spin::SPIN_OFF; }

    inline void Spin()
         { m_eOperation = Spin::SPIN_ON; }

    inline bool IsOff()
         { return( m_eOperation == Spin::SPIN_OFF ); }

   private:

      Spin::eState m_eState;        
      RobotIO *m_pRobotIO;             

      Spin::eOperation m_eOperation;

      frc::Timer *m_pSpinTimer;
};