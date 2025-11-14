#pragma once

#include "RobotIO.h"

class MathIA
{
public:
    MathIA();
    ~MathIA()
        {  }

    void Initialize( RobotIO *p_pRobotIO );
    void Execute();
    void Reset();
    //void Stop();

private:
    RobotIO *m_pRobotIO;

    double Kp;
    double Ki;
    double Kd;

    double m_targetDistance = 5;

    double CalculateOutput( double current, double target );
    double m_dLastError;
    double m_dLastTimestamp;
    double m_dErrorSum;

    double m_maxOvershoot;

    frc::Timer *m_timer;
};