#include "MathIATest.h"

#include <frc/smartdashboard/SmartDashboard.h>

MathIA::MathIA()
{
    m_pRobotIO = nullptr;

    Kp = 0.175;
    Ki = 0.001;
    Kd= 0;

    m_maxOvershoot = 0;

    m_dLastError = 0;
    m_dLastTimestamp = 0;
    m_dErrorSum = 0;
}

void MathIA::Initialize( RobotIO *p_pRobotIO )
{
    m_pRobotIO = p_pRobotIO;

    m_timer = new frc::Timer();
    m_timer->Reset();
    m_timer->Start();

    m_dLastError = 0;
    m_dLastTimestamp = 0;
    m_dErrorSum = 0;

    m_pRobotIO->m_LeftFrontMotor_Master.SetPosition(units::turn_t{0});
}

void MathIA::Reset()
{
    m_timer->Reset();
    m_timer->Start();

    m_dLastError = 0;
    m_dLastTimestamp = 0;
    m_dErrorSum = 0;

    m_pRobotIO->m_LeftFrontMotor_Master.SetPosition(units::turn_t{0});
}

void MathIA::Execute()
{
    if(m_pRobotIO != nullptr)
    {
        //Calculate current
        double currentDistance = -(m_pRobotIO->m_LeftFrontMotor_Master.GetPosition().GetValueAsDouble() / 7.5) * std::numbers::pi * 2 * 0.076;

        double outputSpeed = std::clamp(CalculateOutput(currentDistance, m_targetDistance), -1.0, 1.0);

        frc::SmartDashboard::PutNumber("PID/Target", m_targetDistance);
        frc::SmartDashboard::PutNumber("PID/Current", currentDistance);
        frc::SmartDashboard::PutNumber("PID/Output", outputSpeed);

        //Check overshoot
        if(currentDistance > m_targetDistance && (currentDistance - m_targetDistance) > m_maxOvershoot)
        {
            m_maxOvershoot = (currentDistance - m_targetDistance);
        }

        //Check If finished
        if(fabs(m_targetDistance - currentDistance) < 0.01 && outputSpeed < 0.05)
        {
            m_timer->Stop();
            printf("At target; Time: %fs; Overshoot: %fm\n", (double)m_timer->Get(), m_maxOvershoot);
            m_pRobotIO->m_DifferentialDrive.ArcadeDrive(0, 0, false);
        }
        else {
            m_pRobotIO->m_DifferentialDrive.ArcadeDrive(0, outputSpeed, false);
            
        }

    }
}

double MathIA::CalculateOutput( double current, double target )
{
    double error = target - current;
    double dt = (double)m_timer->Get() - m_dLastTimestamp;

    //P done in return

    //I - Trapezoidal Sums
    m_dErrorSum += dt * ((error + m_dLastError)/2);
    printf("Error Sum: %f\n", m_dErrorSum);

    //D - Slope Formula
    double slope = (error - m_dLastError) / dt;

    return{ (Kp * error) + (Ki * m_dErrorSum) + (Kd * slope) };
}