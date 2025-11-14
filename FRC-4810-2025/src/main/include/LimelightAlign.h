#pragma once

#include "Drivetrain.h"
#include "RobotIO.h"

#include "LimelightHelpers.h"

#include <photon/PhotonCamera.h>
#include <photon/PhotonUtils.h>

namespace limelightAlign
{
    enum eState
    {
        STATE_START = 0,
        STATE_TURN_ALIGN = 1,
        STATE_MOVE_REEF = 2,
        STATE_CONDITIONAL_FORWARD = 3,
        STATE_PHOTON = 4,
        STATE_MOVE_LOADING = 5
    };

    enum eCommand
    {
        COMMAND_NONE = 0,
        COMMAND_ALIGN_REEF = 1,
        COMMAND_ALIGN_STATION = 2
    };

    static constexpr double rot_Kp = 0.12;
    static constexpr double rot_Ki = 0.0;
    static constexpr double rot_Kd = 0;

    static constexpr double drive_Kp = 0.4;
    static constexpr double drive_Ki = 0.1;
    static constexpr double drive_Kd = 0;

    static constexpr double linear_Kp = 0.7;
//    static constexpr double linear_Ki = 0.3;
    static constexpr double linear_Ki = 0.0;
    static constexpr double linear_Kd = 0;

    static constexpr double conditionalSpeed = 0.35;
    static units::second_t conditionalTimeout = 1.0_s;
}

class LimelightAlign
{
public:

    LimelightAlign();
    ~LimelightAlign()
        {  }

    inline void SetOffsetLeft()
        { m_dTargetOffset = -0.0635; }  //Value to be tweaked with offset of limelight and trough
    inline void SetOffsetRight()
//-JJB - 27-Feb-25 - Grant changed
//-JJB        { m_dTargetOffset = 0.1651; }   //Value to be tweaked with offset of limelight and trough
        { m_dTargetOffset = 0.32004; }   //Value to be tweaked with offset of limelight and trough

    inline void ResetState()    //Reset to start state, ready to go again
        { 
            m_eState = limelightAlign::STATE_START;
            m_linearPIDController.Reset();
        }

    inline void Reef()
        { m_eCommand = limelightAlign::COMMAND_ALIGN_REEF; }

    inline void Station()
        { m_eCommand = limelightAlign::COMMAND_ALIGN_STATION; }

    inline void SetStationRedLeft()
        { m_targetPose = frc::Pose2d{16.59_m, 0.908_m, -130_deg}; }

    inline void SetStationRedRight()
        { m_targetPose = frc::Pose2d{16.59_m, 7.39_m, 130_deg}; }

    /*inline void SetStationBlueLeft()
        { m_targetPose = frc::Pose2d{16.59_m, 0.908_m, 50_deg}; }

    inline void SetStationBlueRight()
        { m_targetPose = frc::Pose2d{16.59_m, 7.39_m, 50_deg}; }*/

    void Initialize( RobotIO *p_pRobotIO, Drivetrain *p_pDrivetrain );
    void Execute();

private:
    RobotIO *m_pRobotIO;
    Drivetrain *m_pDrivetrain;

    limelightAlign::eState m_eState;
    limelightAlign::eCommand m_eCommand;

    //-GMS - Pi Camera
    photon::PhotonCamera m_piCamera{"photonvision"};

    double m_dTargetOffset;

    double m_dTargetAngle;
    double m_dWheelAngle;
    double m_dWheelDistance;

    double m_dStartingDistance;

    double AngleFromID( double tagID );
    double DistanceFromArea( double tagArea );
    double FindStrafe( double distance, double xTilt );

    std::map<double, double> tagAngles;

    frc::PIDController m_rotPIDController{
        limelightAlign::rot_Kp,
        limelightAlign::rot_Ki,
        limelightAlign::rot_Kd
    };

    frc::PIDController m_linearPIDController{
        limelightAlign::linear_Kp,
        limelightAlign::linear_Ki,
        limelightAlign::linear_Kd
    };

    frc::PIDController m_postPIDController{
        0.01,
        0.0,
        0.0
    };

    // Loading Station
    frc::Pose2d m_targetPose;

    frc::PIDController m_xPIDController{
        limelightAlign::drive_Kp,
        limelightAlign::drive_Ki,
        limelightAlign::drive_Kd
    };

    frc::PIDController m_yPIDController{
        limelightAlign::drive_Kp,
        limelightAlign::drive_Ki,
        limelightAlign::drive_Kd
    };

    frc::Timer *m_pTimeoutTimer;

};