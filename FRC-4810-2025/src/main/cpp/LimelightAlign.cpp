#include "LimelightAlign.h"

LimelightAlign::LimelightAlign()
{
    m_pRobotIO = nullptr;
    m_pDrivetrain = nullptr;
    m_eState = limelightAlign::STATE_START;
    m_dTargetOffset = 0;

    m_dTargetAngle = 0;
    m_dWheelAngle = 0;
    m_dWheelDistance = 0;

    m_dStartingDistance = 0;

    // Different tag angles for different sides of reef.
    tagAngles = {
        {6, 60},
        {7, 0},
        {8, -60},
        {9, -120},
        {10, 180},
        {11, 120},

        {17, -60},
        {18, 0},
        {19, 60},
        {20, 120},
        {21, 180},
        {22, -120}
    };
}

void LimelightAlign::Initialize( RobotIO *p_pRobotIO, Drivetrain *p_pDrivetrain )
{
    m_pRobotIO = p_pRobotIO;
    m_pDrivetrain = p_pDrivetrain;

    m_rotPIDController.EnableContinuousInput(-180, 180);    //PID Controller in degrees
    m_rotPIDController.SetIZone(10);
    m_rotPIDController.SetTolerance(0.5); //Tolerance of 0.5 Degrees

    m_linearPIDController.SetIZone(1);
    m_linearPIDController.SetTolerance(0.01);

    m_linearPIDController.Reset();
    m_rotPIDController.Reset();

    m_pTimeoutTimer = new frc::Timer();
    m_pTimeoutTimer->Reset();
}

void LimelightAlign::Execute()
{
    if(!(m_pRobotIO == nullptr || m_pDrivetrain == nullptr))
    {
        if(m_eState == limelightAlign::eState::STATE_START)
        {
            if(m_eCommand == limelightAlign::eCommand::COMMAND_ALIGN_REEF)
            {
                // Find focused tag
                m_dTargetAngle = AngleFromID( LimelightHelpers::getFiducialID("limelight") );

                if(m_dTargetAngle != -1)
                {
                    m_eState = limelightAlign::eState::STATE_TURN_ALIGN;
                }
                else
                {
                    // printf("No Valid Targets\n");
                }
            }
        }

        else if(m_eState == limelightAlign::eState::STATE_TURN_ALIGN)
        {
            double rotSpeed = std::clamp(m_rotPIDController.Calculate((double)m_pDrivetrain->GetGyroRotation2d().Degrees(), m_dTargetAngle), -3.14, 3.14);
            m_pDrivetrain->DriveFieldRelative(0, 0, rotSpeed);

            if(m_rotPIDController.AtSetpoint())
            {
                //get distance to tag (distY)
                double distY = DistanceFromArea( LimelightHelpers::getTA("limelight") );
                //get distance strafe (distX)
                double distX = FindStrafe( distY, LimelightHelpers::getTX("limelight") );
                //trianguate path
                //printf("At Rotation Setpoint. Distance Y: %f, Distance X: %f\n", distY, distX);
                m_dWheelAngle = atan2( distX, distY );
                m_dWheelDistance = sqrt( pow(distX, 2) + pow(distY, 2) );

                //Record Starting wheel distance - can't reset because this will mess with Odometry
                m_dStartingDistance = (double)m_pDrivetrain->m_frontLeft.GetPosition().distance;

                m_eState = limelightAlign::eState::STATE_MOVE_REEF;
            }
        }
        else if(m_eState == limelightAlign::eState::STATE_MOVE_REEF)
        {
            double dDistance = ((double)m_pDrivetrain->m_frontLeft.GetPosition().distance - m_dStartingDistance);

            if(dDistance < 0)
            {
                dDistance *= -1;
            }

            //printf("Drive PID - Target: %f; Current: %f\n", m_dWheelDistance, dDistance);

            double dWheelSpeed =  std::clamp(m_linearPIDController.Calculate(dDistance, m_dWheelDistance), (double)-drivetrain::kMaxSpeed, (double)drivetrain::kMaxSpeed);

            m_pDrivetrain->m_frontLeft.SetDesiredState(frc::SwerveModuleState{ units::meters_per_second_t{dWheelSpeed}, units::radian_t{m_dWheelAngle} });
            m_pDrivetrain->m_frontRight.SetDesiredState(frc::SwerveModuleState{ units::meters_per_second_t{dWheelSpeed}, units::radian_t{m_dWheelAngle} });
            m_pDrivetrain->m_backLeft.SetDesiredState(frc::SwerveModuleState{ units::meters_per_second_t{dWheelSpeed}, units::radian_t{m_dWheelAngle} });
            m_pDrivetrain->m_backRight.SetDesiredState(frc::SwerveModuleState{ units::meters_per_second_t{dWheelSpeed}, units::radian_t{m_dWheelAngle} });
        
            if(m_linearPIDController.AtSetpoint() || ((double)m_pDrivetrain->m_frontLeft.GetState().speed < 0.05 && m_linearPIDController.GetError() < 0.35))
            {
                //printf("Enter Photon State\n");
                m_pDrivetrain->Stop();

                if(LimelightHelpers::getTV("limelight") && (LimelightHelpers::getTA("limelight") < 28.0))
                {
                    printf("Enter Limelight Conditional State\n");
                    m_pTimeoutTimer->Reset();
                    m_pTimeoutTimer->Start();

                    m_eState = limelightAlign::eState::STATE_CONDITIONAL_FORWARD;
                }
                else
                {
                    m_eState = limelightAlign::eState::STATE_PHOTON;
                }
            }
        }

        // This is a conditional state, that the state machine will only use if it detects an error
        // in its initial line-up attempt. If that is the case, the chassis will drive forward at a
        // slow speed to push itself into the reef, ensuring it is lined up and square.
        else if(m_eState == limelightAlign::eState::STATE_CONDITIONAL_FORWARD)
        {
            m_pDrivetrain->DriveBotRelative(limelightAlign::conditionalSpeed, 0, 0);

            if(m_pTimeoutTimer->Get() > limelightAlign::conditionalTimeout)
            {
                m_pDrivetrain->Stop();
                m_pTimeoutTimer->Reset();

                m_eState = limelightAlign::eState::STATE_PHOTON;
            }
        }

        else if(m_eState == limelightAlign::eState::STATE_PHOTON)
        {
            double xDistance = 0.0;
            //Get PhotonVision X tilt
            std::vector<photon::PhotonPipelineResult> results = m_piCamera.GetAllUnreadResults();
            if (!results.empty()) {
                photon::PhotonPipelineResult latestResult = results.back(); // Get the most recent result
                if (latestResult.HasTargets()) {
                    xDistance = -latestResult.GetBestTarget().GetYaw();
                    double dYSpeed =  std::clamp(m_postPIDController.Calculate(xDistance, 0), (double)-drivetrain::kMaxSpeed, (double)drivetrain::kMaxSpeed);
                    m_pDrivetrain->DriveBotRelative(0, dYSpeed, 0);
                }
                else
                {
                    // printf("No Photon Targets\n");
                    m_pDrivetrain->Stop();
                }
            }
        }

    }
    else
    {
        printf("Null pointer encountered\n");
    }
}

double LimelightAlign::AngleFromID( double tagID )
{
    if (tagAngles.find(tagID) != tagAngles.end()) {
        return{ tagAngles[tagID] };
    } else {
        return{ -1 };
    }   
}

double LimelightAlign::DistanceFromArea( double tagArea )
{
    //Found using mapping and regression equations
    //return{ pow( (1.448/tagArea), (1/1.329)) };
    return{ pow( ((1.1034212556/tagArea) - 0.0317265036), (1/1.45378)) + 0.05 };
}

double LimelightAlign::FindStrafe( double distance, double xTilt )
{
    double d0 = distance * tan(xTilt / 180 * std::numbers::pi);
    return{ d0 + m_dTargetOffset };
}
