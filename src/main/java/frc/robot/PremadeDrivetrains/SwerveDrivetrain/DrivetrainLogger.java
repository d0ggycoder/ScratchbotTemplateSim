package frc.robot.PremadeDrivetrains.SwerveDrivetrain;

import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;
import org.littletonrobotics.junction.networktables.LoggedNetworkString;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.GlobalConstants;
import frc.robot.GlobalConstants.RobotMode;

public class DrivetrainLogger {
    private static final String globalPrefix = "AdvantageKit/";

    private final String prefix;

    private final LoggedNetworkNumber FLSpeed;
    private final LoggedNetworkNumber FRSpeed;
    private final LoggedNetworkNumber BLSpeed;
    private final LoggedNetworkNumber BRSpeed;
    private final LoggedNetworkNumber FLAngle;
    private final LoggedNetworkNumber FRAngle;
    private final LoggedNetworkNumber BLAngle;
    private final LoggedNetworkNumber BRAngle;
    private final LoggedNetworkNumber ChassisAngle;

    public DrivetrainLogger(String prefix){
        this.prefix = prefix;
        if(GlobalConstants.currentMode != RobotMode.REPLAY){
            new LoggedNetworkString(globalPrefix+prefix+"/.type").set("SwerveDrive");
            FLSpeed = new LoggedNetworkNumber(globalPrefix+prefix+"/Front Left Velocity",0.0);
            FRSpeed = new LoggedNetworkNumber(globalPrefix+prefix+"/Front Right Velocity",0.0);
            BLSpeed = new LoggedNetworkNumber(globalPrefix+prefix+"/Back Left Velocity",0.0);
            BRSpeed = new LoggedNetworkNumber(globalPrefix+prefix+"/Back Right Velocity",0.0);
            FLAngle = new LoggedNetworkNumber(globalPrefix+prefix+"/Front Left Angle",0.0);
            FRAngle = new LoggedNetworkNumber(globalPrefix+prefix+"/Front Right Angle",0.0);
            BLAngle = new LoggedNetworkNumber(globalPrefix+prefix+"/Back Left Angle",0.0);
            BRAngle = new LoggedNetworkNumber(globalPrefix+prefix+"/Back Right Angle",0.0);
            ChassisAngle = new LoggedNetworkNumber(globalPrefix+prefix+"/Robot Angle",0.0);
        } else {
            FLSpeed = FRSpeed = BLSpeed = BRSpeed = FLAngle = FRAngle = BLAngle = BRAngle = ChassisAngle = null;
        }
    }

    public void updateDrivetrain(SwerveModuleState[] states, Rotation2d rotation){
        FLSpeed.set(states[0].speedMetersPerSecond);
        FRSpeed.set(states[1].speedMetersPerSecond);
        BLSpeed.set(states[2].speedMetersPerSecond);
        BRSpeed.set(states[3].speedMetersPerSecond);

        FLAngle.set(states[0].angle.getRadians());
        FRAngle.set(states[1].angle.getRadians());
        BLAngle.set(states[2].angle.getRadians());
        BRAngle.set(states[3].angle.getRadians());

        ChassisAngle.set(rotation.getRadians());
    }
}
