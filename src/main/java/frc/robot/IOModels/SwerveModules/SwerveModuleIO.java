package frc.robot.IOModels.SwerveModules;

import org.littletonrobotics.junction.AutoLog;

public interface SwerveModuleIO {
    @AutoLog
    public static class SwerveModuleInputs{
        public double drivePositionRad = 0.0;
        public double driveVelocityRadPerSec = 0.0;
        public double driveAppliedVolts = 0.0;
        public double driveCurrentAmps = 0.0;

        public double steerPositionRad = 0.0;
        public double steerVelocityRadPerSec = 0.0;
        public double steerAppliedVolts = 0.0;
        public double steerCurrentAmps = 0.0;
    }

    public default void updateInputs(SwerveModuleInputs inputs){};
    public default void setSteerRotation(double rotRad){};
    public default void setDriveVelocity(double velRadPerSec){};
}
