package frc.robot.IOModels.Motors;

import org.littletonrobotics.junction.AutoLog;

import edu.wpi.first.units.measure.Voltage;

public interface MotorIO {
    @AutoLog
    public static class MotorInputs{
        double velocityRadPerSec;
        double positionRad;
        double voltageVolts;
        double currentAmps;
    }
    public default void setVelocityPID(double vel){};
    public default void setPositionPID(double pos){};
    public default void setEncoderPos(double pos){};
    public default void setVoltage(Voltage volts){};
    public default void updateInputs(MotorInputs inputs){};
}