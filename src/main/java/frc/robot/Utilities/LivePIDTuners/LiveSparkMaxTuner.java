package frc.robot.Utilities.LivePIDTuners;

import frc.robot.IOModels.Motors.SparkMaxMotor;

public class LiveSparkMaxTuner extends LivePIDTuner{
    public LiveSparkMaxTuner(SparkMaxMotor motor){
        super(
            motor.getMotorConfig().name,
            motor.getControlMode() == SparkMaxMotor.ControlMode.kPosition ? motor.getMotorConfig().kPIDPos : motor.getMotorConfig().kPIDVel,
            motor::updatePID
        );
    }

    public LiveSparkMaxTuner(SparkMaxMotor motor, double[] defaultPID){
        super(motor.getMotorConfig().name, defaultPID, motor::updatePID);
    }
}
