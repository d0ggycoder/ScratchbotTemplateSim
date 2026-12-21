package frc.robot.Utilities.LivePIDTuners;

import frc.robot.IOModels.Motors.SparkFlexMotor;

public class LiveSparkFlexTuner extends LivePIDTuner{
    public LiveSparkFlexTuner(SparkFlexMotor motor){
        super(
            motor.getMotorConfig().name,
            motor.getControlMode() == SparkFlexMotor.ControlMode.kPosition ? motor.getMotorConfig().kPIDPos : motor.getMotorConfig().kPIDVel,
            motor::updatePID
        );
    }

    public LiveSparkFlexTuner(SparkFlexMotor motor, double[] defaultPID){
        super(motor.getMotorConfig().name, defaultPID, motor::updatePID);
    }
}
