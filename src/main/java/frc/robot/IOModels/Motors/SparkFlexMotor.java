package frc.robot.IOModels.Motors;

import org.littletonrobotics.junction.Logger;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.units.measure.Voltage;
import frc.robot.GlobalConstants;

public class SparkFlexMotor implements Motor{
    public static enum ControlMode{
        kPosition(0),
        kVelocity(1);
        private final ClosedLoopSlot slot;
        private ControlMode(int val){
            this.slot = ClosedLoopSlot.fromInt(val);
        }
    }

    private final MotorIO motor;
    private final MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
    private MotorConfig config;

    public SparkFlexMotor(int id, MotorConfig config){
        this.config = config;
        if(config.name == null){
            config = config.withName("SparkFlexMotor"+id);
        }

        switch (GlobalConstants.currentMode){
            case REAL:
                motor = new PhysicalSparkFlexMotorIO(id,config);
                break;
            case SIM:
                motor = new SimulatedSparkFlexMotor(id,config); // TODO: Implement sim
                break;
            case REPLAY:
                motor = new MotorIO() {};
                break;
            default:
                motor = new MotorIO() {};
                break;
        }
    }

    @Override
    public void setPositionPID(double pos) {
        motor.setPositionPID(pos);
    }

    @Override
    public void setVelocityPID(double vel) {
        motor.setVelocityPID(vel);
    }

    @Override
    public void setEncoderPos(double pos) {
        motor.setEncoderPos(pos);
    }

    @Override
    public void setVoltage(Voltage volts) {
        motor.setVoltage(volts);
    }

    @Override
    public double getPositionRad() {
        return inputs.positionRad;
    }

    @Override
    public double getVelocityRadPerSec() {
        return inputs.velocityRadPerSec;
    }

    @Override
    public double getVoltageVolts() {
        return inputs.voltageVolts;
    }

    @Override
    public double getCurrentAmps() {
        return inputs.currentAmps;
    }

    @Override
    public void update() {
        motor.updateInputs(inputs);
        Logger.processInputs(config.name, inputs);
    }

    @Override
    public void updateConfig(MotorConfig newConfig) {
        config = newConfig;
        if(motor instanceof PhysicalSparkFlexMotorIO){
            PhysicalSparkFlexMotorIO handler = (PhysicalSparkFlexMotorIO)motor;

            IdleMode idleMode = null;
            switch(config.idleMode){
                case kBrake:
                    idleMode = IdleMode.kBrake;
                    break;
                case kCoast:
                    idleMode = IdleMode.kCoast;
                    break; 
            }
            handler.config
                .smartCurrentLimit(config.currentLimit)
                .idleMode(idleMode);
            handler.config.encoder
                .positionConversionFactor(config.positionConversionFactor * 2 * Math.PI) // Also convert to radians from rotations
                .velocityConversionFactor(config.velocityConversionFactor * 2 * Math.PI / 60); // RPM to Rad/sec
            handler.config.closedLoop
                .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                .minOutput(-1, ControlMode.kPosition.slot)
                .maxOutput(1, ControlMode.kPosition.slot)
                .positionWrappingEnabled(config.poseWrapping)
                .pid(
                    config.posGains.kP,
                    config.posGains.kI,
                    config.posGains.kD,
                    ControlMode.kPosition.slot
                )
                .feedForward
                    .svag(
                        config.posGains.kS,
                        config.posGains.kV,
                        config.posGains.kA,
                        config.posGains.kG,
                        ControlMode.kPosition.slot
                    );
            handler.config.closedLoop
                .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                .minOutput(-1, ControlMode.kVelocity.slot)
                .maxOutput(1, ControlMode.kVelocity.slot)
                .pid(
                    config.velGains.kP,
                    config.velGains.kI,
                    config.velGains.kD,
                    ControlMode.kVelocity.slot
                )
                .feedForward
                    .svag(
                        config.velGains.kS,
                        config.velGains.kV,
                        config.velGains.kA,
                        config.velGains.kG,
                        ControlMode.kVelocity.slot
                    );
            
            handler.motor.configure(handler.config, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);
        }
    }

    private static class PhysicalSparkFlexMotorIO implements MotorIO{
        private final SparkFlex motor;
        private final SparkFlexConfig config;    
        private final RelativeEncoder encoder;
        private final SparkClosedLoopController controller;
        private final int id;

        public PhysicalSparkFlexMotorIO(int id, MotorConfig config){
            MotorType motorType = null;
            switch(config.motorType){
                case kBrushed:
                    motorType = MotorType.kBrushed;
                    break;
                case kBrushless:
                    motorType = MotorType.kBrushless;
                    break;
            }

            IdleMode idleMode = null;
            switch(config.idleMode){
                case kBrake:
                    idleMode = IdleMode.kBrake;
                    break;
                case kCoast:
                    idleMode = IdleMode.kCoast;
                    break; 
            }

            this.id = id;
            this.motor = new SparkFlex(id, motorType);
            this.config = new SparkFlexConfig();

            this.config
                .smartCurrentLimit(config.currentLimit)
                .idleMode(idleMode);
            this.config.encoder
                .positionConversionFactor(config.positionConversionFactor * 2 * Math.PI) // Also convert to radians from rotations
                .velocityConversionFactor(config.velocityConversionFactor * 2 * Math.PI / 60); // RPM to Rad/sec
            this.config.closedLoop
                .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                .minOutput(-1, ControlMode.kPosition.slot)
                .maxOutput(1, ControlMode.kPosition.slot)
                .positionWrappingEnabled(config.poseWrapping)
                .pid(
                    config.posGains.kP,
                    config.posGains.kI,
                    config.posGains.kD,
                    ControlMode.kPosition.slot
                )
                .feedForward
                    .svag(
                        config.posGains.kS,
                        config.posGains.kV,
                        config.posGains.kA,
                        config.posGains.kG,
                        ControlMode.kPosition.slot
                    );
            this.config.closedLoop
                .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                .minOutput(-1, ControlMode.kVelocity.slot)
                .maxOutput(1, ControlMode.kVelocity.slot)
                .pid(
                    config.velGains.kP,
                    config.velGains.kI,
                    config.velGains.kD,
                    ControlMode.kVelocity.slot
                )
                .feedForward
                    .svag(
                        config.velGains.kS,
                        config.velGains.kV,
                        config.velGains.kA,
                        config.velGains.kG,
                        ControlMode.kVelocity.slot
                    );
            
            this.motor.configure(this.config, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);
            this.encoder = motor.getEncoder();
            this.controller = motor.getClosedLoopController();
        }

        @Override
        public void setVelocityPID(double vel){
            controller.setSetpoint(vel, ControlType.kVelocity, ControlMode.kVelocity.slot);
        }

        @Override
        public void setPositionPID(double pos){
            controller.setSetpoint(pos, ControlType.kPosition, ControlMode.kPosition.slot);
        }

        @Override
        public void setEncoderPos(double pos){
            encoder.setPosition(pos);
        }

        @Override
        public void setVoltage(Voltage volts){
            motor.setVoltage(volts);
        }

        @Override
        public void updateInputs(MotorInputs inputs) {
            inputs.currentAmps = motor.getOutputCurrent();
            inputs.voltageVolts = motor.getAppliedOutput()*motor.getBusVoltage();
            inputs.positionRad = encoder.getPosition();
            inputs.velocityRadPerSec = encoder.getVelocity();
        }
    }

    // TODO: implement
    private static class SimulatedSparkFlexMotor implements MotorIO{
        private MotorConfig config;
        private final int id;
        public SimulatedSparkFlexMotor(int id, MotorConfig config){
            this.id = id;
            this.config = config;
        }
    }

}
