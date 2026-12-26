package frc.robot.IOModels.Motors;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.units.measure.Voltage;

public class SparkMaxMotor implements MotorIO{
    public static enum ControlMode{
        kPosition(0),
        kVelocity(1);
        private final int val;
        private final ClosedLoopSlot slot;
        private ControlMode(int val){
            this.val = val;
            this.slot = ClosedLoopSlot.fromInt(val);
        }
    }

    private final SparkMax motor;
    private final SparkMaxConfig config;
    private final RelativeEncoder encoder;
    private final SparkClosedLoopController controller;
    private final int id;
    private final MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();

    private MotorConfig motorConfig;
    private ControlMode mode;

    public SparkMaxMotor(int id, MotorConfig config){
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
        this.motor = new SparkMax(id, motorType);
        this.config = new SparkMaxConfig();

        if(config.name == null){
            this.motorConfig = config.withName(Integer.valueOf(id).toString());
        } else {
            this.motorConfig = config;
        }

        this.config
            .smartCurrentLimit(config.currentLimit)
            .idleMode(idleMode);
        this.config.encoder
            .positionConversionFactor(config.positionConversionFactor)
            .velocityConversionFactor(config.velocityConversionFactor);
        this.config.closedLoop
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .minOutput(-1, ControlMode.kPosition.slot)
            .maxOutput(1, ControlMode.kPosition.slot)
            .positionWrappingEnabled(config.poseWrapping)
            .pid(
                config.kPIDPos[0],
                config.kPIDPos[1],
                config.kPIDPos[2],
                ControlMode.kPosition.slot
            )
            .feedForward
                .kS(config.kPIDPos[3], ControlMode.kPosition.slot)
                .kV(config.kPIDPos[4], ControlMode.kPosition.slot);
        this.config.closedLoop
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .minOutput(-1, ControlMode.kVelocity.slot)
            .maxOutput(1, ControlMode.kVelocity.slot)
            .pid(
                config.kPIDVel[0],
                config.kPIDVel[1],
                config.kPIDVel[2],
                ControlMode.kVelocity.slot
            )
            .feedForward
                .kS(config.kPIDVel[3], ControlMode.kVelocity.slot)
                .kV(config.kPIDVel[4], ControlMode.kVelocity.slot);
        
        this.motor.configure(this.config, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);
        this.encoder = motor.getEncoder();
        this.controller = motor.getClosedLoopController();
        
    }

    @Override
    public void setVelocityPID(double vel){
        controller.setSetpoint(vel, ControlType.kVelocity, ControlMode.kVelocity.slot);
        mode = ControlMode.kVelocity;
    }

    @Override
    public void setPositionPID(double pos){
        controller.setSetpoint(pos, ControlType.kPosition, ControlMode.kPosition.slot);
        mode = ControlMode.kPosition;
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
    public double getVelocityRadPerSec(){
        return inputs.velocity;
    }

    @Override
    public double getPositionRad(){
        return inputs.position;
    }

    @Override
    public double getVoltageVolts(){
        return inputs.voltage;
    }

    @Override
    public double getCurrentAmps(){
        return inputs.current;
    }

    @Override
    public void updateInputs(MotorInputs inputs) {
        inputs.current = motor.getOutputCurrent();
        inputs.voltage = motor.getAppliedOutput()*motor.getBusVoltage();
        inputs.position = encoder.getPosition();
        inputs.velocity = encoder.getVelocity();
    }
    
    public void updatePID(double[] kPID, ControlMode mode){
        if(mode == ControlMode.kPosition){
            motorConfig = motorConfig.withPositionPID(kPID);
        } else if(mode == ControlMode.kVelocity){
            motorConfig = motorConfig.withVeloctiyPID(kPID);
        }
        this.config.closedLoop.pid(
            kPID[0],
            kPID[1],
            kPID[2],
            mode.slot)
        .feedForward
            .kS(kPID[4],mode.slot)
            .kV(kPID[5],mode.slot);
    }

    public void updatePID(double[] kPID){
        updatePID(kPID, mode);
    }

    public MotorConfig getMotorConfig(){
        return motorConfig;
    }

    public ControlMode getControlMode(){
        return mode;
    }
}
