package frc.robot.IOModels.Motors;

import java.util.HashSet;

import org.littletonrobotics.junction.AutoLog;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;

public interface MotorIO {
    @AutoLog
    public static class MotorInputs{
        double velocity;
        double position;
        double voltage;
        double current;
    }
    public void setVelocityPID(double vel);
    public void setPositionPID(double pos);
    public void setEncoderPos(double pos);
    public void setVoltage(Voltage volts);

    public double getVelocityRadPerSec();
    public double getPositionRad();
    public double getVoltageVolts();
    public double getCurrentAmps();

    public void updateInputs(MotorInputs inputs);

    public static class MotorConfig{
        private static final HashSet<String> takenNames = new HashSet<>();

        public static enum IdleMode{
            kCoast,
            kBrake;
        }
        public static enum MotorType{
            kBrushed,
            kBrushless;
        }
        //Order: kP, kI, kD, kS, kV
        public double[] kPIDPos; 
        public double[] kPIDVel;
        public boolean poseWrapping;
        public double wrapLow;
        public double wrapHigh;
        public boolean reversed;
        public IdleMode idleMode;
        public double positionConversionFactor;
        public double velocityConversionFactor;
        public MotorType motorType;
        public int currentLimit;
        public String name;
        
        public MotorConfig(){
            kPIDPos = new double[5]; 
            kPIDVel = new double[5];
            poseWrapping = true;
            wrapLow = 0;
            wrapHigh = 2*Math.PI;
            reversed = false;
            idleMode = IdleMode.kCoast;
            positionConversionFactor = 1;
            velocityConversionFactor = 1;
            currentLimit = 60;
            motorType = null;
            name = null;
        }

        public MotorConfig(MotorConfig other){
            this.kPIDPos = other.kPIDPos;
            this.kPIDVel = other.kPIDVel;
            this.poseWrapping = other.poseWrapping;
            this.wrapLow = other.wrapLow;
            this.wrapHigh = other.wrapHigh;
            this.reversed = other.reversed;
            this.idleMode = other.idleMode;
            this.positionConversionFactor = other.positionConversionFactor;
            this.velocityConversionFactor = other.velocityConversionFactor;
            this.motorType = other.motorType;
            this.currentLimit = other.currentLimit;
            this.name = other.name;
        }

        /**
         * Makes a copy of configuration object with this name<p>
         * This should automatically be set to the motor ID by the motor constructor
         * if not explicitly set otherwise  
         * @param name The name to set in logging
         * @return The new object
         */
        public MotorConfig withName(String name){
            if(takenNames.contains(name) ){
                new Alert("Motor Name: "+name+" already in use",AlertType.kWarning).set(true);
            }
            MotorConfig ret = new MotorConfig(this);
            ret.name = name;
            return this;
        }

        /**
         * Makes a copy of configuration object with positional PID coefficients<p>
         * Note that it's better not to do this from an array where possible to prevent ambiguity; use 
         * @param pidArr Array of PID coefficients in the order of [kP,kI,kD,kV,kS]
         * @return The new object 
         */
        public MotorConfig withPositionPID(double[] pidArr){
            MotorConfig ret = new MotorConfig(this);
            ret.kPIDPos[0] = pidArr[0];
            ret.kPIDPos[1] = pidArr[1];
            ret.kPIDPos[2] = pidArr[2];
            if(pidArr.length >= 4) ret.kPIDPos[3] = pidArr[3];
            if(pidArr.length >= 5) ret.kPIDPos[4] = pidArr[4];
            return ret;
        }

        /**
         * Makes a copy of configuration object with positional PID coefficients
         * @param kP Proportional control gain 
         * @param kI Integral control gain 
         * @param kD Derivative control gain
         * @return The new object
         */
        public MotorConfig withPositionPID(double kP, double kI, double kD){
            MotorConfig ret = new MotorConfig(this);
            ret.kPIDPos[0] = kP;
            ret.kPIDPos[1] = kI;
            ret.kPIDPos[2] = kD;
            return ret;
        }

        /**
         * Makes a copy of configuration object with positional PID coefficients
         * @param kP Proportional control gain 
         * @param kI Integral control gain 
         * @param kD Derivative control gain
         * @param kS Static friction control gain
         * @param kV Cruise velocity voltage control gain
         * @return The new object
         */
        public MotorConfig withPositionPID(double kP, double kI, double kD, double kS, double kV){
            MotorConfig ret = new MotorConfig(this);
            ret.kPIDPos[0] = kP;
            ret.kPIDPos[1] = kI;
            ret.kPIDPos[2] = kD;
            ret.kPIDPos[3]= kS;
            ret.kPIDPos[4] = kV;
            return ret;
        }

        /**
         * Makes a copy of configuration with velocity-related PID coefficients <p>
         * Note that it's better not to do this from an array where possible to prevent ambiguity; use 
         * @param pidArr Array of PID coefficients in the order of [kP,kI,kD,kV,kS]
         * @return The new object
         */
        public MotorConfig withVeloctiyPID(double[] pidArr){
            MotorConfig ret = new MotorConfig(this);
            ret.kPIDVel[0] = pidArr[0];
            ret.kPIDVel[1] = pidArr[1];
            ret.kPIDVel[2] = pidArr[2];
            if(pidArr.length >= 4) ret.kPIDVel[3] = pidArr[3];
            if(pidArr.length >= 5) ret.kPIDVel[4] = pidArr[4];
            return ret;
        }

        /**
         * Makes a copy of configuration with velocity-related PID coefficients
         * @param kP Proportional control gain 
         * @param kI Integral control gain 
         * @param kD Derivative control gain
         * @return The new object
         */
        public MotorConfig withVelocityPID(double kP, double kI, double kD){
            MotorConfig ret = new MotorConfig(this);
            ret.kPIDVel[0] = kP;
            ret.kPIDVel[1] = kI;
            ret.kPIDVel[2] = kD;
            return ret;
        }

        /**
         * Sets the velocity-related PID coefficients of this configuration object
         * @param kP Proportional control gain 
         * @param kI Integral control gain 
         * @param kD Derivative control gain
         * @param kS Static friction control gain
         * @param kV Cruise velocity voltage control gain
         * @return The new object
         */
        public MotorConfig withVelocityPID(double kP, double kI, double kD, double kS, double kV){
            MotorConfig ret = new MotorConfig(this);
            ret.kPIDVel[0] = kP;
            ret.kPIDVel[1] = kI;
            ret.kPIDVel[2] = kD;
            ret.kPIDVel[3] = kS;
            ret.kPIDVel[4] = kV;
            return ret;
        }

        public MotorConfig withPositionConversionFactor(double positionConversionFactor){
            MotorConfig ret = new MotorConfig(this);
            ret.positionConversionFactor = positionConversionFactor;
            return ret;
        }

        public MotorConfig withVelocityConversionFactor(double velocityConversionFactor){
            MotorConfig ret = new MotorConfig(this);
            ret.velocityConversionFactor = velocityConversionFactor;
            return ret;
        }

        public MotorConfig withIdleMode(IdleMode idleMode){
            MotorConfig ret = new MotorConfig(this);
            ret.idleMode = idleMode;
            return ret;
        }

        public MotorConfig withPoseWrapping(boolean poseWrapping){
            MotorConfig ret = new MotorConfig(this);
            ret.poseWrapping = poseWrapping;
            return ret;
        }

        public MotorConfig withReversed(boolean reversed){
            MotorConfig ret = new MotorConfig(this);
            ret.reversed = reversed;
            return ret;
        }
    }
}
