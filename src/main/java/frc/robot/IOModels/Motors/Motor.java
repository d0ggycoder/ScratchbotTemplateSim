package frc.robot.IOModels.Motors;

import java.util.HashSet;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import frc.robot.Utilities.PIDGains;

public interface Motor {
    public void setVelocityPID(double vel);
    public void setPositionPID(double pos);
    public void setEncoderPos(double pos);
    public void setVoltage(Voltage volts);

    public double getVelocityRadPerSec();
    public double getPositionRad();
    public double getVoltageVolts();
    public double getCurrentAmps();

    public void update();
    public void updateConfig(MotorConfig newConfig);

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
        public final PIDGains posGains;
        public final PIDGains velGains;
        public final boolean poseWrapping;
        public final double wrapLow;
        public final double wrapHigh;
        public final boolean reversed;
        public final IdleMode idleMode;
        public final double positionConversionFactor;
        public final double velocityConversionFactor;
        public final MotorType motorType;
        public final int currentLimit;
        public final String name;

        public static final MotorConfig defaultConfig = new MotorConfig(
            PIDGains.kZero,
            PIDGains.kZero,
            true,
            0,
            Math.PI*2,
            false,
            IdleMode.kCoast,
            1,
            1,
            MotorType.kBrushless,
            60,
            null
        );

        private MotorConfig(PIDGains posGains, PIDGains velGains, boolean poseWrapping, double wrapLow, double wrapHigh,
                            boolean reversed, IdleMode idleMode, double positionConversionFactor, double velocityConversionFactor,
                            MotorType motorType, int currentLimit, String name){
            this.posGains =  posGains;
            this.velGains =  velGains;
            this.poseWrapping =  poseWrapping;
            this.wrapLow =  wrapLow;
            this.wrapHigh =  wrapHigh;
            this.reversed =  reversed;
            this.idleMode =  idleMode;
            this.positionConversionFactor =  positionConversionFactor;
            this.velocityConversionFactor =  velocityConversionFactor;
            this.motorType =  motorType;
            this.currentLimit =  currentLimit;
            this.name =  name;
        }

        public MotorConfig(MotorConfig other){
            this.posGains = other.posGains;
            this.velGains = other.velGains;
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
            takenNames.add(name);
            return new MotorConfig(
                posGains,
                velGains,
                poseWrapping,
                wrapLow,
                wrapHigh,
                reversed,
                idleMode,
                positionConversionFactor,
                velocityConversionFactor,
                motorType,
                currentLimit,
                name
            );
        }

        /**
         * Makes a copy of configuration object with positional PID coefficients<p>
         * Note that it's better not to do this from an array where possible to prevent ambiguity; use 
         * @param posGains The new positional PID gains
         * @return The new object 
         */
        public MotorConfig withPositionPID(PIDGains posGains){
            return new MotorConfig(
                posGains,
                velGains,
                poseWrapping,
                wrapLow,
                wrapHigh,
                reversed,
                idleMode,
                positionConversionFactor,
                velocityConversionFactor,
                motorType,
                currentLimit,
                name
            );
        }

        /**
         * Makes a copy of configuration with velocity-related PID coefficients <p>
         * Note that it's better not to do this from an array where possible to prevent ambiguity; use 
         * @param velGains The new velocity gains
         * @return The new object
         */
        public MotorConfig withVelocityPID(PIDGains velGains){
            return new MotorConfig(
                posGains,
                velGains,
                poseWrapping,
                wrapLow,
                wrapHigh,
                reversed,
                idleMode,
                positionConversionFactor,
                velocityConversionFactor,
                motorType,
                currentLimit,
                name
            );
        }

        public MotorConfig withPositionConversionFactor(double positionConversionFactor){
            return new MotorConfig(
                posGains,
                velGains,
                poseWrapping,
                wrapLow,
                wrapHigh,
                reversed,
                idleMode,
                positionConversionFactor,
                velocityConversionFactor,
                motorType,
                currentLimit,
                name
            );
        }

        public MotorConfig withVelocityConversionFactor(double velocityConversionFactor){
            return new MotorConfig(
                posGains,
                velGains,
                poseWrapping,
                wrapLow,
                wrapHigh,
                reversed,
                idleMode,
                positionConversionFactor,
                velocityConversionFactor,
                motorType,
                currentLimit,
                name
            );
        }

        public MotorConfig withIdleMode(IdleMode idleMode){
            return new MotorConfig(
                posGains,
                velGains,
                poseWrapping,
                wrapLow,
                wrapHigh,
                reversed,
                idleMode,
                positionConversionFactor,
                velocityConversionFactor,
                motorType,
                currentLimit,
                name
            );
        }

        public MotorConfig withPoseWrapping(boolean poseWrapping){
            return new MotorConfig(
                posGains,
                velGains,
                poseWrapping,
                wrapLow,
                wrapHigh,
                reversed,
                idleMode,
                positionConversionFactor,
                velocityConversionFactor,
                motorType,
                currentLimit,
                name
            );
        }

        public MotorConfig withPoseWrappingBounds(double low, double high){
            return new MotorConfig(
                posGains,
                velGains,
                true,
                low,
                high,
                reversed,
                idleMode,
                positionConversionFactor,
                velocityConversionFactor,
                motorType,
                currentLimit,
                name
            );
        }

        public MotorConfig withReversed(boolean reversed){
            return new MotorConfig(
                posGains,
                velGains,
                poseWrapping,
                wrapLow,
                wrapHigh,
                reversed,
                idleMode,
                positionConversionFactor,
                velocityConversionFactor,
                motorType,
                currentLimit,
                name
            );
        }
    }
}
