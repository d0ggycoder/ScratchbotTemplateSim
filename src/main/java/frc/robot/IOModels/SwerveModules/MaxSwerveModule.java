package frc.robot.IOModels.SwerveModules;

import static edu.wpi.first.units.Units.*;

import java.util.function.Supplier;

import frc.robot.Robot;
import frc.robot.IOModels.Motors.SparkFlexMotor;
import frc.robot.IOModels.Motors.SparkMaxMotor;
import frc.robot.GlobalConstants;

import org.ironmaple.simulation.drivesims.SwerveModuleSimulation;
import org.ironmaple.simulation.drivesims.configs.SwerveModuleSimulationConfig;
import org.ironmaple.simulation.motorsims.SimulatedMotorController;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.RobotController;
import frc.robot.IOModels.Motors.Motor.MotorConfig;

/**
 * A swerve module class that corresponds to the prebuilt Rev swerve module
 */
public class MaxSwerveModule implements SwerveModule{
    private static final double wheelRadiusMeters = Meters.convertFrom(1.5, Inches);
    private static final double wheelCircumferenceMeters = 2*Math.PI*wheelRadiusMeters;
    private static final double wheelWidthMeters = Meters.convertFrom(1, Inches);

    // This is the number of rotations of the steer motor / the number of rotations of the wheel
    private static final double steerRatio = 9424.0/203.0; //TODO: Confirm that this is appropriate for your team!
    
    // This is the number of rotations of the drive motor / the number of rotations of the wheel
    private static final double driveRatio = 5.08/1;
    // private static final double steeringMOI = 1.0/12 * 0.079 * (3*wheelRadius*wheelRadius + wheelWidth*wheelWidth); // 1/12 * M(3R^2+L^2)
    private static final double steeringMOI = 0.01; //TODO: check value

    //This is the number of meters a wheel covers per one radian of rotation
    private static final double drivingEncoderMetersPerRad = wheelRadiusMeters * driveRatio;

    public static final MotorConfig kDefaultDriveMotorConfig = MotorConfig.defaultConfig
        .withPositionConversionFactor(driveRatio)
        .withVelocityConversionFactor(driveRatio)
        .withIdleMode(null)
        .withPoseWrapping(false);
    
    public static final MotorConfig kDefaultSteerMotorConfig = MotorConfig.defaultConfig
        .withPositionConversionFactor(steerRatio)
        .withVelocityConversionFactor(steerRatio)
        .withIdleMode(null)
        .withPoseWrapping(false);

    private final SwerveModuleIO module;
    private final String name;
    private final SwerveModuleInputsAutoLogged inputs = new SwerveModuleInputsAutoLogged();

    public MaxSwerveModule(int drivingMotorID, MotorConfig driveConfig, int steerMotorID, MotorConfig steerConfig, String moduleName){
        switch(GlobalConstants.currentMode){
            case REAL:
                this.module = new PhysicalMaxSwerveModule(drivingMotorID, driveConfig, steerMotorID, steerConfig);
                break;
            case SIM:
                this.module = new SimulatedMaxSwerveModule(drivingMotorID,driveConfig,steerMotorID,steerConfig);
                break;
            case REPLAY:
                this.module = new SwerveModuleIO(){};
                break;
            default:
                this.module = new SwerveModuleIO(){};
                break;
        }
        name = moduleName;
    }
    
    public MaxSwerveModule(int drivingMotorID, MotorConfig driveConfig, int steerMotorID, MotorConfig steerConfig){
        this(drivingMotorID,driveConfig,steerMotorID,steerConfig,"Module_DriveID_"+drivingMotorID+"_SteerID_"+steerMotorID);
    }

    private MaxSwerveModule(SwerveModuleIO module, String name){
        this.name = name;
        this.module = module;
    }
    
    public static MaxSwerveModule getSimulatedModule(int drivingMotorID, MotorConfig driveConfig, int steerMotorID, MotorConfig steerConfig){
        String name = "Module_DriveID_"+drivingMotorID+"_SteerID_"+steerMotorID;
        return new MaxSwerveModule(new SimulatedMaxSwerveModule(drivingMotorID,driveConfig,steerMotorID,steerConfig),name);
    }

    public static MaxSwerveModule getPhysicalModule(int drivingMotorID, MotorConfig driveConfig, int steerMotorID, MotorConfig steerConfig){
        String name = "Module_DriveID_"+drivingMotorID+"_SteerID_"+steerMotorID;
        return new MaxSwerveModule(new PhysicalMaxSwerveModule(drivingMotorID, driveConfig, steerMotorID, steerConfig),name);
    }
    
    public static MaxSwerveModule getSimulatedModule(int drivingMotorID, MotorConfig driveConfig, int steerMotorID, MotorConfig steerConfig, String moduleName){
        return new MaxSwerveModule(new SimulatedMaxSwerveModule(drivingMotorID,driveConfig,steerMotorID,steerConfig),moduleName);
    }

    public static MaxSwerveModule getPhysicalModule(int drivingMotorID, MotorConfig driveConfig, int steerMotorID, MotorConfig steerConfig, String moduleName){
        return new MaxSwerveModule(new PhysicalMaxSwerveModule(drivingMotorID, driveConfig, steerMotorID, steerConfig), moduleName);
    }

    @Override
    public void setSwerveState(SwerveModuleState state){
        Rotation2d currentAngle = new Rotation2d(inputs.steerPositionRad);
        state.optimize(currentAngle); 
        state.speedMetersPerSecond*=state.angle.minus(currentAngle).getCos();

        this.module.setDriveVelocity(state.speedMetersPerSecond / wheelRadiusMeters);
        this.module.setSteerRotation(state.angle.getRadians());

        Logger.recordOutput("Drivetrain/"+name+"/TargetState", state);
    }

    @Override
    public void update(){
        this.module.updateInputs(inputs);
        Logger.processInputs("Drivetrain/"+name, inputs);
    }

    @Override
    public SwerveModuleState getSwerveModuleState(){
        return new SwerveModuleState(inputs.driveVelocityRadPerSec*wheelRadiusMeters,Rotation2d.fromRadians(inputs.steerPositionRad));
    }  

    @Override
    public SwerveModulePosition getSwerveModulePosition(){
        return new SwerveModulePosition(inputs.drivePositionRad*wheelRadiusMeters,Rotation2d.fromRadians(inputs.steerPositionRad));
    }

    private static class PhysicalMaxSwerveModule implements SwerveModuleIO{
        private final SparkFlexMotor drivingMotor;
        private final SparkMaxMotor steerMotor;
        public PhysicalMaxSwerveModule(int drivingMotorID, MotorConfig driveConfig, int steerMotorID, MotorConfig steerConfig){
            drivingMotor = new SparkFlexMotor(drivingMotorID, driveConfig);
            steerMotor = new SparkMaxMotor(steerMotorID, steerConfig);
        }

        @Override
        public void setDriveVelocity(double velRadPerSec) {
            drivingMotor.setVelocityPID(velRadPerSec);
        }

        @Override
        public void setSteerRotation(double rotRad) {
            steerMotor.setPositionPID(rotRad);
        }

        @Override
        public void updateInputs(SwerveModuleInputs inputs){
            inputs.driveVelocityRadPerSec = drivingMotor.getVelocityRadPerSec();
            inputs.drivePositionRad = drivingMotor.getPositionRad();
            inputs.driveAppliedVolts = drivingMotor.getVoltageVolts();

            inputs.steerVelocityRadPerSec = steerMotor.getVelocityRadPerSec();
            inputs.steerPositionRad = steerMotor.getPositionRad();
            inputs.steerAppliedVolts = steerMotor.getVoltageVolts();
        }
    }

    public static class SimulatedMaxSwerveModuleGetter implements Supplier<SwerveModuleSimulation>{
        private final SwerveModuleIO module;
        public SimulatedMaxSwerveModuleGetter(SwerveModule module){
            if(module instanceof MaxSwerveModule){
                this.module = ((MaxSwerveModule)module).module;
            } else {
                throw new IllegalArgumentException("SimulatedMaxSwerveModuleGetter must be used on a MaxSwerveModule");
            }
        }
        @Override
        public SwerveModuleSimulation get(){
            if(module instanceof SimulatedMaxSwerveModule){
                return ((SimulatedMaxSwerveModule)module).moduleSimulation;
            } else {
                return null;
            }
        }
    }

    private static class SimulatedMaxSwerveModule implements SwerveModuleIO{
        private final SwerveModuleSimulation moduleSimulation;
        private final SimulatedMotorController.GenericMotorController driveMotor;
        private final SimulatedMotorController.GenericMotorController steerMotor;
        private final PIDController driveController;
        private final PIDController steerController;
        private MotorConfig driveConfig;
        private MotorConfig steerConfig;
        private final int driveMotorID;
        private final int steerMotorID;

        public SimulatedMaxSwerveModule(int drivingMotorID, MotorConfig driveConfig, int steerMotorID, MotorConfig steerConfig){
            moduleSimulation = new SwerveModuleSimulation(new SwerveModuleSimulationConfig(
                DCMotor.getNeoVortex(1),
                DCMotor.getNeo550(1),
                driveConfig.velocityConversionFactor, 
                steerConfig.positionConversionFactor,
                Volts.of(0.1), 
                Volts.of(0.1), 
                Meters.of(wheelRadiusMeters),
                KilogramSquareMeters.of(steeringMOI),
                1.6
            ));
            steerMotor = moduleSimulation.useGenericControllerForSteer().withCurrentLimit(Amps.of(steerConfig.currentLimit));
            driveMotor = moduleSimulation.useGenericMotorControllerForDrive().withCurrentLimit(Amps.of(driveConfig.currentLimit));
            driveController = new PIDController(driveConfig.velGains.kP, driveConfig.velGains.kI, driveConfig.velGains.kD);
            steerController = new PIDController(steerConfig.posGains.kP, steerConfig.posGains.kI, steerConfig.posGains.kD);
            steerController.enableContinuousInput(-Math.PI, Math.PI);
            this.driveConfig = driveConfig;
            this.steerConfig = steerConfig;
            this.driveMotorID=drivingMotorID;
            this.steerMotorID = steerMotorID;

            if(this.driveConfig.name == null) this.driveConfig = this.driveConfig.withName("DriveMotor"+drivingMotorID);
            if(this.steerConfig.name == null) this.steerConfig = this.steerConfig.withName("SteerMotor"+steerMotorID);
        }

        @Override
        public void setDriveVelocity(double velRadPerSec) {
            driveController.setSetpoint(velRadPerSec);
        }

        @Override
        public void setSteerRotation(double rotRad) {
            steerController.setSetpoint(rotRad);
        }

        @Override
        public void updateInputs(SwerveModuleInputs inputs){            
            double curDriveSpeed = moduleSimulation.getDriveWheelFinalSpeed().in(RadiansPerSecond);
            double driveSignalClosedLoop = driveController.calculate(curDriveSpeed); 
            double driveSignal = Math.signum(driveSignalClosedLoop)*driveConfig.velGains.kS
                +driveSignalClosedLoop*driveConfig.velGains.kV
                +driveSignalClosedLoop;
            driveSignal = MathUtil.clamp(driveSignal,-1,1);
            double driveVoltage = driveSignal*RobotController.getBatteryVoltage();
            driveMotor.requestVoltage(Volts.of(driveVoltage));

            Logger.recordOutput("Drivetrain/"+this.driveConfig.name+"/SetVoltage",driveVoltage);
            Logger.recordOutput("Drivetrain/"+this.driveConfig.name+"/SetSignal",driveSignal);
            
            double curSteerAngle = MathUtil.angleModulus(moduleSimulation.getSteerAbsoluteAngle().in(Radians));
            double steerSignalClosedLoop = steerController.calculate(curSteerAngle);
            double steerSignal = Math.signum(steerSignalClosedLoop)*steerConfig.posGains.kS
                +steerSignalClosedLoop*steerConfig.posGains.kV
                +steerSignalClosedLoop;
            steerSignal = MathUtil.clamp(steerSignal,-1,1);
            double steerVoltage = steerSignal*RobotController.getBatteryVoltage();
            steerMotor.requestVoltage(Volts.of(steerVoltage));

            Logger.recordOutput("Drivetrain/"+this.steerConfig.name+"/SetVoltage",steerVoltage);
            Logger.recordOutput("Drivetrain/"+this.steerConfig.name+"/SetSignal",steerSignal);

            inputs.driveVelocityRadPerSec = moduleSimulation.getDriveWheelFinalSpeed().in(RadiansPerSecond);
            inputs.drivePositionRad = moduleSimulation.getDriveWheelFinalPosition().in(Radians);
            inputs.driveAppliedVolts = driveVoltage;
            inputs.driveCurrentAmps = moduleSimulation.getDriveMotorSupplyCurrent().in(Amps);
            
            inputs.steerVelocityRadPerSec = moduleSimulation.getSteerAbsoluteEncoderSpeed().in(RadiansPerSecond);
            inputs.steerPositionRad = moduleSimulation.getSteerAbsoluteAngle().in(Radians);
            inputs.steerAppliedVolts = steerVoltage;
            inputs.steerCurrentAmps = moduleSimulation.getSteerMotorSupplyCurrent().in(Amps);
        }
    }
}
