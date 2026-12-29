package frc.robot.PremadeDrivetrains.SwerveDrivetrain;

import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;

public class GoToPoint extends Command{
    private static final double DIST_TOLERANCE = 0.1;
    private static final double VEL_TOLERANCE = 0.1;
    private static final double THETA_TOLERANCE = Math.PI/12;
    private static final double OMEGA_TOLERANCE = Math.PI/12;

    private final Pose2d targetPose;
    private final Supplier<Pose2d> poseSupplier;
    private final Supplier<ChassisSpeeds> speedSupplier;

    private PIDController distController = new PIDController(0.2, 0.001, 0.005);
    private PIDController rotationController = new PIDController(0.15, 0.001, 0);

    private TrapezoidProfile speedProfile = new TrapezoidProfile(
        new TrapezoidProfile.Constraints(DrivetrainConstants.maxDriveSpeed, DrivetrainConstants.maxAcceleration));
    private TrapezoidProfile.State initialLinearState;
    private TrapezoidProfile.State targetLinearState;

    private TrapezoidProfile rotationProfile = new TrapezoidProfile(
        new TrapezoidProfile.Constraints(DrivetrainConstants.maxTurnSpeed, DrivetrainConstants.maxTurnAcceleration));
    private TrapezoidProfile.State initialRotationState;
    private TrapezoidProfile.State targetRotationState;

    private double startTime;
    public GoToPoint(Pose2d targetPose, Supplier<Pose2d> poseSupplier, Supplier<ChassisSpeeds> speedSupplier){
        this.targetPose = targetPose;
        this.poseSupplier = poseSupplier;
        this.speedSupplier= speedSupplier;

        Logger.recordOutput("Drivetrain/GoToPoint/TargetPose", targetPose);
        initialLinearState = new TrapezoidProfile.State(0,getSpeed());
        targetLinearState = new TrapezoidProfile.State(getDistance(),0); 

        initialRotationState = new TrapezoidProfile.State(0,speedSupplier.get().omegaRadiansPerSecond);
        targetRotationState = new TrapezoidProfile.State(targetPose.getRotation().getRadians(),0);

        addRequirements(Drivetrain.getInstance());
    }

    private double getDistance(){
        return targetPose.minus(poseSupplier.get()).getTranslation().getNorm();
    }

    private double getTheta(){
        return MathUtil.angleModulus(targetPose.getRotation().minus(poseSupplier.get().getRotation()).getRadians());
    }

    private double getSpeed(){
        ChassisSpeeds speeds = speedSupplier.get();
        return speeds.vxMetersPerSecond*speeds.vxMetersPerSecond+speeds.vyMetersPerSecond*speeds.vyMetersPerSecond;
    }

    private double getOmega(){
        ChassisSpeeds speeds = speedSupplier.get();
        return speeds.omegaRadiansPerSecond;
    }

    @Override
    public void initialize() {
        startTime = Timer.getFPGATimestamp();
    }

    @Override
    public void execute() {
        TrapezoidProfile.State calculatedSpeedState = speedProfile.calculate(
            Timer.getFPGATimestamp()-startTime,initialLinearState,targetLinearState);
        double targetVel = calculatedSpeedState.velocity+distController.calculate(getDistance(),calculatedSpeedState.position);
        
        Translation2d delta = targetPose.getTranslation().minus(poseSupplier.get().getTranslation());
        Translation2d setVel = delta.times(targetVel/delta.getNorm());
        Logger.recordOutput("Drivetrain/GoToPoint/LinearControl/PIDMagnitude",distController.calculate(getDistance(),calculatedSpeedState.position));
        Logger.recordOutput("Drivetrain/GoToPoint/LinearControl/FeedforwardMagnitude",calculatedSpeedState.velocity);
        Logger.recordOutput("Drivetrain/GoToPoint/LinearControl/TargetVelocity",setVel);

        TrapezoidProfile.State calculatedRotationState = rotationProfile.calculate(
            Timer.getFPGATimestamp()-startTime, initialRotationState, targetRotationState);
        double targetOmega = calculatedRotationState.velocity+rotationController.calculate(getTheta(),calculatedRotationState.position);
        Logger.recordOutput("Drivetrain/GoToPoint/RotationalControl/PIDMagnitude",rotationController.calculate(getTheta(),calculatedRotationState.position));
        Logger.recordOutput("Drivetrain/GoToPoint/RotationalControl/FeedforwardMagnitude",calculatedRotationState.velocity);
        Logger.recordOutput("Drivetrain/GoToPoint/RotationalControl/TargetVelocity",targetOmega);

        Logger.recordOutput("Drivetrain/GoToPoint/Error/LinearVelocity",getSpeed());
        Logger.recordOutput("Drivetrain/GoToPoint/Error/LinearDist",getDistance());
        Logger.recordOutput("Drivetrain/GoToPoint/Error/Omega",getTheta());
        Logger.recordOutput("Drivetrain/GoToPoint/Error/LinearVelocity",getOmega());

        Drivetrain.getInstance().setSwerveStates(0, 0, targetOmega, true);
    }

    @Override
    public void end(boolean interrupted) {
        Drivetrain.getInstance().setSwerveStates(0, 0, 0, true);
    }

    @Override
    public boolean isFinished() {
        return getSpeed() < VEL_TOLERANCE && getDistance() < DIST_TOLERANCE && getTheta() < THETA_TOLERANCE && getOmega() < OMEGA_TOLERANCE;
    }
}
