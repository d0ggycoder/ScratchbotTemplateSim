package frc.robot.PremadeDrivetrains.SwerveDrivetrain;

import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;

public class GoToPoint extends Command{
    private static final double DIST_TOLERANCE = 0.01;
    private static final double VEL_TOLERANCE = 0.01;

    private final Pose2d targetPose;
    private final Supplier<Pose2d> poseSupplier;
    private final Supplier<ChassisSpeeds> speedSupplier;

    private PIDController distController = new PIDController(1.0, 0, 0);
    private TrapezoidProfile speedProfile = new TrapezoidProfile(
        new TrapezoidProfile.Constraints(DrivetrainConstants.maxDriveSpeed, DrivetrainConstants.maxAcceleration));
    private TrapezoidProfile.State initialState;
    private TrapezoidProfile.State targetState;

    private double startTime;
    public GoToPoint(Pose2d targetPose, Supplier<Pose2d> poseSupplier, Supplier<ChassisSpeeds> speedSupplier){
        this.targetPose = targetPose;
        this.poseSupplier = poseSupplier;
        this.speedSupplier= speedSupplier;

        Logger.recordOutput("Drivetrain/GoToPoint/TargetPose", targetPose);
        initialState = new TrapezoidProfile.State(0,getSpeed());
        targetState = new TrapezoidProfile.State(getDistance(),0); 
        addRequirements(Drivetrain.getInstance());
    }

    private double getDistance(){
        return targetPose.minus(poseSupplier.get()).getTranslation().getNorm();
    }

    private double getSpeed(){
        ChassisSpeeds speeds = speedSupplier.get();
        return speeds.vxMetersPerSecond*speeds.vxMetersPerSecond+speeds.vyMetersPerSecond*speeds.vyMetersPerSecond;
    }

    @Override
    public void initialize() {
        startTime = Timer.getFPGATimestamp();
    }

    @Override
    public void execute() {
        TrapezoidProfile.State calculatedSpeedState = speedProfile.calculate(
            Timer.getFPGATimestamp()-startTime,initialState,targetState);
        double targetVel = calculatedSpeedState.velocity+distController.calculate(getDistance(),calculatedSpeedState.position);
        
        Translation2d delta = targetPose.getTranslation().minus(poseSupplier.get().getTranslation());
        Translation2d setVel = delta.times(targetVel/delta.getNorm());
        Logger.recordOutput("Drivetrain/GoToPoint/PIDMagnitude",distController.calculate(getDistance(),calculatedSpeedState.position));
        Logger.recordOutput("Drivetrain/GoToPoint/FeedforwardMagnitude",calculatedSpeedState.velocity);
        Logger.recordOutput("Drivetrain/GoToPoint/TargetVelocity",setVel);

        Drivetrain.getInstance().setSwerveStates(setVel.getX(), setVel.getY(), 0, true);
    }

    @Override
    public void end(boolean interrupted) {
    }

    @Override
    public boolean isFinished() {
        return getSpeed() < VEL_TOLERANCE && getDistance() < DIST_TOLERANCE;
    }
}
