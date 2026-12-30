package frc.robot.Scratchbot;

import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Components.PositionComponent;
import frc.robot.PremadeDrivetrains.SwerveDrivetrain.DriveVelocity;
import frc.robot.PremadeDrivetrains.SwerveDrivetrain.Drivetrain;
import frc.robot.PremadeDrivetrains.SwerveDrivetrain.GoToPoint;

public class SBCommands implements SBCommandsInterface{
    public Command moveForwardCommand(double metersToMove){
        return new GoToPoint(PositionComponent.getInstance().getPose2d().plus(new Transform2d(new Translation2d(metersToMove,0),Rotation2d.kZero)),
                PositionComponent.getInstance()::getPose2d,
                Drivetrain.getInstance()::getChassisSpeeds);
     }
    public Command moveLeftCommand(double metersToMove){
        return new GoToPoint(PositionComponent.getInstance().getPose2d().plus(new Transform2d(new Translation2d(0,metersToMove),Rotation2d.kZero)),
                PositionComponent.getInstance()::getPose2d,
                Drivetrain.getInstance()::getChassisSpeeds);
    }
    public Command moveRightCommand(double metersToMove){
        return new GoToPoint(PositionComponent.getInstance().getPose2d().plus(new Transform2d(new Translation2d(0,-metersToMove),Rotation2d.kZero)),
                PositionComponent.getInstance()::getPose2d,
                Drivetrain.getInstance()::getChassisSpeeds);
    }
    public Command moveBackCommand(double metersToMove){
        return new GoToPoint(PositionComponent.getInstance().getPose2d().plus(new Transform2d(new Translation2d(-metersToMove,0),Rotation2d.kZero)),
                PositionComponent.getInstance()::getPose2d,
                Drivetrain.getInstance()::getChassisSpeeds);
    }
    public Command turnClockwiseCommand(double radiansToTurn){
        return new GoToPoint(PositionComponent.getInstance().getPose2d().plus(new Transform2d(Translation2d.kZero,Rotation2d.fromRadians(-radiansToTurn))),
                PositionComponent.getInstance()::getPose2d,
                Drivetrain.getInstance()::getChassisSpeeds);
    }
    public Command turnCounterClockwiseCommand(double radiansToTurn){
        return new GoToPoint(PositionComponent.getInstance().getPose2d().plus(new Transform2d(Translation2d.kZero,Rotation2d.fromRadians(-radiansToTurn))),
                PositionComponent.getInstance()::getPose2d,
                Drivetrain.getInstance()::getChassisSpeeds);
    }
    public Command joyStickControlCommand(Supplier<Double> xVelocity, Supplier<Double> yVelocity){
        return new DriveVelocity(yVelocity, xVelocity, ()->0.0);
    }
}
