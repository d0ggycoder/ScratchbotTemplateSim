// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.seasonspecific.evergreen.ArenaEvergreen;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Components.ComponentHandler;
import frc.robot.PremadeDrivetrains.SwerveDrivetrain.Drivetrain;
import frc.robot.PremadeDrivetrains.SwerveDrivetrain.DrivetrainConstants;
import frc.robot.PremadeDrivetrains.SwerveDrivetrain.DriveVelocity;
import frc.robot.Scratchbot.Scratchbot;

public class Robot extends LoggedRobot {
    public static Robot instance;
    public static XboxController controller = new XboxController(0);
    private Command autoCommand;

    @Override
    public void robotInit(){ 
        //initialize the instance variable
        instance = this;

        Logger.recordMetadata("ProjectName", "ScratchBot");
        Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
        Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
        Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
        Logger.recordMetadata("GitLastCommitTime", BuildConstants.GIT_DATE);

        switch(GlobalConstants.currentMode){
            case REAL:
                Logger.addDataReceiver(new NT4Publisher());
                break;
            case SIM:
                Logger.addDataReceiver(new NT4Publisher());
                break;
            case REPLAY:
                setUseTiming(false); // Run as fast as possible
                String logPath = LogFileUtil.findReplayLog(); // Pull the replay log from AdvantageScope (or prompt the user)
                Logger.setReplaySource(new WPILOGReader(logPath)); // Read replay log
                Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim"))); // Save outputs to a new log
        }
        
        Logger.start();

        ComponentHandler.initialize();
        Drivetrain.getInstance().setDefaultCommand(new DriveVelocity(
            ()->-controller.getLeftY()*DrivetrainConstants.defaultDriveSpeed,
            ()->-controller.getLeftX()*DrivetrainConstants.defaultDriveSpeed,
            ()->-controller.getRawAxis(2)*DrivetrainConstants.defaultTurnSpeed // normal getRightX isn't working for some reason
        ));
    }

    @Override
    public void robotPeriodic() {
        ComponentHandler.periodic();
        CommandScheduler.getInstance().run();
    }
    @Override
    public void teleopInit() {
        /*TODO: set your team's teleop command as the default command for 
        the subsystem if you want rookies to be able to reposition the robot*/
    }

    @Override
    public void teleopPeriodic() {}

    @Override
    public void teleopExit() {}

    @Override
    public void autonomousInit() {
        // autoCommand = new DriveVelocity(()->5.0, ()->0.0, ()->0.0, false);
        if(autoCommand != null){
            CommandScheduler.getInstance().schedule(autoCommand);
        }
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void autonomousExit() {
        if(autoCommand!=null && CommandScheduler.getInstance().isScheduled(autoCommand)){
            CommandScheduler.getInstance().cancel(autoCommand);
        }
    }
    @Override
    public void testInit() {
    //Run Lab
    Scratchbot.initializeLab();
    }

    @Override
    public void testPeriodic() {
    }

    @Override
    public void testExit() {
    }

    @Override
    public void simulationInit() {
        SimulatedArena.overrideInstance(new ArenaEvergreen(false));
        Drivetrain.getInstance().setupSimulation();
    }

    @Override
    public void simulationPeriodic() {
        SimulatedArena.getInstance().simulationPeriodic();
    }
}
