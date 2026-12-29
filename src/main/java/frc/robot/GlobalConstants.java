package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

public class GlobalConstants {
    public static enum RobotMode{
        REAL,
        SIM,
        REPLAY
    }
    public static final RobotMode currentMode = RobotMode.SIM;

    // MAKE SURE THIS IS OFF WHEN NOT DOING PID TUNING!!!
    public static final boolean PIDTuningEnabled = true;

    public static enum StartingPosition{
        CENTER(new Pose2d(2,2,Rotation2d.kZero));
        public final Pose2d startingPose;
        private StartingPosition(Pose2d start){
            startingPose = start;
        }
    }

    public static final StartingPosition startPosition = StartingPosition.CENTER;
}
