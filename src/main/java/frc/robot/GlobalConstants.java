package frc.robot;

public class GlobalConstants {
    public static enum RobotMode{
        REAL,
        SIM,
        REPLAY
    }
    public static final RobotMode currentMode = RobotMode.SIM;

    // MAKE SURE THIS IS OFF WHEN NOT DOING PID TUNING!!!
    public static final boolean PIDTuningEnabled = true;
}
