package frc.robot;

public class GlobalConstants {
    public static enum RobotMode{
        REAL,
        SIM,
        REPLAY
    }
    public static final RobotMode currentMode = RobotMode.SIM;
}
