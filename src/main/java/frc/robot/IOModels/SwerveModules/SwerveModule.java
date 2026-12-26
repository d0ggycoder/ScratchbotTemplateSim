package frc.robot.IOModels.SwerveModules;

import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;

public interface SwerveModule {
    public void setSwerveState(SwerveModuleState state);
    public void update();
    
    public SwerveModulePosition getSwerveModulePosition();
    public SwerveModuleState getSwerveModuleState();
}
