package frc.robot.subsystems.Drive;

import org.littletonrobotics.junction.AutoLog;

import edu.wpi.first.math.geometry.Rotation2d;

public interface GyroIO {
    
    @AutoLog
    public static class GyroIOInputs {
        public boolean connected;
        public Rotation2d yawPosition = new Rotation2d();
    }

    public default void updateInputs(GyroIOInputs inputs){}
    
    public default void resetGyro(){}
}
