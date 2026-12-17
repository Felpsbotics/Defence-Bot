package frc.robot.subsystems.Drive;

import org.littletonrobotics.junction.AutoLog;

import edu.wpi.first.math.geometry.Rotation2d;

public interface ModuleIO {
    
    @AutoLog
    public static class ModuleIOInputs{

        // Drive motor
        public boolean driveConnected;
        public double drivePositionMeters;
        public double driveVelocityMetersPerSec;
        public double driveAppliedVolts;
        public double driveCurrentAmps;
        public double driveTempCelsius;

        // Steer motor
        public boolean steerConnected;
        public double steerAppliedVolts;
        public double steerCurrentAmps;
        public double steerTempCelsius;

        // CANcoder
        public boolean encoderConnected;
        public Rotation2d steerAbsolutePosition = new Rotation2d();
    }

    public default void updateInputs(ModuleIOInputs inputs){}

    public default void setDriveVoltage(double volts){}

    public default void setSteerVoltage(double volts){}

    public default void stop() {};
}
