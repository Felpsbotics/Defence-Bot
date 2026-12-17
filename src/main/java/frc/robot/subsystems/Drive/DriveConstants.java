package frc.robot.subsystems.Drive;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;

public class DriveConstants {
    public record ModuleConfig(
      String name,
      int driveID,
      int steerID,
      int encoderID,
      double drivekp,
      double driveki,
      double drivekd,
      double steerkp,
      double steerki,
      double steerkd,
      double ks,
      double kv
    ) {
    }

    public static final ModuleConfig[] MODULES = {
    new ModuleConfig("FrontLeft",  0, 1, 2, 0.3, 0, 0.01, 0.3, 0, 0.005,0.17052, 2.0505),
    new ModuleConfig("FrontRight", 3, 4, 5, 0.3, 0, 0.01, 0.3, 0, 0.005,0.1386,  2.0671),
    new ModuleConfig("BackLeft",   6, 7, 8, 0.3, 0, 0.01, 0.3, 0, 0.005,0.11046, 2.1478),
    new ModuleConfig("BackRight", 9,10,11, 0.3, 0, 0.01, 0.3, 0, 0.005,0.11046, 2.1478)
};
    
    public static final int PIGEON2_ID = 12;

    public static final double WHEELBASE_METERS = 0.65;
    public static final double TRACKWIDTH_METERS = 0.47;

    public static double MAX_SPEED_METERS_PER_SECOND = 4;
    public static double MAX_TURN_RAD_PER_SECOND = 7;

    public static final double DRIVE_GEAR_RATIO = 6.75;
    public static final double WHEEL_DIAMETER_METERS = 0.1016;
    public static final double METER_PER_ROTOR_ROTATION = Math.PI * WHEEL_DIAMETER_METERS / DRIVE_GEAR_RATIO;

    
    public static final double MAX_DRIVE_VOLTS = 12;
    public static final double MAX_STEER_VOLTS = 7;

    //module positions relative to the center
    public static final SwerveDriveKinematics kinematics =
      new SwerveDriveKinematics(
            //FL
          new Translation2d(
              WHEELBASE_METERS / 2, TRACKWIDTH_METERS / 2),
            //FR
          new Translation2d(
              WHEELBASE_METERS / 2, -TRACKWIDTH_METERS / 2),
            //BL
          new Translation2d(
              -WHEELBASE_METERS / 2, TRACKWIDTH_METERS / 2),
            //BR
          new Translation2d(
              -WHEELBASE_METERS / 2, -TRACKWIDTH_METERS / 2));

  public static final String[] MODULE_NAMES = {
    "FrontLeft", "FrontRight", "BackLeft", "BackRight"
  };
}
