package frc.robot.subsystems.Drive;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class DriveSubsystem extends SubsystemBase{

  private final GyroIO gyroIO;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();

  private SwerveModule[] modules = new SwerveModule[DriveConstants.MODULES.length];


  public DriveSubsystem(GyroIO gyroIO, ModuleIO[] moduleIOs) {
    this.gyroIO = gyroIO;

    for(int i = 0; i < modules.length; i++){
      modules[i] = new SwerveModule(moduleIOs[i], DriveConstants.MODULES[i]);
    }
}

  @Override
  public void periodic() {

      //get and log yaw from inputs
      gyroIO.updateInputs(gyroInputs);
      Logger.processInputs("Drive/Gyro", gyroInputs);
      
      SwerveModuleState[] measured =
        new SwerveModuleState[modules.length];

      for (int i = 0; i < modules.length; i++) {

        modules[i].updateInputs();
        measured[i] = new SwerveModuleState(
            modules[i].getDriveVelocityMetersPerSecond(),
            modules[i].getSteerAngle()
        );
    }

    Logger.recordOutput("Drive/MeasuredStates", measured);
  }

  public void drive(double forwardMetersPerSecond, double leftMetersPerSecond, double turnRadPerSecond){

    Rotation2d heading = gyroInputs.yawPosition;

    //chassis speeds stores four values: fwd, left, turning and heading
    ChassisSpeeds robotSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(forwardMetersPerSecond, leftMetersPerSecond, turnRadPerSecond, heading);

    //Calculates target speed for each module with applied speed
    SwerveModuleState [] targets = DriveConstants.kinematics.toSwerveModuleStates(robotSpeeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(targets, DriveConstants.MAX_SPEED_METERS_PER_SECOND);

    //Testing advkit logging
    Logger.recordOutput("Drive/RequestedChassisSpeeds", robotSpeeds);
    Logger.recordOutput("Drive/ModuleSetpoints", targets);

    for(int i = 0; i < modules.length; i++){
      modules[i].setDesiredState(targets[i]);
    }

    //send calculated target speed of each module to dashboard
    for (int i = 0; i < targets.length; i ++){
      String key = "Drive/" + DriveConstants.MODULE_NAMES[i];
      SmartDashboard.putNumber(key + "/TargetSpeedMps", targets[i].speedMetersPerSecond);
      SmartDashboard.putNumber(key + "/TargetAngleDegrees", targets[i].angle.getDegrees());
      SmartDashboard.putNumber(key + "/CurrentDriveSpeedMps", modules[i].getDriveVelocityMetersPerSecond());
      SmartDashboard.putNumber(key + "/CurrentDriveVoltage", modules[i].getCurrentDriveVoltage());
      SmartDashboard.putNumber(key + "/CurrentSteerVoltage", modules[i].getCurrentSteerVoltage());
    }
  }

  public void resetGyro(){
    gyroIO.resetGyro();
  }

  public void stop(){
    for(SwerveModule module : modules){
      module.stop();
    }
  }
}
