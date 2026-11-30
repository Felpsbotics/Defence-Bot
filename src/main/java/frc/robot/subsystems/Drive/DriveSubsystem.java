package frc.robot.subsystems.Drive;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.hardware.Pigeon2;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class DriveSubsystem extends SubsystemBase{

  private final SwerveModule frontLeft = new SwerveModule(DriveConstants.FL_DRIVE_ID, DriveConstants.FL_STEER_ID, DriveConstants.FL_ENCODER_ID);
  private final SwerveModule frontRight = new SwerveModule(DriveConstants.FR_DRIVE_ID, DriveConstants.FR_STEER_ID, DriveConstants.FR_ENCODER_ID);
  private final SwerveModule backLeft = new SwerveModule(DriveConstants.BL_DRIVE_ID, DriveConstants.BL_STEER_ID, DriveConstants.BL_ENCODER_ID);
  private final SwerveModule backRight = new SwerveModule(DriveConstants.BR_DRIVE_ID, DriveConstants.BR_STEER_ID, DriveConstants.BR_ENCODER_ID);
  private final SwerveModule [] modules = {frontLeft, frontRight, backLeft, backRight};
  private final Pigeon2 gyro = new Pigeon2(DriveConstants.PIGEON2_ID, "rio");

  private boolean characterizationActive;
  private boolean characterizationFault;
  private boolean characterizationAligned;
  private final Timer alignmentTimer = new Timer();

  // Initial tests: 0.5 V/s ramp, 3 V step, at most 4 seconds of test motion.
  private final SysIdRoutine sysId = new SysIdRoutine(
      new SysIdRoutine.Config(Volts.of(0.5).per(Seconds), Volts.of(3), Seconds.of(4)),
      new SysIdRoutine.Mechanism(
          voltage -> applyCharacterizationVoltage(voltage.in(Volts)),
          this::logCharacterization, this, "swerve-drive"));
  
  //TODO: delete these after finish tuning PID
  private final NetworkTableEntry driveP = NetworkTableInstance.getDefault().getTable("Tuning").getEntry("driveP");
  private final NetworkTableEntry driveI = NetworkTableInstance.getDefault().getTable("Tuning").getEntry("driveI");
  private final NetworkTableEntry driveD = NetworkTableInstance.getDefault().getTable("Tuning").getEntry("driveD");
  private final NetworkTableEntry steerP = NetworkTableInstance.getDefault().getTable("Tuning").getEntry("steerP");
  private final NetworkTableEntry steerI = NetworkTableInstance.getDefault().getTable("Tuning").getEntry("steerI");
  private final NetworkTableEntry steerD = NetworkTableInstance.getDefault().getTable("Tuning").getEntry("steerD");

  private final NetworkTableEntry maxMetersPerSec = NetworkTableInstance.getDefault().getTable("Speeds").getEntry("maxMetersPerSec");
  private final NetworkTableEntry maxRadPerSec = NetworkTableInstance.getDefault().getTable("Speeds").getEntry("maxRadPerSec");

  public DriveSubsystem() {
    driveP.setDefaultDouble(SwerveModule.DRIVE_KP);
    driveI.setDefaultDouble(SwerveModule.DRIVE_KI);
    driveD.setDefaultDouble(SwerveModule.DRIVE_KD);

    steerP.setDefaultDouble(SwerveModule.STEER_KP);
    steerI.setDefaultDouble(SwerveModule.STEER_KI);
    steerD.setDefaultDouble(SwerveModule.STEER_KD);

    maxMetersPerSec.setDefaultDouble(
        DriveConstants.MAX_SPEED_METERS_PER_SECOND);
    maxRadPerSec.setDefaultDouble(
        DriveConstants.MAX_TURN_RAD_PER_SECOND);
}

  @Override
  public void periodic() {
    //update max mps and rps
    DriveConstants.MAX_SPEED_METERS_PER_SECOND = maxMetersPerSec.getDouble(4);
    DriveConstants.MAX_TURN_RAD_PER_SECOND = maxRadPerSec.getDouble(7);

    //update PID periodically for tuning
    if (!characterizationActive) {
    for (SwerveModule module : modules){
      module.applyDrivePID(driveP.getDouble(SwerveModule.DRIVE_KP), driveI.getDouble(SwerveModule.DRIVE_KI), driveD.getDouble(SwerveModule.DRIVE_KD));
      module.applySteerPID(steerP.getDouble(SwerveModule.STEER_KP), steerI.getDouble(SwerveModule.STEER_KI), steerD.getDouble(SwerveModule.STEER_KD));
    }
    }

      //get yaw angle from gyro (as a status signal)
      var yawSignal = gyro.getYaw();

      SmartDashboard.putBoolean("Drive/GyroConnected", yawSignal.getStatus().isOK());

      if (yawSignal.getStatus().isOK()){
        SmartDashboard.putNumber("Drive/YawAngleDegs", yawSignal.getValueAsDouble());
      }
  }

  public void drive(double forwardMetersPerSecond, double leftMetersPerSecond, double turnRadPerSecond){

    var yawSignal = gyro.getYaw();
    Rotation2d heading = Rotation2d.fromDegrees(yawSignal.getValueAsDouble());

    //chassis speeds stores four values: fwd, left, turning and heading
    ChassisSpeeds robotSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(forwardMetersPerSecond, leftMetersPerSecond, turnRadPerSecond, heading);

    //Calculates target speed for each module with applied speed
    SwerveModuleState [] targets = DriveConstants.kinematics.toSwerveModuleStates(robotSpeeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(targets, DriveConstants.MAX_SPEED_METERS_PER_SECOND);

    frontLeft.setDesiredState(targets[0]);
    frontRight.setDesiredState(targets[1]);
    backLeft.setDesiredState(targets[2]);
    backRight.setDesiredState(targets[3]);

    //send calculated target speed of each module to dashboard
    for (int i = 0; i < targets.length; i ++){
      String key = "Drive/" + DriveConstants.moduleNames[i];
      SmartDashboard.putNumber(key + "/TargetSpeedMps", targets[i].speedMetersPerSecond);
      SmartDashboard.putNumber(key + "/TargetAngleDegrees", targets[i].angle.getDegrees());
      SmartDashboard.putNumber(key + "/CurrentDriveSpeedMps", modules[i].getDriveVelocityMetersPerSecond());
      SmartDashboard.putNumber(key + "/CurrentDriveVoltage", modules[i].getCurrentDriveVoltage());
      SmartDashboard.putNumber(key + "/CurrentSteerVoltage", modules[i].getCurrentSteerVoltage());
    }
  }

  public void resetGyro(){
    gyro.setYaw(0.0);
  }

  private void setCharacterizationStatus(String status) {
    SmartDashboard.putString("Drive/SysIdStatus", status);
  }

  private void failCharacterization(String reason) {
    characterizationFault = true;
    stop();
    setCharacterizationStatus(reason);
  }

  private void alignForCharacterization() {
    for (SwerveModule module : modules) {
      if (!module.characterizationSensorsHealthy()) {
        failCharacterization("Aborted: invalid sensor signal");
        return;
      }
    }
    boolean allAligned = true;
    for (SwerveModule module : modules) {
      // Evaluate every module, even if an earlier module is not ready.
      if (!module.runCharacterization(0.0)) {
        allAligned = false;
      }
    }
    if (!allAligned) {
      alignmentTimer.stop();
      alignmentTimer.reset();
    } else {
      alignmentTimer.start();
    }
    characterizationAligned = allAligned && alignmentTimer.hasElapsed(0.25);
  }

  private void applyCharacterizationVoltage(double volts) {
    if (characterizationFault) {
      stop();
      return;
    }
    for (int i = 0; i < modules.length; i++) {
      SwerveModule module = modules[i];
      String sensorFault = module.characterizationSensorFault();
      if (!sensorFault.isEmpty()) {
        failCharacterization("Aborted: " + DriveConstants.moduleNames[i] + " " + sensorFault);
        return;
      }
      double errorDegrees = module.getAngle().minus(new Rotation2d()).getDegrees();
      SmartDashboard.putNumber("Drive/SysId/" + DriveConstants.moduleNames[i] + "/AngleErrorDeg", errorDegrees);
      if (Math.abs(errorDegrees) > SwerveModule.CHARACTERIZATION_ALIGNMENT_TOLERANCE_DEGREES) {
        failCharacterization(String.format("Aborted: %s angle error %.2f deg (limit %.1f)",
            DriveConstants.moduleNames[i], errorDegrees,
            SwerveModule.CHARACTERIZATION_ALIGNMENT_TOLERANCE_DEGREES));
        return;
      }
    }
    for (int i = 0; i < modules.length; i++) {
      SwerveModule module = modules[i];
      if (!module.runCharacterization(volts)) {
        String sensorFault = module.characterizationSensorFault();
        failCharacterization("Aborted: " + DriveConstants.moduleNames[i] + " "
            + (sensorFault.isEmpty()
                ? String.format("alignment changed during output; angle error %.2f deg",
                    module.getAngle().minus(new Rotation2d()).getDegrees())
                : sensorFault));
        return;
      }
    }
  }

  private void logCharacterization(SysIdRoutineLog log) {
    if (characterizationFault) {
      return;
    }
    for (int i = 0; i < modules.length; i++) {
      SwerveModule module = modules[i];
      if (!module.characterizationSensorsHealthy()) {
        failCharacterization("Aborted: invalid log measurement");
        return;
      }
      log.motor(DriveConstants.moduleNames[i])
          .voltage(Volts.of(module.getCurrentDriveVoltage()))
          .linearPosition(Meters.of(module.getDrivePositionMeters()))
          .linearVelocity(MetersPerSecond.of(module.getDriveVelocityMetersPerSecond()));
    }
  }

  private Command prepareCharacterization(Command test) {
    return runOnce(() -> {
      stop();
      characterizationActive = true;
      characterizationFault = false;
      characterizationAligned = false;
      alignmentTimer.stop();
      alignmentTimer.reset();
      setCharacterizationStatus("Aligning");
    }).andThen(
        run(this::alignForCharacterization)
            .until(() -> characterizationAligned || characterizationFault)
            .withTimeout(3.0),
        Commands.either(
            runOnce(() -> setCharacterizationStatus("Running"))
                .andThen(test.until(() -> characterizationFault)),
            runOnce(() -> {
              if (!characterizationFault) {
                failCharacterization("Aborted: alignment timeout");
              }
            }),
            () -> characterizationAligned && !characterizationFault),
        runOnce(() -> {
          stop();
          if (!characterizationFault) {
            setCharacterizationStatus("Complete: release buttons");
          }
        }),
        // Retain the drivetrain until the held buttons are released.
        run(this::stop))
        .finallyDo(interrupted -> {
          stop();
          alignmentTimer.stop();
          characterizationActive = false;
          if (!characterizationFault) {
            setCharacterizationStatus("Stopped");
          }
        });
  }

  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return prepareCharacterization(sysId.quasistatic(direction));
  }

  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return prepareCharacterization(sysId.dynamic(direction));
  }

  public void stop(){
    frontLeft.stop();
    frontRight.stop();
    backLeft.stop();
    backRight.stop();
  }
}
