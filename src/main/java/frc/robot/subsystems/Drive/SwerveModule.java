package frc.robot.subsystems.Drive;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class SwerveModule {
    public static final double CHARACTERIZATION_ALIGNMENT_TOLERANCE_DEGREES = 6.0;

    //TODO: measure drive motor gear ratio
    private static final double DRIVE_GEAR_RATIO = 6.75;

    //TODO: measure wheel diameter (in meters)
    private static final double WHEEL_DIAMETER_METERS = 0.1016;

    //TODO: PID tuning
    public static double DRIVE_KP = 0.5;
    public static double STEER_KP = 0.5;

    public static double DRIVE_KI = 0;
    public static double STEER_KI = 0;

    public static double DRIVE_KD = 0.01;
    public static double STEER_KD = 0.01;
    
    //TODO: voltage cap for PID tuning;
    private static final double MAX_DRIVE_VOLTS = 12;
    private static final double MAX_STEER_VOLTS = 7;

    private final PIDController drivePID = new PIDController(DRIVE_KP, DRIVE_KI, DRIVE_KD);
    private final PIDController steerPID = new PIDController(STEER_KP, STEER_KI, STEER_KD);
    

    private final TalonFX driveMotor;
    private final TalonFX steerMotor;
    private final CANcoder steerEncoder;

    public SwerveModule(int driveMotorId, int steerMotorId, int encoderId){
        driveMotor = new TalonFX(driveMotorId, "rio");
        steerMotor = new TalonFX(steerMotorId, "rio");
        steerEncoder = new CANcoder(encoderId, "rio");

        steerPID.enableContinuousInput(-Math.PI, Math.PI);

    }

    public Rotation2d getAngle(){

        //get the absolute position of encoder as double
        double rotations = steerEncoder.getAbsolutePosition().getValueAsDouble();

        //convert it to WPILib Rotation2d
        return Rotation2d.fromRotations(rotations);
    }

    private void setDriveSpeed(double targetMetersPerSecond, StatusSignal<AngularVelocity> rotorSignal){

        //calculate current wheel speed in mps
        double currentSpeed = (rotorSignal.getValueAsDouble() / DRIVE_GEAR_RATIO) * Math.PI * WHEEL_DIAMETER_METERS;

        double driveVolts = drivePID.calculate(currentSpeed, targetMetersPerSecond);

        driveVolts = MathUtil.clamp(driveVolts, -MAX_DRIVE_VOLTS, MAX_DRIVE_VOLTS);

        driveMotor.setVoltage(driveVolts);

    }

    private void setDesiredAngle(Rotation2d targetAngle, StatusSignal<Angle> angleSignal){

        //get current angle from encoder
        Rotation2d currentAngle = Rotation2d.fromRotations(angleSignal.getValueAsDouble());

        //calculate PID output
        double steerVolts = steerPID.calculate(currentAngle.getRadians(), targetAngle.getRadians());

        steerVolts = MathUtil.clamp(steerVolts, -MAX_STEER_VOLTS, MAX_STEER_VOLTS);

        steerMotor.setVoltage(steerVolts);
    }

    public void setDesiredState(SwerveModuleState desiredState){
        var rotorSignal = driveMotor.getRotorVelocity();
        var angleSignal = steerEncoder.getAbsolutePosition();

        //check status before applying voltage
        if(!rotorSignal.getStatus().isOK() || !angleSignal.getStatus().isOK()){
            stop();
            return;
        }

        //optimize target
        SwerveModuleState target = new SwerveModuleState(desiredState.speedMetersPerSecond, desiredState.angle);
        Rotation2d currentAngle = Rotation2d.fromRotations(angleSignal.getValueAsDouble());
        target.optimize(currentAngle);
        target.cosineScale(currentAngle);


        setDriveSpeed(target.speedMetersPerSecond, rotorSignal);
        setDesiredAngle(target.angle, angleSignal);
    }

    public boolean runCharacterization(double volts) {
    var angleSignal = steerEncoder.getAbsolutePosition();

    if (!angleSignal.getStatus().isOK()) {
        stop();
        return false;
    }

    Rotation2d targetAngle = new Rotation2d(); // Forward: 0 degrees
    Rotation2d currentAngle =
        Rotation2d.fromRotations(angleSignal.getValueAsDouble());

    // Steering PID stays active.
    setDesiredAngle(targetAngle, angleSignal);

    double errorRadians =
        targetAngle.minus(currentAngle).getRadians();

    if (Math.abs(errorRadians) > Math.toRadians(CHARACTERIZATION_ALIGNMENT_TOLERANCE_DEGREES)) {
        driveMotor.stopMotor();
        return false;
    }

    // Bypass drive PID for the voltage-response measurement.
    driveMotor.setVoltage(volts);
    return true;
}

    // Check all signals required by the characterization fit before applying voltage.
    public boolean characterizationSensorsHealthy() {
        return characterizationSensorFault().isEmpty();
    }

    public String characterizationSensorFault() {
        var angle = steerEncoder.getAbsolutePosition();
        var position = driveMotor.getRotorPosition();
        var velocity = driveMotor.getRotorVelocity();
        var voltage = driveMotor.getMotorVoltage();
        if (!angle.getStatus().isOK()) return "CANcoder angle: " + angle.getStatus();
        if (!position.getStatus().isOK()) return "drive position: " + position.getStatus();
        if (!velocity.getStatus().isOK()) return "drive velocity: " + velocity.getStatus();
        if (!voltage.getStatus().isOK()) return "drive voltage: " + voltage.getStatus();
        if (!Double.isFinite(angle.getValueAsDouble())) return "nonfinite CANcoder angle";
        if (!Double.isFinite(position.getValueAsDouble())) return "nonfinite drive position";
        if (!Double.isFinite(velocity.getValueAsDouble())) return "nonfinite drive velocity";
        if (!Double.isFinite(voltage.getValueAsDouble())) return "nonfinite drive voltage";
        return "";
    }

    public boolean isCharacterizationAligned() {
        return characterizationSensorsHealthy()
            && Math.abs(getAngle().minus(new Rotation2d()).getRadians())
                <= Math.toRadians(CHARACTERIZATION_ALIGNMENT_TOLERANCE_DEGREES);
    }

    public double getDrivePositionMeters(){

        double motorRotations = driveMotor.getRotorPosition().getValueAsDouble();

        double wheelRotations = motorRotations / DRIVE_GEAR_RATIO;

        return wheelRotations * Math.PI * WHEEL_DIAMETER_METERS;
    }

    public double getDriveVelocityMetersPerSecond() {
        
        double motorRotationsPerSecond = driveMotor.getRotorVelocity().getValueAsDouble();

        double wheelRotationsPerSecond = motorRotationsPerSecond / DRIVE_GEAR_RATIO;

        return wheelRotationsPerSecond * Math.PI * WHEEL_DIAMETER_METERS;
    }

    public double getCurrentDriveVoltage(){
        return driveMotor.getMotorVoltage().getValueAsDouble();
    }

    public double getCurrentSteerVoltage(){
        return steerMotor.getMotorVoltage().getValueAsDouble();
    }

    public void applyDrivePID(double kp, double ki, double kd){
        drivePID.setPID(kp, ki, kd);
    }

    public void applySteerPID(double kp, double ki, double kd){
        steerPID.setPID(kp, ki, kd);
    }

    public void stop(){
        driveMotor.stopMotor();
        steerMotor.stopMotor();
        drivePID.reset();
        steerPID.reset();
    }
}
