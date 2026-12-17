package frc.robot.subsystems.Drive;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;

public class SwerveModule {

    private ModuleIO io;
    private ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();

    private final SimpleMotorFeedforward driveFF;
    private final PIDController drivePID;
    private final PIDController steerPID;

    private final String name;


    public SwerveModule(ModuleIO io, DriveConstants.ModuleConfig config){

        this.io = io;

        this.name = config.name();
        driveFF = new SimpleMotorFeedforward(config.ks(), config.kv());
        drivePID = new PIDController(config.drivekp(), config.driveki(), config.drivekd());
        steerPID = new PIDController(config.steerkp(), config.steerki(), config.steerkd());
        steerPID.enableContinuousInput(-Math.PI, Math.PI);

    }

    public void updateInputs(){
        io.updateInputs(inputs);
        Logger.processInputs("Drive/" + name, inputs);
    }

    public Rotation2d getSteerAngle(){

        //convert it to WPILib Rotation2d
        return inputs.steerAbsolutePosition;
    }

    private void setDriveSpeed(double targetMetersPerSecond){

        //calculate current wheel speed in mps
        double currentSpeed = inputs.driveVelocityMetersPerSec;
        double feedforwardVolts = driveFF.calculate(targetMetersPerSecond);
        double feedbackVolts = drivePID.calculate(currentSpeed, targetMetersPerSecond);

        double driveVolts = feedforwardVolts + feedbackVolts;

        driveVolts = MathUtil.clamp(driveVolts, -DriveConstants.MAX_DRIVE_VOLTS, DriveConstants.MAX_DRIVE_VOLTS);

        io.setDriveVoltage(driveVolts);;

    }

    private void setDesiredAngle(Rotation2d targetAngle){

        //get current angle from encoder
        Rotation2d currentAngle = inputs.steerAbsolutePosition;

        //calculate PID output
        double steerVolts = steerPID.calculate(currentAngle.getRadians(), targetAngle.getRadians());

        steerVolts = MathUtil.clamp(steerVolts, -DriveConstants.MAX_STEER_VOLTS, DriveConstants.MAX_STEER_VOLTS);

        io.setSteerVoltage(steerVolts);;
    }

    public void setDesiredState(SwerveModuleState desiredState){
        //check status before applying voltage
        if(!inputs.driveConnected || !inputs.encoderConnected){
            stop();
            return;
        }

        //optimize target
        SwerveModuleState target = new SwerveModuleState(desiredState.speedMetersPerSecond, desiredState.angle);
        Rotation2d currentAngle = inputs.steerAbsolutePosition;
        target.optimize(currentAngle);
        target.cosineScale(currentAngle);


        setDriveSpeed(target.speedMetersPerSecond);
        setDesiredAngle(target.angle);
    }

    public double getDrivePositionMeters(){

        return inputs.drivePositionMeters;
    }

    public double getDriveVelocityMetersPerSecond() {

        return inputs.driveVelocityMetersPerSec;
    }

    public double getCurrentDriveVoltage(){
        return inputs.driveAppliedVolts;
    }

    public double getCurrentSteerVoltage(){
        return inputs.steerAppliedVolts;
    }

    public void stop(){
        io.stop();
        drivePID.reset();
        steerPID.reset();
    }
}
