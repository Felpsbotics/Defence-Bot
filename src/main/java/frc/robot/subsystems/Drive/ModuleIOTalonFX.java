package frc.robot.subsystems.Drive;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.geometry.Rotation2d;  

public class ModuleIOTalonFX implements ModuleIO{

        private final TalonFX driveMotor;
        private final TalonFX steerMotor;
        private final CANcoder encoder;

        public ModuleIOTalonFX(DriveConstants.ModuleConfig config){

            driveMotor = new TalonFX(config.driveID(), CANBus.roboRIO());
            steerMotor = new TalonFX(config.steerID(), CANBus.roboRIO());
            encoder = new CANcoder(config.encoderID(), CANBus.roboRIO());
        }

        @Override
        public void updateInputs(ModuleIOInputs inputs) {

            var driveRotorPosition = driveMotor.getRotorPosition();
            var driveRotorVelocity = driveMotor.getVelocity();
            var steerPosition = encoder.getAbsolutePosition();

            //drive inputs
            inputs.driveConnected = driveRotorPosition.getStatus().isOK();
            inputs.drivePositionMeters = driveRotorPosition.getValueAsDouble() * DriveConstants.METER_PER_ROTOR_ROTATION;
            inputs.driveVelocityMetersPerSec = driveRotorVelocity.getValueAsDouble() * DriveConstants.METER_PER_ROTOR_ROTATION;
            inputs.driveAppliedVolts = driveMotor.getMotorVoltage().getValueAsDouble();
            inputs.driveCurrentAmps = driveMotor.getStatorCurrent().getValueAsDouble();
            inputs.driveTempCelsius = driveMotor.getDeviceTemp().getValueAsDouble();
            
            //steer motor
            inputs.steerConnected = steerMotor.isConnected();
            inputs.steerAppliedVolts = steerMotor.getMotorVoltage().getValueAsDouble();
            inputs.steerCurrentAmps = steerMotor.getStatorCurrent().getValueAsDouble();
            inputs.steerTempCelsius = steerMotor.getDeviceTemp().getValueAsDouble();

            //CANcoder
            inputs.encoderConnected = steerPosition.getStatus().isOK();
            inputs.steerAbsolutePosition = Rotation2d.fromRotations(steerPosition.getValueAsDouble());
        
        }

        @Override
        public void setDriveVoltage(double volts){
            driveMotor.setVoltage(volts);
        }

        @Override
        public void setSteerVoltage(double volts){
            steerMotor.setVoltage(volts);
        }

        @Override
        public void stop(){
            driveMotor.stopMotor();
            steerMotor.stopMotor();
        }

}
