package frc.robot.subsystems.Drive;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.geometry.Rotation2d;

public class GyroIOPigeon2 implements GyroIO {
    private final Pigeon2 gyro = new Pigeon2(DriveConstants.PIGEON2_ID, CANBus.roboRIO());

    @Override
    public void updateInputs(GyroIOInputs inputs){

        var yaw = gyro.getYaw();

        inputs.connected = yaw.getStatus().isOK();

        inputs.yawPosition = new Rotation2d(yaw.getValue());
    } 

    @Override
    public void resetGyro(){
        gyro.setYaw(0.0);
    }
}
