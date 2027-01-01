package first.robot.subsystems.rollers;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.GenerateBlank;

@GenerateBlank 
public interface RollerSystemIO {
    @AutoLog 
    public class RollerSystemIOInputs {
        public boolean isMotorConnected = false;
        public double position = 0.0;
        public double velocity = 0.0;
        public double acceleration = 0.0;
        public double appliedVoltage = 0.0;
        public double supplyCurrent = 0.0;
        public double torqueCurrent = 0.0;
        public double temperature = 0.0;
        public boolean isTemperatureFaulted = false;

        public boolean hasFollower = false;
        public boolean isFollowerConnected = false;
        public double followerSupplyCurrent = 0.0;
        public double followerTemperature = 0.0;
    }

    public enum RollerSystemIOControlState {
        BRAKE,
        COAST,
        MOVE_VOLTAGE,
        MOVE_VELOCITY
    }

    public static class RollerSystemIOOutputs {
        public RollerSystemIOControlState state = RollerSystemIOControlState.BRAKE;
        
        public double voltage = 0.0; 
        public double velocity = 0.0;

        public double kP = 0.0;
        public double kD = 0.0;
        public double kS = 0.0;
        public double kV = 0.0;
        public double kA = 0.0;
    }

    public void updateInputs(RollerSystemIOInputs inputs);

    public void applyOutputs(RollerSystemIOOutputs outputs);

    public void stop();
}
