package first.robot.subsystems.rollers;

import java.util.function.BooleanSupplier;

import org.littletonrobotics.junction.Logger;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

import first.minolib.energy.EnergyMonitor;
import first.robot.Robot;
import first.robot.subsystems.rollers.RollerSystemIO.RollerSystemIOControlState;
import first.robot.subsystems.rollers.RollerSystemIO.RollerSystemIOOutputs;

public class RollerSystem {
    private final String name;
    private final String inputsName;
    private final RollerSystemIO io;
    private final RollerSystemIOInputsAutoLogged inputs = new RollerSystemIOInputsAutoLogged();
    private final RollerSystemIOOutputs outputs = new RollerSystemIOOutputs();

    private final Debouncer motorConnectedDebouncer;
    private final Debouncer followerMotorConnectedDebouncer;

    private final Alert disconnected;
    private final Alert followerDisconnected;
    private final Alert temperatureFault;

    private BooleanSupplier coastOverride = () -> false;

    public RollerSystem(String name, String inputsName, RollerSystemIO io, double kP, double kD) {
        this.io = io;
        this.name = name;
        this.inputsName = inputsName;

        motorConnectedDebouncer = new Debouncer(0.5, DebounceType.FALLING);
        followerMotorConnectedDebouncer = new Debouncer(0.5, DebounceType.FALLING);

        disconnected = new Alert(name + " primary motor is disconnected!", Level.HIGH);
        followerDisconnected = new Alert(name + " follower motor is disconnected!", Level.HIGH);
        temperatureFault = new Alert(name + " motor/s are too hot", Level.MEDIUM);

        outputs.kP = kP;
        outputs.kD = kD;
    }

    public RollerSystem(String name, String inputsName, RollerSystemIO io) {
        this.io = io;
        this.name = name;
        this.inputsName = inputsName;

        motorConnectedDebouncer = new Debouncer(0.5, DebounceType.FALLING);
        followerMotorConnectedDebouncer = new Debouncer(0.5, DebounceType.FALLING);

        disconnected = new Alert(name + " primary motor is disconnected!", Level.HIGH);
        followerDisconnected = new Alert(name + " follower motor is disconnected!", Level.HIGH);
        temperatureFault = new Alert(name + " motor/s are too hot", Level.MEDIUM);
    }

    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs(inputsName, inputs);

        disconnected.set(!motorConnectedDebouncer.calculate(inputs.isMotorConnected));
        followerDisconnected.set(!followerMotorConnectedDebouncer.calculate(inputs.isFollowerConnected));
        temperatureFault.set(inputs.isTemperatureFaulted);

        if (inputs.hasFollower) {
            EnergyMonitor.getInstance().reportCurrentUsage(
                name,
                inputs.isMotorConnected ? inputs.supplyCurrent : 0.0,
                inputs.isFollowerConnected ? inputs.followerSupplyCurrent : 0.0
            );
        } else {
            EnergyMonitor.getInstance().reportCurrentUsage(
                name,
                inputs.isMotorConnected ? inputs.supplyCurrent : 0.0
            );
        }

        if (Robot.isDisabled()) {
            outputs.state = RollerSystemIOControlState.BRAKE;

            if (coastOverride.getAsBoolean()) {
                outputs.state = RollerSystemIOControlState.COAST;
            }
        }
    }

    public void periodicAfterScheduler() {
        io.applyOutputs(outputs);
    }

    public void runVoltage(double volts) {
        outputs.state = RollerSystemIOControlState.MOVE_VOLTAGE;
        outputs.voltage = volts;
    }

    public void runVelocity(double setpoint) {
        outputs.state = RollerSystemIOControlState.MOVE_VELOCITY;
        outputs.velocity = setpoint;
    }

    public void setPID(double kP, double kD) {
        outputs.kP = kP;
        outputs.kD = kD;
    }

    public void setFeedforward(double kS, double kV, double kA) {
        outputs.kS = kS;
        outputs.kV = kV;
        outputs.kA = kA;
    }

    public double getVelocity() {
        return inputs.velocity;
    }

    public void stop() {
        io.stop();
    }
}
