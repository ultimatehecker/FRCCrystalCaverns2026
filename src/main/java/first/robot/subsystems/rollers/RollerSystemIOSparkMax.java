package first.robot.subsystems.rollers;

import org.wpilib.hardware.bus.CANPort;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLite;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.Faults;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.util.Signal;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkLiteConfig;
import com.revrobotics.spark.config.SparkMaxConfig;

import first.minolib.hardware.MinoCANDevice;
import first.minolib.rev.SparkBaseController;

import static first.minolib.rev.SparkUtility.tryUntilOk;

public class RollerSystemIOSparkMax implements RollerSystemIO {
    private SparkBase motor;
    private SparkBase followerMotor = null;
    private SparkBaseConfig configuration;

    private final Signal<Double> position;
    private final Signal<Double> velocity;
    private final Signal<Double> appliedOutput;
    private final Signal<Double> busVoltage;
    private final Signal<Double> supplyCurrent;
    private final Signal<Double> temperature;
    private final Signal<Faults> faults;

    private final Signal<Double> followerSupplyCurrent;
    private final Signal<Double> followerTemperature;
    private final Signal<Faults> followerFaults;

    private double previousKP = 0.0;
    private double previousKD = 0.0;
    private double previousKS = 0.0;
    private double previousKV = 0.0;
    private double previousKA = 0.0;

    private boolean brakeModeEnabled = true;

    public RollerSystemIOSparkMax(MinoCANDevice leader, MinoCANDevice follower, SparkBaseController type, boolean inverted, boolean followerAligned, double reduction, int currentLimit) {
        switch (type) {
            case SPARK_MAX:
                motor = new SparkMax(CANPort.CAN_S0, leader.getDeviceID(), MotorType.kBrushless);
                configuration = new SparkMaxConfig();

                if (follower != null) {
                    followerMotor = new SparkMax(CANPort.CAN_S0, follower.getDeviceID(), MotorType.kBrushless); 
                }

                break;
            case SPARK_FLEX:
                motor = new SparkFlex(CANPort.CAN_S0, leader.getDeviceID(), MotorType.kBrushless);
                configuration = new SparkFlexConfig();

                if (follower != null) {
                    followerMotor = new SparkFlex(CANPort.CAN_S0, follower.getDeviceID(), MotorType.kBrushless); 
                }

                break;
            case SPARK_LITE:
                motor = new SparkLite(CANPort.CAN_S0, leader.getDeviceID(), MotorType.kBrushless);
                configuration = new SparkLiteConfig();

                if (follower != null) {
                    followerMotor = new SparkLite(CANPort.CAN_S0, follower.getDeviceID(), MotorType.kBrushless); 
                }

                break;
        }

        configuration
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit(currentLimit)
            .voltageCompensation(12.0);

        configuration.encoder
            .quadratureMeasurementPeriod(10)
            .quadratureAverageDepth(2);

        configuration.signals
            .primaryEncoderPositionAlwaysOn(true)
            .primaryEncoderPositionPeriodMs(20)
            .primaryEncoderVelocityAlwaysOn(true)
            .primaryEncoderVelocityPeriodMs(20)
            .appliedOutputPeriodMs(20)
            .busVoltagePeriodMs(20)
            .outputCurrentPeriodMs(20);

        position = motor.getEncoder().getPosition();
        velocity = motor.getEncoder().getVelocity();
        appliedOutput = motor.getAppliedOutput();
        busVoltage = motor.getBusVoltage();
        supplyCurrent = motor.getOutputCurrent();
        temperature = motor.getMotorTemperature();
        faults = motor.getStickyFaults();

        tryUntilOk(motor, 5, () -> motor.configure(configuration, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
        tryUntilOk(motor, 5, () -> motor.getEncoder().setPosition(0.0));

        if (followerMotor != null) {
            configuration.follow(motor, !followerAligned);

            followerSupplyCurrent = followerMotor.getOutputCurrent();
            followerTemperature = followerMotor.getMotorTemperature();
            followerFaults = followerMotor.getStickyFaults();

            tryUntilOk(followerMotor, 5, () -> motor.configure(configuration, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
        } else {
            followerSupplyCurrent = null;
            followerTemperature = null;
            followerFaults = null;
        }
    }

    @Override 
    public void updateInputs(RollerSystemIOInputs inputs) {
        inputs.isMotorConnected = faults.getError().equals(REVLibError.kOk);
        inputs.position = position.get(inputs.position).doubleValue();
        inputs.velocity = velocity.get(inputs.velocity).doubleValue();
        inputs.acceleration = 0.0;
        inputs.appliedVoltage = appliedOutput.isValid() && busVoltage.isValid() ? appliedOutput.get() * busVoltage.get() : inputs.appliedVoltage;
        inputs.supplyCurrent = supplyCurrent.get(inputs.supplyCurrent).doubleValue();
        inputs.torqueCurrent = 0.0;
        inputs.temperature = temperature.get(inputs.temperature).doubleValue();
        inputs.isTemperatureFaulted = faults.get().temperature;

        if (followerMotor != null) {
            inputs.hasFollower = true;
            inputs.isTemperatureFaulted |= followerFaults.get().temperature;
            inputs.isFollowerConnected = followerFaults.getError().equals(REVLibError.kOk);
            inputs.followerSupplyCurrent = followerSupplyCurrent.get(inputs.followerSupplyCurrent).doubleValue();
            inputs.followerTemperature = followerTemperature.get(inputs.followerTemperature).doubleValue();
        }
    }

    @Override 
    public void applyOutputs(RollerSystemIOOutputs outputs) {
        if (previousKP != outputs.kP || previousKD != outputs.kD || previousKS != outputs.kS || previousKV != outputs.kV || previousKA != outputs.kA) {
            configuration.closedLoop
                .p(outputs.kP)
                .d(outputs.kD)
                .feedForward
                    .kS(outputs.kS)
                    .kV(outputs.kV)
                    .kA(outputs.kA);

            tryUntilOk(motor, 5, () -> motor.configure(configuration, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
        }

        switch (outputs.state) {
            case BRAKE:
                if (!brakeModeEnabled) {
                    tryUntilOk(
                        motor,
                        5,
                        () -> 
                        motor.configure(
                            configuration.idleMode(IdleMode.kBrake),
                            ResetMode.kNoResetSafeParameters,
                            PersistMode.kNoPersistParameters
                        )
                    );

                    brakeModeEnabled = true;
                }

                break;
            case COAST:
                if (brakeModeEnabled) {
                    tryUntilOk(
                        motor,
                        5,
                        () -> 
                        motor.configure(
                            configuration.idleMode(IdleMode.kCoast),
                            ResetMode.kNoResetSafeParameters,
                            PersistMode.kNoPersistParameters
                        )
                    );

                    brakeModeEnabled = false;
                }

                break;
            case MOVE_VOLTAGE:
                motor.setVoltage(outputs.voltage);
                break;
            case MOVE_VELOCITY:
                motor.getClosedLoopController().setSetpoint(outputs.velocity, ControlType.kVelocity, ClosedLoopSlot.kSlot0);
                break;
        }
    }

    public void stop() {
        motor.stopMotor();
    }
}