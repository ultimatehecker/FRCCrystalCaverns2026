package first.robot.subsystems.rollers;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.Voltage;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import first.minolib.hardware.MinoCANDevice;
import first.minolib.hardware.MinoCANBus.CANBusLane;
import first.minolib.phoenix.PhoenixUtility;

import static first.minolib.phoenix.PhoenixUtility.tryUntilOk;

public class RollerSystemIOTalonFX implements RollerSystemIO {
    private final TalonFX motor;
    private TalonFX followerMotor = null;
    private TalonFXConfiguration configuration;

    private final StatusSignal<Angle> position;
    private final StatusSignal<AngularVelocity> velocity;
    private final StatusSignal<AngularAcceleration> acceleration;
    private final StatusSignal<Voltage> appliedVoltage;
    private final StatusSignal<Current> supplyCurrent;
    private final StatusSignal<Current> torqueCurrent;
    private final StatusSignal<Temperature> temperature;
    private final StatusSignal<Boolean> temperatureFault;

    private StatusSignal<Current> followerSupplyCurrent = null;
    private StatusSignal<Temperature> followerTemperature = null;
    private StatusSignal<Boolean> followerTemperatureFault = null;

    private final VoltageOut voltageRequest = new VoltageOut(0.0)
        .withEnableFOC(true)
        .withUpdateFreqHz(0.0);

    private final VelocityVoltage velocityRequest = new VelocityVoltage(0.0)
        .withEnableFOC(true)
        .withUpdateFreqHz(0.0);

    private final StaticBrake brakeRequest = new StaticBrake();
    private final CoastOut coastRequest = new CoastOut();

    private double previousKP = 0.0;
    private double previousKD = 0.0;
    private double previousKS = 0.0;
    private double previousKV = 0.0;
    private double previousKA = 0.0;

    public RollerSystemIOTalonFX(MinoCANDevice leader, MinoCANDevice follower, boolean inverted, boolean followerAligned, double reduction, double statorCurrentLimit, double supplyCurrentLimit) {
        motor = new TalonFX(leader.getDeviceID(), leader.getCANBus());
        configuration = new TalonFXConfiguration()
            .withMotorOutput(
                new MotorOutputConfigs()
                    .withInverted(inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive)
                    .withNeutralMode(NeutralModeValue.Brake)
            ).withCurrentLimits(
                new CurrentLimitsConfigs()
                    .withStatorCurrentLimitEnable(true)
                    .withStatorCurrentLimit(statorCurrentLimit)
                    .withSupplyCurrentLimitEnable(true)
                    .withSupplyCurrentLimit(supplyCurrentLimit)   
            ).withFeedback(
                new FeedbackConfigs()
                     .withVelocityFilterTimeConstant(0.1) // TODO: Make this a configurable field
                     .withSensorToMechanismRatio(reduction)  
            );
        
        position = motor.getPosition();
        velocity = motor.getVelocity();
        acceleration = motor.getAcceleration();
        appliedVoltage = motor.getMotorVoltage();
        supplyCurrent = motor.getSupplyCurrent();
        torqueCurrent = motor.getTorqueCurrent();
        temperature = motor.getDeviceTemp();
        temperatureFault = motor.getFault_DeviceTemp();

        tryUntilOk(5, () -> motor.getConfigurator().apply(configuration));
        
        if (follower != null) {
            followerMotor = new TalonFX(follower.getDeviceID(), follower.getCANBus());

            followerSupplyCurrent = followerMotor.getSupplyCurrent();
            followerTemperature = followerMotor.getDeviceTemp();
            followerTemperatureFault = followerMotor.getFault_DeviceTemp();

            tryUntilOk(5, () -> followerMotor.getConfigurator().apply(configuration));
            tryUntilOk(5, () -> BaseStatusSignal.setUpdateFrequencyForAll(
                100.0, 
                position, 
                velocity, 
                acceleration, 
                appliedVoltage, 
                supplyCurrent, 
                torqueCurrent, 
                temperature, 
                temperatureFault, 
                followerSupplyCurrent,
                followerTemperature,
                followerTemperatureFault
            ));

            tryUntilOk(5, () -> followerMotor.optimizeBusUtilization(0.0));

            followerMotor.setControl(
                new Follower(leader.getDeviceID(), followerAligned ? MotorAlignmentValue.Aligned : MotorAlignmentValue.Opposed)
            );

            PhoenixUtility.registerSignals(CANBusLane.S0, position, velocity, acceleration, appliedVoltage, supplyCurrent, torqueCurrent, temperature, temperatureFault, followerSupplyCurrent, followerTemperature, followerTemperatureFault);
        } else {
            tryUntilOk(5, () -> BaseStatusSignal.setUpdateFrequencyForAll(
                100.0, 
                position, 
                velocity, 
                acceleration, 
                appliedVoltage, 
                supplyCurrent, 
                torqueCurrent, 
                temperature, 
                temperatureFault
            ));

            tryUntilOk(5, () -> motor.optimizeBusUtilization(0.0));

            PhoenixUtility.registerSignals(CANBusLane.S0, position, velocity, acceleration, appliedVoltage, supplyCurrent, torqueCurrent, temperature, temperatureFault);
        }
    }

    @Override 
    public void updateInputs(RollerSystemIOInputs inputs) {
        inputs.isMotorConnected = BaseStatusSignal.isAllGood(position, velocity, appliedVoltage, supplyCurrent, temperature);
        inputs.position = position.getValueAsDouble() * 2 * Math.PI;
        inputs.velocity = velocity.getValueAsDouble() * 2 * Math.PI;
        inputs.acceleration = acceleration.getValueAsDouble() * 2 * Math.PI;
        inputs.appliedVoltage = appliedVoltage.getValueAsDouble();
        inputs.supplyCurrent = supplyCurrent.getValueAsDouble();
        inputs.torqueCurrent = torqueCurrent.getValueAsDouble();
        inputs.temperature = temperature.getValueAsDouble();
        inputs.isTemperatureFaulted = temperatureFault.getValue().booleanValue();

        if (followerMotor != null) {
            inputs.hasFollower = true;
            inputs.isFollowerConnected = BaseStatusSignal.isAllGood(followerSupplyCurrent, followerTemperature);
            inputs.followerSupplyCurrent = followerSupplyCurrent.getValueAsDouble();
            inputs.followerTemperature = followerTemperature.getValueAsDouble();
            inputs.isTemperatureFaulted |= followerTemperatureFault.getValue().booleanValue();
        }
    }

    @Override 
    public void applyOutputs(RollerSystemIOOutputs outputs) {
        if (previousKP != outputs.kP || previousKD != outputs.kD || previousKS != outputs.kS || previousKV != outputs.kV || previousKA != outputs.kA) {
            configuration.Slot0
                .withKP(outputs.kP)
                .withKD(outputs.kD)
                .withKS(outputs.kS)
                .withKV(outputs.kV)
                .withKA(outputs.kA);

            previousKP = outputs.kP;
            previousKD = outputs.kD;
            previousKS = outputs.kS;
            previousKV = outputs.kV;
            previousKA = outputs.kA;

            if (followerMotor != null) {
                tryUntilOk(5, () -> followerMotor.getConfigurator().apply(configuration.Slot0, 0.0));
            }
        }

        switch (outputs.state) {
            case BRAKE -> motor.setControl(brakeRequest);
            case COAST -> motor.setControl(coastRequest);
            case MOVE_VOLTAGE -> motor.setControl(voltageRequest.withOutput(outputs.voltage));
            case MOVE_VELOCITY -> motor.setControl(velocityRequest.withVelocity(outputs.velocity));
        }
    }

    @Override 
    public void stop() {
        motor.stopMotor();
    }
}
