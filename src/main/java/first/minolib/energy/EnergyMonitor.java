package first.minolib.energy;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;

import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.system.RobotController;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

import first.minolib.advantagekit.LoggedTracer;
import first.minolib.hardware.MinoBreaker;

public class EnergyMonitor {
    private static final double breakerNiceness = 0.05;

    /** Breaker damage runs from 0.0 (cool) to 1.0 (expected to trip) */
    private static final double breakerDamageWarningThreshold = 0.75;

    /** Logs the current we could hold for this time period in seconds before the breaker is expected to trip */
    private static final double breakerHorizonSecs = 3.0;

    /** Systemcore can't measure its own current (pain), so just guessing this */
    private static final double systemcoreCurrentEstimateAmps = 1.0;

    private static EnergyMonitor instance;

    public static EnergyMonitor getInstance() {
        if (instance == null) instance = new EnergyMonitor();
        return instance;
    }

    private final BatteryLogger energyLogger = new BatteryLogger();
    private final MinoBreaker breaker = new MinoBreaker(breakerNiceness);
    private final BatteryIOInputsAutoLogged inputs = new BatteryIOInputsAutoLogged();

    private final Alert brownoutWarning = new Alert("Brownout detected, robot performance may be degraded.", Level.MEDIUM);
    private final Alert breakerDamageWarning = new Alert("Main breaker is close to tripping, reduce current draw.", Level.MEDIUM);
    private final Debouncer brownoutDebouncer = new Debouncer(2.0, DebounceType.FALLING);
    private final Debouncer breakerDamageDebouncer = new Debouncer(0.5, DebounceType.BOTH);

    private EnergyMonitor() {
        energyLogger.setSystemcoreCurrent(systemcoreCurrentEstimateAmps);
    }

    public void reportCurrentUsage(String key, double... supplyAmps) {
        double totalAmps = 0.0;
        for (double amps : supplyAmps) totalAmps += Math.max(0.0, amps);

        energyLogger.reportCurrentUsage(key, totalAmps);
    }

    public void periodic() {
        inputs.batteryVoltage = RobotController.getBatteryVoltage();
        inputs.brownedOut = RobotController.isBrownedOut();
        Logger.processInputs("EnergyMonitor", inputs);

        energyLogger.setBatteryVoltage(inputs.batteryVoltage);
        LoggedTracer.record("EnergyMonitor/Periodic");
    }

    public void periodicAfterScheduler() {
        energyLogger.periodicAfterScheduler();

        breaker.update(energyLogger.getTotalCurrent());

        double breakerDamage = breaker.getDamageState();
        Logger.recordOutput("EnergyMonitor/BreakerDamage", breakerDamage);
        Logger.recordOutput("EnergyMonitor/BreakerMaxCurrent", breaker.calculateMaxCurrent(breakerHorizonSecs));

        brownoutWarning.set(brownoutDebouncer.calculate(inputs.brownedOut));
        breakerDamageWarning.set(breakerDamageDebouncer.calculate(breakerDamage > breakerDamageWarningThreshold));

        energyLogger.resetTotals();
        LoggedTracer.record("EnergyMonitor/AfterScheduler");
    }

    public double getBatteryVoltage() {
        return inputs.batteryVoltage;
    }

    @AutoLog
    public static class BatteryIOInputs {
        public double batteryVoltage = 12.0;
        public boolean brownedOut = false;
    }
}