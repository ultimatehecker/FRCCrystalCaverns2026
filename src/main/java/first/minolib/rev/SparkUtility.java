package first.minolib.rev;

import com.revrobotics.REVLibError;
import com.revrobotics.spark.SparkBase;

import java.util.function.Consumer;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;
import java.util.function.Function;
import java.util.function.Supplier;

public class SparkUtility {
    public static boolean sparkStickyFault = false;

    public static void ifOk(SparkBase spark, DoubleSupplier supplier, DoubleConsumer consumer) {
        double value = supplier.getAsDouble();
        if (spark.getLastError() == REVLibError.kOk) {
            consumer.accept(value);
        } else {
            sparkStickyFault = true;
        }
    }

    public static void ifOk(
        SparkBase spark, DoubleSupplier[] suppliers, Consumer<double[]> consumer) {
        double[] values = new double[suppliers.length];

        for (int i = 0; i < suppliers.length; i++) {
            values[i] = suppliers[i].getAsDouble();
            if (spark.getLastError() != REVLibError.kOk) {
                sparkStickyFault = true;
                return;
            }
        }

        consumer.accept(values);
    }

    public static double ifOkOrDefault(
        SparkBase spark, DoubleSupplier supplier, double defaultValue) {
        double value = supplier.getAsDouble();

        if (spark.getLastError() == REVLibError.kOk) {
            return value;
        } else {
            sparkStickyFault = true;
            return defaultValue;
        }
    }

    public static double ifOkOrDefault(SparkBase spark, DoubleSupplier[] suppliers, Function<Double[], Double> transformer, double defaultValue) {
        Double[] values = new Double[suppliers.length];
        for (int i = 0; i < suppliers.length; i++) {
            values[i] = suppliers[i].getAsDouble();
            if (spark.getLastError() != REVLibError.kOk) {
                sparkStickyFault = true;
                return defaultValue;
            }
        }

        return transformer.apply(values);
    }

    public static void tryUntilOk(SparkBase spark, int maxAttempts, Supplier<REVLibError> command) {
        for (int i = 0; i < maxAttempts; i++) {
            var error = command.get();
            if (error == REVLibError.kOk) {
                break;
            } else {
                sparkStickyFault = true;
            }
        }
    }
}