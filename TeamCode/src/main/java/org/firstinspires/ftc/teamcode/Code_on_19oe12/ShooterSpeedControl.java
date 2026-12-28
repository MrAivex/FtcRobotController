package org.firstinspires.ftc.teamcode.Code_on_19oe12;

/** Чистая математика уставки и альтернативного PI-регулятора.
 * RPM относятся к валу, указанному в Robot Configuration. */
public final class ShooterSpeedControl {
    public static final double STEP_RPM = 25.0;

    public static double clampTarget(double requested, double limit) {
        if (!Double.isFinite(requested) || !Double.isFinite(limit) || limit <= 0) return 0;
        return Math.max(0, Math.min(requested, limit));
    }

    public static double step(double current, double limit, boolean increase, boolean decrease) {
        double base = clampTarget(current, limit);
        if (increase == decrease) return base;
        return clampTarget(base + (increase ? STEP_RPM : -STEP_RPM), limit);
    }

    public static double ticksPerSecond(double rpm, double ticksPerRev) {
        return rpm * ticksPerRev / 60.0;
    }

    public static double rpm(double ticksPerSecond, double ticksPerRev) {
        if (!Double.isFinite(ticksPerSecond) || !Double.isFinite(ticksPerRev) || ticksPerRev <= 0)
            return Double.NaN;
        return ticksPerSecond * 60.0 / ticksPerRev;
    }

    /** Уставка Hub отправляется при включении или изменении, без команды 0 между ними. */
    public static final class CommandLatch {
        private double previous = Double.NaN;
        public boolean changed(double command) {
            if (!Double.isFinite(command)) throw new IllegalArgumentException("Invalid command");
            if (Double.compare(previous, command) == 0) return false;
            previous = command;
            return true;
        }
        public void reset() { previous = Double.NaN; }
    }

    /** Фильтр исключительно для телеметрии, не скрывает сырое значение. */
    public static final class DisplayFilter {
        private double value = Double.NaN, time = Double.NaN;
        public double update(double sample, double now) {
            double dt = now - time;
            if (!Double.isFinite(sample) || !Double.isFinite(now)) {
                value = time = Double.NaN;
                return Double.NaN;
            }
            if (!Double.isFinite(value) || !Double.isFinite(dt) || dt <= 0 || dt > 0.5)
                value = sample;
            else value += -Math.expm1(-dt / 0.15) * (sample - value);
            time = now;
            return value;
        }
    }

    /**
     * Опциональный программный PI в RUN_WITHOUT_ENCODER, без компенсации напряжения.
     * FF пропорционален уставке/номинальным RPM профиля. P/I — по ошибке RPM.
     * При изменении цели не обнуляем I и не используем D по ошибке: нет derivative kick.
     * Коэффициенты требуют настройки на роботе, не гарантируют стабильность.
     */
    public static final class SoftwarePI {
        private final double kp, ki;
        private double integral, previousTime = Double.NaN;

        public SoftwarePI(double kp, double ki) {
            if (!Double.isFinite(kp) || !Double.isFinite(ki) || kp < 0 || ki < 0)
                throw new IllegalArgumentException("Invalid PI gains");
            this.kp = kp;
            this.ki = ki;
        }
        public double update(double target, double measured, double nominalMaxRPM, double now) {
            if (!Double.isFinite(target) || target <= 0 || !Double.isFinite(measured)
                    || !Double.isFinite(nominalMaxRPM) || nominalMaxRPM <= 0
                    || !Double.isFinite(now)) {
                reset();
                return 0;
            }
            double dt = now - previousTime;
            previousTime = now;
            if (!Double.isFinite(dt) || dt <= 0 || dt > 0.25) dt = 0;
            double error = target - measured;
            double base = target / nominalMaxRPM + kp * error;
            double candidate = Math.max(-1, Math.min(1, integral + ki * error * dt));
            if (!Double.isFinite(base) || !Double.isFinite(candidate)) {
                reset();
                return 0;
            }
            double sum = base + candidate;
            if ((sum >= 0 && sum <= 1) || (sum > 1 && error < 0) || (sum < 0 && error > 0))
                integral = candidate;
            return Math.max(0, Math.min(1, base + integral));
        }
        public void reset() { integral = 0; previousTime = Double.NaN; }
    }
    private ShooterSpeedControl() {}
}
