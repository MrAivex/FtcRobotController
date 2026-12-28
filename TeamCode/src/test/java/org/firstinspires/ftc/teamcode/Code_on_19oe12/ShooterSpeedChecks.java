package org.firstinspires.ftc.teamcode.Code_on_19oe12;

/** Без SDK, проверка уставок, команд и альтернативного PI. */
public final class ShooterSpeedChecks {
    private static int checks;
    private static void require(boolean b, String message) {
        checks++;
        if (!b) throw new AssertionError(message);
    }
    private static void near(double actual, double expected) {
        require(Math.abs(actual - expected) < 1e-8, actual + " != " + expected);
    }
    public static void main(String[] args) {
        // Фактический профиль из фото телеметрии. Это не подтверждение модели мотора.
        near(ShooterSpeedControl.clampTarget(1150, 255), 255);
        near(ShooterSpeedControl.step(1150, 255, false, true), 230);
        near(ShooterSpeedControl.step(255, 255, true, false), 255);
        near(ShooterSpeedControl.step(155, 255, true, false), 180);
        near(ShooterSpeedControl.step(155, 255, false, true), 130);
        near(ShooterSpeedControl.step(155, 255, true, true), 155);
        near(ShooterSpeedControl.step(5, 255, false, true), 0);
        near(ShooterSpeedControl.step(155, 0, true, false), 0);
        near(ShooterSpeedControl.ticksPerSecond(255, 560), 2380);
        near(ShooterSpeedControl.rpm(1880, 560), 201.42857142857142);
        near(ShooterSpeedControl.rpm(1300, 560), 139.28571428571428);
        near(ShooterSpeedControl.ticksPerSecond(25, 560), 233.33333333333333);
        require(Double.isNaN(ShooterSpeedControl.rpm(10, 0)), "invalid ticks/rev");
        ShooterSpeedControl.CommandLatch latch = new ShooterSpeedControl.CommandLatch();
        require(latch.changed(1000), "first command");
        require(!latch.changed(1000), "unchanged command");
        require(latch.changed(1233.3), "new command");
        require(!latch.changed(1233.3), "no repeated command");
        latch.reset();
        require(latch.changed(1233.3), "reissue after stop");
        ShooterSpeedControl.DisplayFilter display = new ShooterSpeedControl.DisplayFilter();
        near(display.update(100, 0), 100);
        double filtered = display.update(120, .02);
        require(filtered > 100 && filtered < 120, "display filtered only");
        near(display.update(130, 1), 130);
        require(Double.isNaN(display.update(Double.NaN, 1.01)), "invalid display");
        near(display.update(150, 1.02), 150);

        ShooterSpeedControl.SoftwarePI pi = new ShooterSpeedControl.SoftwarePI(.0003, .00001);
        double p = pi.update(155, 140, 300, 0);
        require(p > 0 && p < 1, "first command");
        double up = pi.update(180, 140, 300, .02);
        require(up > p, "increasing target cannot cause power dip at equal measured RPM");
        double down = pi.update(155, 140, 300, .04);
        require(down < up, "lower target reduces power");
        near(pi.update(0, 140, 300, .06), 0);
        near(pi.update(0, 140, 300, .08), 0);
        near(pi.update(155, 140, 300, .1), p);
        near(pi.update(155, Double.NaN, 300, .12), 0);
        near(pi.update(155, 140, 0, .14), 0);

        pi = new ShooterSpeedControl.SoftwarePI(.01, .03);
        for (int i = 0; i < 100; i++)
            near(pi.update(255, 0, 300, i * .01), 1);
        // Когда ошибка равна нулю, насыщенный интеграл не удерживает мощность на максимуме.
        near(pi.update(150, 150, 300, 1.0), .5);
        require(pi.update(150, 300, 300, 1.02) >= 0, "no negative power");
        pi.reset();
        near(pi.update(150, 150, 300, 2), .5);
        System.out.println("Passed " + checks + " shooter checks");
    }
}
