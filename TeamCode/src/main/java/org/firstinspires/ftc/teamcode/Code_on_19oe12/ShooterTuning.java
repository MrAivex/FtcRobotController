package org.firstinspires.ftc.teamcode.Code_on_19oe12;

import com.acmerobotics.dashboard.config.Config;

/** Выбор регулятора перед START. Настройки PI стартовые из старого кода,
 * без D и без отдельной компенсации напряжения; проверить на роботе. */
@Config
public final class ShooterTuning {
    public static boolean USE_SOFTWARE_PI = false;
    public static double KP = 0.0003;
    public static double KI = 0.00001;
    private ShooterTuning() {}
}
