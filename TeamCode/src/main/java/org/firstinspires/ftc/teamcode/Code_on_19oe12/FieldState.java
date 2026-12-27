package org.firstinspires.ftc.teamcode.Code_on_19oe12;

/**
 * Карта поля «Зов природы» 2026–2027, из field-cad-step.step и рис. 9-15/9-17 регламента.
 * Начало — центр пола; X от зрителей к противоположной стороне, Y к красному альянсу,
 * Z вверх. Дюймы, правосторонняя система Road Runner.
 * Каждый ID остаётся на своей стороне при качании улья, но имеет две 3D-позы.
 */
public final class FieldState {
    private FieldState() {}

    public static final double TAG_SIZE_INCH = 3.25;
    public static final int MIN_ID = 30, MAX_ID = 45;
    private static final double LOW_X = 11.6083, HIGH_X = 13.1065;
    private static final double LOW_Z = 35.5177, HIGH_Z = 49.7868;
    private static final double COS_30 = Math.sqrt(3.0) / 2.0;

    // ID 30..45 непосредственно в порядке номеров, а не порядке изображения поля.
    private static final double[] TAG_Y = {
            6.2416, 9.9916, 15.4916, 19.2416, // красная, дальняя сторона
            19.2416, 15.4916, 9.9916, 6.2416, // красная, зрители
            -6.2584, -10.0084, -15.5084, -19.2584, // синяя, зрители
            -19.2584, -15.5084, -10.0084, -6.2584 // синяя, дальняя сторона
    };

    public static boolean hasTag(int id) {
        return id >= MIN_ID && id <= MAX_ID;
    }

    public static final class TagLocation {
        final double[] position;
        final double[][] rotation;
        final boolean high;

        private TagLocation(double[] position, double[][] rotation, boolean high) {
            this.position = position;
            this.rotation = rotation;
            this.high = high;
        }
    }

    /**
     * R_field_tag: столбцы — оси нативного AprilTag (вправо, вниз, внутрь метки)
     * в поле. В обоих устойчивых положениях поверхность наклонена на 30° к полу.
     * Ось вниз направлена к центру поля; наружная нормаль — вниз.
     */
    public static TagLocation getTag(int id, boolean high) {
        if (!hasTag(id)) return null;
        double side = (id <= 33 || id >= 42) ? 1.0 : -1.0;
        double vertical = high ? -0.5 : 0.5;
        return new TagLocation(
                new double[]{side * (high ? HIGH_X : LOW_X), TAG_Y[id - MIN_ID],
                        high ? HIGH_Z : LOW_Z},
                new double[][]{
                        {0, -side * COS_30, side * vertical},
                        {side, 0, 0},
                        {0, vertical, COS_30}
                }, high);
    }
}
