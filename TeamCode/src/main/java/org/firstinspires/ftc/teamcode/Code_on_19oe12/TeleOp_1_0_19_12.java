package org.firstinspires.ftc.teamcode.Code_on_19oe12;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.hardware.Servo;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.RoadRunner.PinpointLocalizer;


@TeleOp(name="TeleOp_1_0_19_12", group = "TeleOp")
public class TeleOp_1_0_19_12 extends OpMode {

    // Моторы колёс
    private DcMotor leftBackMotor = null;
    private DcMotor rightFrontMotor = null;
    private DcMotor rightBackMotor = null;
    private DcMotor leftFrontMotor = null;

    // Мотор и серва пушки
    private DcMotorEx motorPushka = null;
    boolean bWasPressed = false;
    private boolean motorPushkaIsOn = false;
    // Скорость выходного вала мотор-редуктора, не колеса пушки.
    private static final double DEFAULT_SHOOTER_RPM = 1150.0;
    private static final double SHOOTER_RPM_STEP = 50.0;
    private static final long SHOOTER_NO_MOTION_TIMEOUT_NS = 2_000_000_000L;
    private double targetRPM = DEFAULT_SHOOTER_RPM;
    private double appliedRPM = 0.0;
    private long shooterLastMotionNs = 0;
    private String shooterFault = null;
    private boolean dpadRightWasPressed = false;
    private boolean dpadLeftWasPressed = false;

    private Servo servoPushka = null;
    private int servoPushkaPosition = 0;
    private boolean rightBumperWasPressed = false;
    private boolean leftBumperWasPressed = false;

    // Мотор и серва туннеля
    private DcMotor motorTunnel = null;
    boolean aWasPressed = false;
    private boolean motorTunnelIsOn = false;

    private CRServo servoTunnel = null;
    boolean yWasPressed = false;
    private boolean servoTunnelIsOn = false;

    private int motortunnelDirection = 1;
    private int servoTunnelDirection = 1;

    // Мотор захвата
    private DcMotor motorZaxvat = null;
    private boolean motorZaxvatIsOn = false;
    private int motorZaxvatDirection = 1;
    private boolean xWasPressed = false;

    // Одометрия
    private MecanumDrive drive;

    // AprilTags
        // === APRILTAG ЛОКАЛИЗАЦИЯ ===
    private AprilTagLocator tagLocator;

        // Параметры коррекции
    private static final double CORRECTION_WEIGHT = 0.1;
    private static final int CORRECTION_INTERVAL = 10;
    private int correctionCounter = 0;
    private boolean absolutePoseKnown = false; // полевая привязка, не просто локальная одометрия
    private Pose2d pendingInitialPose;
    private long pendingInitialTimeNanos;
    private static final long INITIAL_CONFIRMATION_WINDOW_NS = 1_000_000_000L;
    private static final double MAX_CORRECTION_DISTANCE = 24.0; // дюймы, предварительно
    private static final double MAX_CORRECTION_ANGLE = Math.toRadians(35); // предварительно

    // Предварительные замеры: см; преобразуем в дюймы Road Runner при передаче.
    private static final double CAM_OFFSET_X = 8.0 / 2.54;
    private static final double CAM_OFFSET_Y = 0.0; // пока считаем камеру по центру
    private static final double CAM_HEIGHT = 21.0 / 2.54;
    private static final double CAM_PITCH = 43.0; // вверх от горизонтали
    private static final double IN_PER_TICK = 0.001987; //калибровка через pintpointtunner
    private ShootingHintCalculator hintCalculator;

    // === АВТОМАТИЧЕСКАЯ СТРЕЛЬБА ===
    private ShootingProfile shootingProfile;
    private boolean autoShootingMode = false;  // false = ручной, true = по позиции
    private boolean backWasPressed = false;    // для переключения режима
    private double autoPower = 0.0;            // рассчитанная авто-мощность
    private double autoServoPos = 0.5;         // рассчитанный авто-угол сервы

    public void init() {

        // Моторы колёс
        leftBackMotor = hardwareMap.get(DcMotor.class, "leftBack");
        leftFrontMotor = hardwareMap.get(DcMotor.class, "leftFront");
        rightFrontMotor = hardwareMap.get(DcMotor.class, "rightFront");
        rightBackMotor = hardwareMap.get(DcMotor.class, "rightBack");

        leftBackMotor.setDirection(DcMotor.Direction.REVERSE);
        rightBackMotor.setDirection(DcMotor.Direction.FORWARD);
        leftFrontMotor.setDirection(DcMotor.Direction.REVERSE);
        rightFrontMotor.setDirection(DcMotor.Direction.FORWARD);

        //  Мотор и серва пушки
        motorPushka = hardwareMap.get(DcMotorEx.class, "motorPushka");
        motorPushka.setDirection(DcMotor.Direction.REVERSE);
        motorPushka.setPower(0);
        motorPushka.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        servoPushka = hardwareMap.get(Servo.class, "servoPushka");
        servoPushka.setDirection(Servo.Direction.REVERSE);


        // Мотор и серва туннеля
        motorTunnel = hardwareMap.get(DcMotor.class, "motorTunnel");
        motorTunnel.setDirection(DcMotor.Direction.REVERSE);
        motorTunnel.setPower(0);

        servoTunnel = hardwareMap.get(CRServo.class, "servoTunnel");
        servoTunnel.setDirection(CRServo.Direction.REVERSE);
        servoTunnel.setPower(0);

        // Мотор захвата
        motorZaxvat = hardwareMap.get(DcMotor.class, "motorZaxvat");
        motorZaxvat.setDirection(DcMotor.Direction.REVERSE);
        motorZaxvat.setPower(0);

        // AprilTags

        tagLocator = new AprilTagLocator(hardwareMap, telemetry,
                CAM_OFFSET_X, CAM_OFFSET_Y, CAM_HEIGHT, CAM_PITCH);
        tagLocator.initCamera();

        hintCalculator = new ShootingHintCalculator();
        shootingProfile = new ShootingProfile();

        // Не блокируем INIT в ожидании камеры. Pinpoint пока в локальной системе.
        Pose2d initialPose = new Pose2d(0, 0, 0);
        drive = new MecanumDrive(hardwareMap, initialPose,
                new PinpointLocalizer(hardwareMap, IN_PER_TICK, initialPose));
    }

    @Override
    public void init_loop() {
        updateLocalization(true);
        telemetry.addData("Локализация", absolutePoseKnown
                ? "Абсолютная привязка" : "Ожидание двух согласованных кадров");
        telemetry.addData("Камера", tagLocator.getStatus());
        reportShooterEncoderTelemetry();
        telemetry.update();
    }

    // Одометрия обновляется ровно один раз на цикл, до чтения камеры.
    private void updateLocalization(boolean initializing) {
        drive.updatePoseEstimate();
        if (!initializing && ++correctionCounter < CORRECTION_INTERVAL) return;
        correctionCounter = 0;
        Pose2d cameraPose = tagLocator.getCorrectionPose();
        if (cameraPose == null) return;

        Pose2d odomPose = drive.localizer.getPose();
        if (!absolutePoseKnown) {
            // Два согласованных новых кадра защищают от одиночной ложной привязки.
            // Во время движения переносим предыдущую гипотезу с учётом одометрии:
            // проверяем не сами позы, а поправку field <- odometry.
            Pose2d offset = cameraPose.times(odomPose.inverse());
            long now = System.nanoTime();
            if (pendingInitialPose != null && now - pendingInitialTimeNanos <= INITIAL_CONFIRMATION_WINDOW_NS &&
                    Math.hypot(offset.position.x - pendingInitialPose.position.x,
                            offset.position.y - pendingInitialPose.position.y) <= 8.0 &&
                    Math.abs(AprilTagLocator.wrap(offset.heading.toDouble()
                            - pendingInitialPose.heading.toDouble())) <= Math.toRadians(15)) {
                drive.localizer.setPose(cameraPose);
                absolutePoseKnown = true;
                pendingInitialPose = null;
                telemetry.addData("Коррекция", "Первая абсолютная привязка");
            } else {
                pendingInitialPose = offset;
                pendingInitialTimeNanos = now;
            }
            return;
        }

        // После первой привязки крупные выбросы камеры не сдвигают координаты резко.
        double dx = cameraPose.position.x - odomPose.position.x;
        double dy = cameraPose.position.y - odomPose.position.y;
        double dh = AprilTagLocator.wrap(cameraPose.heading.toDouble() - odomPose.heading.toDouble());
        telemetry.addData("Расхождение камеры", "%.1f in, %.1f°",
                Math.hypot(dx, dy), Math.toDegrees(dh));
        if (Math.hypot(dx, dy) > MAX_CORRECTION_DISTANCE || Math.abs(dh) > MAX_CORRECTION_ANGLE) {
            telemetry.addData("Коррекция", "Выброс отклонён");
            return;
        }
        double weight = initializing ? 1.0 : CORRECTION_WEIGHT;
        drive.localizer.setPose(new Pose2d(odomPose.position.x + weight * dx,
                odomPose.position.y + weight * dy, odomPose.heading.toDouble() + weight * dh));
        telemetry.addData("Коррекция", "Применена");
    }

    /**
     * Расчёт мощности для поддержания целевых оборотов.
     * Использует встроенный getVelocity() (тики/сек) вместо ручного подсчёта.
     */
    @Override
    public void loop() {
        updateLocalization(false);

        // Управление передвижением с геймпада
        double left_stick_y = gamepad1.left_stick_y;
        double left_stick_x = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;

        leftBackMotor.setPower(left_stick_x + left_stick_y - rotate);
        leftFrontMotor.setPower(left_stick_y - left_stick_x - rotate);
        rightFrontMotor.setPower(left_stick_x + left_stick_y + rotate);
        rightBackMotor.setPower(left_stick_y - left_stick_x + rotate);

        // Мотор и серва пушки
        // === ПЕРЕКЛЮЧЕНИЕ РЕЖИМА СТРЕЛЬБЫ (кнопка BACK) ===
        if (gamepad1.back && !backWasPressed) {
            // Авто-расчёт требует абсолютных координат, а не временного нуля.
            if (autoShootingMode) autoShootingMode = false;
            else if (absolutePoseKnown) autoShootingMode = true;
            else telemetry.addData("Авто-режим", "Нет привязки к полю");
            if (autoShootingMode) {
                // Ручная уставка RPM сохраняется при смене режима.
                servoPushkaPosition = 2;  // середина
            }
        }
        backWasPressed = gamepad1.back;

        // === МОТОР И СЕРВА ПУШКИ ===
        if (gamepad1.b && !bWasPressed) {
            motorPushkaIsOn = !motorPushkaIsOn;
            shooterFault = null;
            shooterLastMotionNs = 0;
        }
        bWasPressed = gamepad1.b;

        if (autoShootingMode) {
            // АВТО-РЕЖИМ: мощность и угол по расстоянию до улья
            ShootingHint hint = hintCalculator.calculate(drive.localizer.getPose());
            autoPower = shootingProfile.getPower(hint.distanceToHive);
            autoServoPos = shootingProfile.getServoPosition(hint.distanceToHive);

            servoPushka.setPosition(autoServoPos);
        } else {
            // РУЧНОЙ РЕЖИМ: шаг уставки скорости выходного вала.
            if (gamepad1.dpad_right && !dpadRightWasPressed) {
                double maxRPM = getShooterMaxRPM();
                if (maxRPM > 0 && targetRPM < maxRPM) {
                    targetRPM = Math.min(maxRPM, targetRPM + SHOOTER_RPM_STEP);
                }
            }
            if (gamepad1.dpad_left && !dpadLeftWasPressed) {
                // Если уставка выше лимита, уменьшаем от реально доступной.
                double maxRPM = getShooterMaxRPM();
                double fromRPM = maxRPM > 0 ? Math.min(targetRPM, maxRPM) : targetRPM;
                targetRPM = Math.max(0.0, fromRPM - SHOOTER_RPM_STEP);
            }

            if (gamepad1.right_bumper && !rightBumperWasPressed) {
                servoPushkaPosition = Math.min(4, servoPushkaPosition + 1);
            }
            rightBumperWasPressed = gamepad1.right_bumper;
            if (gamepad1.left_bumper && !leftBumperWasPressed) {
                servoPushkaPosition = Math.max(0, servoPushkaPosition - 1);
            }
            leftBumperWasPressed = gamepad1.left_bumper;
            servoPushka.setPosition(servoPushkaPosition * 0.25);
        }

        dpadRightWasPressed = gamepad1.dpad_right;
        dpadLeftWasPressed = gamepad1.dpad_left;
        updateShooterMotor();

        if (gamepad1.left_bumper && !rightBumperWasPressed) {
            servoPushkaPosition = Math.min(4, servoPushkaPosition + 1);
        }
        rightBumperWasPressed = gamepad2.left_bumper;

        if (gamepad1.right_bumper && !leftBumperWasPressed) {
            servoPushkaPosition = Math.max(0, servoPushkaPosition - 1);
        }
        leftBumperWasPressed = gamepad1.right_bumper;
        servoPushka.setPosition(servoPushkaPosition * 0.25);

        // Мотор и серва туннеля
        if (gamepad1.dpad_up) {
            motortunnelDirection = -1;
            servoTunnelDirection = -1;
        } else {
            motortunnelDirection = 1;
            servoTunnelDirection = 1;
        }

        if (gamepad1.a && !aWasPressed) {
            motorTunnelIsOn = !motorTunnelIsOn;
        }
        aWasPressed = gamepad1.a;

        if (motorTunnelIsOn) {
            motorTunnel.setPower(1.0 * motortunnelDirection);
        } else {
            motorTunnel.setPower(0.0);
        }


        if (gamepad1.y && !yWasPressed) {
            servoTunnelIsOn = !servoTunnelIsOn;
        }
        yWasPressed = gamepad1.y;

        if (servoTunnelIsOn) {
            servoTunnel.setPower(1.0 * servoTunnelDirection);
        } else {
            servoTunnel.setPower(0.0);
        }

        // Мотор захвата
        // Направление меняется при удержании dpad_up (как у туннеля)
        if (gamepad1.dpad_up) {
            motorZaxvatDirection = -1;
        } else {
            motorZaxvatDirection = 1;
        }

        if (gamepad1.x && !xWasPressed) {
            motorZaxvatIsOn = !motorZaxvatIsOn;
        }
        xWasPressed = gamepad1.x;

        if (motorZaxvatIsOn) {
            motorZaxvat.setPower(1.0 * motorZaxvatDirection);
        } else {
            motorZaxvat.setPower(0.0);
        }

        Pose2d currentPose = drive.localizer.getPose();

        // Вывод данных
        telemetry.addData("Локализация", absolutePoseKnown
                ? "Абсолютная привязка" : "Локальная одометрия (не координаты поля)");
        telemetry.addData("Камера", tagLocator.getStatus());
        telemetry.addData("X (сантиметры)", "%.2f", currentPose.position.x * 2.54);
        telemetry.addData("Y (сантиметры)", "%.2f", currentPose.position.y * 2.54);
        telemetry.addData("Угол (градусы)", "%.1f°", Math.toDegrees(currentPose.heading.toDouble()));
        telemetry.addData("", "");

        // === ПОДСКАЗКА ДЛЯ СТРЕЛЬБЫ ===
        if (absolutePoseKnown) {
            ShootingHint hint = hintCalculator.calculate(currentPose);
            telemetry.addData("Позиция", hint.getStatusText());
            if (!hint.isGood) telemetry.addData("Сдвинуться", hint.getMovementText());
        } else {
            telemetry.addData("Позиция", "Нет привязки к полю");
        }

        telemetry.addData("", "");
        telemetry.addData("Режим пушки", autoShootingMode ? "АВТО" : "РУЧНОЙ");
        if (autoShootingMode) {
            telemetry.addData("Расст. до улья", "%.1f\"",
                    hintCalculator.calculate(drive.localizer.getPose()).distanceToHive);
            telemetry.addData("Авто мощность", "%.2f", autoPower);
            telemetry.addData("Авто серва", "%.2f", autoServoPos);
        } else {
            telemetry.addData("Ручная уставка (RPM)", "%.1f", targetRPM);
            telemetry.addData("Ручная серва", "%.2f", servoPushkaPosition * 0.25);
        }

        reportShooterEncoderTelemetry();
        telemetry.update();
    }
    /**
     * Верхний предел скорости по профилю мотора в Robot Configuration.
     * Профиль должен соответствовать мотору и установленным картриджам редуктора.
     */
    private double getShooterMaxRPM() {
        MotorConfigurationType type = motorPushka.getMotorType();
        double ticksPerRev = type.getTicksPerRev();
        double maxTicksPerSec = type.getAchieveableMaxTicksPerSecond();
        if (!Double.isFinite(ticksPerRev) || ticksPerRev <= 0
                || !Double.isFinite(maxTicksPerSec) || maxTicksPerSec <= 0) {
            return 0.0;
        }
        return maxTicksPerSec * 60.0 / ticksPerRev;
    }

    private void updateShooterMotor() {
        DcMotor.RunMode mode = autoShootingMode
                ? DcMotor.RunMode.RUN_WITHOUT_ENCODER
                : DcMotor.RunMode.RUN_USING_ENCODER;
        if (motorPushka.getMode() != mode) {
            motorPushka.setPower(0.0);
            motorPushka.setMode(mode);
            shooterLastMotionNs = 0;
        }

        appliedRPM = 0.0;
        if (!motorPushkaIsOn) {
            motorPushka.setPower(0.0);
            shooterLastMotionNs = 0;
            return;
        }

        if (autoShootingMode) {
            // Старая таблица мощности сохранена до калибровки RPM по расстоянию.
            motorPushka.setPower(autoPower);
            return;
        }

        double maxRPM = getShooterMaxRPM();
        if (maxRPM <= 0 || !Double.isFinite(maxRPM)) {
            stopShooterWithFault("Проверь профиль мотора в Robot Configuration");
            return;
        }

        appliedRPM = Math.min(targetRPM, maxRPM);
        if (appliedRPM <= 0) {
            motorPushka.setPower(0.0);
            shooterLastMotionNs = 0;
            return;
        }

        double ticksPerRev = motorPushka.getMotorType().getTicksPerRev();
        double measuredTicksPerSec = motorPushka.getVelocity();
        if (!Double.isFinite(measuredTicksPerSec)) {
            stopShooterWithFault("Некорректная скорость энкодера");
            return;
        }

        // При отсутствии движения по энкодеру не оставляем PIDF на полной мощности.
        long now = System.nanoTime();
        if (shooterLastMotionNs == 0 || measuredTicksPerSec > 1.0) {
            shooterLastMotionNs = now;
        } else if (now - shooterLastMotionNs >= SHOOTER_NO_MOTION_TIMEOUT_NS) {
            stopShooterWithFault("Нет движения по энкодеру (проверь мотор/энкодер)");
            return;
        }

        // Встроенный регулятор скорости REV Hub: уставка в тиках/сек.
        motorPushka.setVelocity(appliedRPM * ticksPerRev / 60.0);
    }

    private void stopShooterWithFault(String reason) {
        motorPushka.setPower(0.0);
        motorPushkaIsOn = false;
        appliedRPM = 0.0;
        shooterLastMotionNs = 0;
        shooterFault = reason;
    }

    private void reportShooterEncoderTelemetry() {
        MotorConfigurationType motorType = motorPushka.getMotorType();
        double ticksPerRev = motorType.getTicksPerRev();
        double ticksPerSec = motorPushka.getVelocity();

        telemetry.addData("Пушка: конфиг (тики/об)", "%.2f", ticksPerRev);
        telemetry.addData("Пушка: конфиг (макс. RPM)", "%.1f", motorType.getMaxRPM());
        telemetry.addData("Пушка: лимит RPM", "%.1f", getShooterMaxRPM());
        telemetry.addData("Пушка: энкодер (тики)", motorPushka.getCurrentPosition());
        telemetry.addData("Пушка: скорость (тики/с)", "%.1f", ticksPerSec);

        if (Double.isFinite(ticksPerRev) && ticksPerRev > 0 && Double.isFinite(ticksPerSec)) {
            double measuredRPM = ticksPerSec * 60.0 / ticksPerRev;
            telemetry.addData("Пушка: RPM по конфигу", "%.1f", measuredRPM);
            if (!autoShootingMode) {
                telemetry.addData("Пушка: ошибка RPM", "%.1f", appliedRPM - measuredRPM);
            }
        } else {
            telemetry.addData("Пушка: RPM по конфигу", "Некорректные данные");
        }
        telemetry.addData("Пушка: состояние", motorPushkaIsOn ? "ВКЛ" : "ВЫКЛ");
        telemetry.addData("Пушка: регулятор", autoShootingMode ? "Открытый контур" : "PIDF REV Hub");
        if (!autoShootingMode) {
            telemetry.addData("Пушка: уставка RPM", "%.1f", targetRPM);
            telemetry.addData("Пушка: активная уставка RPM", "%.1f", appliedRPM);
            if (targetRPM > getShooterMaxRPM()) {
                telemetry.addData("Пушка: предупреждение", "Уставка выше лимита профиля мотора");
            }
        }
        if (shooterFault != null) {
            telemetry.addData("Пушка: ошибка", shooterFault);
        }
    }
    @Override
    public void stop() {
        if (motorPushka != null) {
            motorPushka.setPower(0.0);
        }
        if (tagLocator != null) {
            tagLocator.close();
        }
    }
}
