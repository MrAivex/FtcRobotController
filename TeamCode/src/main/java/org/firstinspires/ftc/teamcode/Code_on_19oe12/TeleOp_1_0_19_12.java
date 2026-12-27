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
    private double motorPushkaPower = 1.0;
    // === PID-РЕГУЛЯТОР ОБОРОТОВ ===
    private double targetRPM = 1150.0;      // целевые обороты (меняются dpad)
    private double currentRPM = 0.0;        // измеренные обороты
    private double actualPower = 0.0; // мощность, выдаваемая мотору
    // Компенсация просадки напряжения
    private static final double NOMINAL_VOLTAGE = 12.5;  // напряжение при полном заряде
    private com.qualcomm.robotcore.hardware.VoltageSensor voltageSensor = null;

    // Тиков на оборот вала мотора (для REV HD Hex 435 с редуктором 1:1 = 28,
    // для 5203 = 383.6, для 5202 = 480). УТОЧНИТЕ ПО ДАТАШИТУ ВАШЕГО МОТОРА!
    private static final double TICKS_PER_REV = 560;

    // Коэффициенты PID
    private static final double KP = 0.0003;
    private static final double KI = 0.00001;
    private static final double KD = 0.0001;
    private static final double I_LIMIT = 0.15;   // ограничение интеграла (anti-windup)

    private double integral = 0.0;
    private double lastError = 0.0;
    private long lastTimeNanos = 0;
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
        motorPushka.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);  // энкодер только для чтения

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

        // Компенсация просадки напряжения
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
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
                // При переходе в авто — сбрасываем ручные значения
                motorPushkaPower = 0.5;
                servoPushkaPosition = 2;  // середина
            }
        }
        backWasPressed = gamepad1.back;

        // === МОТОР И СЕРВА ПУШКИ ===
        if (gamepad1.b && !bWasPressed) {
            motorPushkaIsOn = !motorPushkaIsOn;
        }
        bWasPressed = gamepad1.b;

        if (autoShootingMode) {
            // АВТО-РЕЖИМ: мощность и угол по расстоянию до улья
            ShootingHint hint = hintCalculator.calculate(drive.localizer.getPose());
            autoPower = shootingProfile.getPower(hint.distanceToHive);
            autoServoPos = shootingProfile.getServoPosition(hint.distanceToHive);

            if (motorPushkaIsOn) {
                motorPushka.setPower(autoPower);
            } else {
                motorPushka.setPower(0.0);
            }
            servoPushka.setPosition(autoServoPos);
        } else {
            // РУЧНОЙ РЕЖИМ: как раньше
            if (motorPushkaIsOn) {
                motorPushka.setPower(motorPushkaPower);
            } else {
                motorPushka.setPower(0.0);
            }
            if (gamepad1.dpad_right && !dpadRightWasPressed) {
                motorPushkaPower = Math.min(1.0, motorPushkaPower + 0.05);
            }
            dpadRightWasPressed = gamepad1.dpad_right;
            if (gamepad1.dpad_left && !dpadLeftWasPressed) {
                motorPushkaPower = Math.max(0.0, motorPushkaPower - 0.05);
            }
            dpadLeftWasPressed = gamepad1.dpad_left;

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
            telemetry.addData("Ручная мощность", "%.2f", motorPushkaPower);
            telemetry.addData("Ручная серва", "%.2f", servoPushkaPosition * 0.25);
        }

        reportShooterEncoderTelemetry();
        telemetry.update();
    }
    /**
     * Диагностика перед включением PID: ничего не записывает в мотор.
     * RPM относится к выходному валу выбранного в Robot Configuration мотора.
     * Если фактическая модель не совпадает с конфигурацией, RPM неверны.
     */
    private void reportShooterEncoderTelemetry() {
        MotorConfigurationType motorType = motorPushka.getMotorType();
        double ticksPerRev = motorType.getTicksPerRev();
        double maxRpm = motorType.getMaxRPM();
        double ticksPerSec = motorPushka.getVelocity();

        telemetry.addData("Пушка: конфиг (тики/об)", "%.2f", ticksPerRev);
        telemetry.addData("Пушка: конфиг (макс. RPM)", "%.1f", maxRpm);
        telemetry.addData("Пушка: энкодер (тики)", motorPushka.getCurrentPosition());
        telemetry.addData("Пушка: скорость (тики/с)", "%.1f", ticksPerSec);

        if (Double.isFinite(ticksPerRev) && ticksPerRev > 0 && Double.isFinite(ticksPerSec)) {
            telemetry.addData("Пушка: RPM по конфигу", "%.1f",
                    Math.abs(ticksPerSec) * 60.0 / ticksPerRev);
        } else {
            telemetry.addData("Пушка: RPM по конфигу", "Некорректные данные");
        }
        telemetry.addData("Пушка: заданная мощность", "%.2f", motorPushka.getPower());
        telemetry.addData("Пушка: регулятор", "Открытый контур (PID не активирован)");
    }

    private double computePushkaPower() {
        double ticksPerSec = motorPushka.getVelocity();
        currentRPM = ticksPerSec * 60.0 / TICKS_PER_REV;
        double measuredRPM = Math.abs(currentRPM);
        double error = targetRPM - measuredRPM;

        long now = System.nanoTime();
        double dt = (lastTimeNanos == 0) ? 0.02 : (now - lastTimeNanos) / 1e9;
        lastTimeNanos = now;
        dt = Math.max(0.001, Math.min(0.1, dt));

        integral += error * dt;
        if (integral > I_LIMIT) integral = I_LIMIT;
        if (integral < -I_LIMIT) integral = -I_LIMIT;

        double derivative = (error - lastError) / dt;
        lastError = error;

        double feedforward = (targetRPM > 0) ? 0.35 : 0.0;
        double power = feedforward + KP * error + KI * integral + KD * derivative;

        // === КОМПЕНСАЦИЯ ПРОСАДКИ НАПРЯЖЕНИЯ ===
        double batteryVoltage = voltageSensor.getVoltage();
        if (batteryVoltage < 6.0) batteryVoltage = 6.0;  // защита от деления на 0
        double voltageCompensation = NOMINAL_VOLTAGE / batteryVoltage;
        power *= voltageCompensation;

        if (power < 0) power = 0;
        if (power > 1) power = 1;

        return power;
    }
    @Override
    public void stop() {
        if (tagLocator != null) {
            tagLocator.close();
        }
    }
}
