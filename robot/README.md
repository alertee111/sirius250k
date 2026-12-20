# Код робота (NextFTC 1.1 + Pedro Pathing 2.1)

```
pedroPathing/
├── Constants.java        ← Pedro 2: FollowerConstants, MecanumConstants, PinpointConstants, createFollower()
├── RotatedLocalizer.java ← разворот «переда» на 180° поверх Pinpoint
└── Tuning.java           ← официальный тюнер Pedro 2 (опмод "Tuning")

robot/
├── Robot.java            ← NextFTC-подсистема: логика (прицел, шутер, подача) + все подсистемы
├── HardwareNames.java    ← имена устройств из конфигурации Driver Hub
├── subsystems/           ← NextFTC Subsystem, синглтоны X.INSTANCE; periodic() шлёт команды на железо
│   ├── Drivetrain        база через Pedro Follower (PedroComponent.follower())
│   ├── Intake, Shooter, Turret, Gate, PushArm
├── aiming/               ← AimMath, AimMode, GoalSelector, FieldSideDetector, FieldPoses
├── commands/             ← команды NextFTC для автономок
│   ├── Follow            езда по PathChain (прерывается при race/timeout, в отличие от FollowPath)
│   ├── FollowCommands    slow/fast/с триггерами/с таймаутом
│   ├── FollowCommandBuilder
│   └── RobotCommands     intake(), shoot(ms), setShooterEnabled() ...
├── opmodes/
│   ├── auto/             RobotAutoBase (NextFTCOpMode) + ShootThenPathAuto, ShortPathAuto, VisualizerAuto
│   ├── teleop/           SoloAdil (AdilTeleOp), AdilSoloTest
│   └── tests/            тесты для настройки — порядок ниже
└── util/                 control, math, hardware (Caching*), input (StickShaper, ButtonEvents), telemetry (PanelsDrawing)
```

## Порядок за цикл (NextFTCOpMode)

1. `PedroComponent` — `follower.update()` (одометрия + моторы базы)
2. `SubsystemComponent(Robot.INSTANCE)` — сначала логика `Robot.periodic()`, затем `periodic()` подсистем
3. `BindingsComponent` — кнопки
4. `onUpdate()` OpMode'а
5. `CommandManager` — команды; `BulkReadComponent` — сброс кэша

## Как добавить автономку

```java
@Autonomous(name = "MyAuto")
public class MyAuto extends RobotAutoBase {
    private final Pose start = FieldPoses.deg(50, 9, 180);
    private final Pose shoot = FieldPoses.deg(45, 120, 90);

    @Override protected Pose startPose() { return start; }

    @Override
    protected Command routine() {
        return new SequentialGroup(
                RobotCommands.shoot(2000),
                new Follow(line(start, shoot)),
                RobotCommands.shoot(2000),
                stopOpMode());
    }
}
```

## Настройка робота с нуля — по порядку

Каждый следующий шаг опирается на предыдущие, поэтому порядок важен.
Значения, изменённые в Panels, живут до перезапуска приложения — итог всегда переписывать в код.

| # | Опмод | Что настраивает | Куда записать |
|---|-------|-----------------|---------------|
| 1 | `DriveDirectionCheck` | направления моторов базы | `pedroPathing/Constants` |
| 2 | `PinpointOffsetFinder` | офсеты подов Pinpoint | `Constants.localizerConstants` |
| 3 | `OdometryCheck` | проверка: масштаб, офсеты, дрейф за матч | — (если плохо — шаг 2 / тип подов) |
| 4 | `Tuning` (Pedro) + `PathAccuracyTest` | скорости, замедления, PIDF езды по пути — подробно ниже | `pedroPathing/Constants` |
| 5 | `IntakeTest` | направления интейка и транспортёра | `Intake.initialize()` |
| 6 | `StopperTest` | позиции гейта (открыт/закрыт) | `Gate` |
| 7 | `PushArmTest` | позиции пушбэка (вверх/вниз) | `PushArm` |
| 8 | `TurretCalibration` | центр, направление, масштаб, пределы турели | `Turret` |
| 9 | `AimCheck` | ноль турели относительно одометрии | `AimMath.turretZeroOffsetDeg` |
| 10 | `ShooterAutoTune` | регулятор шутера swS / swV / swP (сам) | `Shooter` |
| 11 | `ShooterVelocityTest` | проверка: держит ли скорость, просадка от мяча | `Shooter`, `AdilTeleOp.feed*` |
| 12 | `ShooterLutTuner` | таблица «дистанция → скорость» | `Shooter.VELOCITY_BY_DISTANCE` |

`TurretForwardTest` — быстрая проверка, что турель стоит прямо (часть шага 8).

## Шаг 4 подробно: Pedro Pathing (опмод `Tuning`, группа Pedro Pathing)

Все числа пишутся в `pedroPathing/Constants.java`. В `Tuning` меню: стрелки — выбор, ✕/A — открыть.
Перед каждым замером — заряженная батарея (от неё зависят скорости).
`PathAccuracyTest` запускать **до** и **после** — он показывает промах в дюймах и градусах.

| # | Tuning → | Что делает | Куда записать |
|---|----------|------------|---------------|
| 0 | `PathAccuracyTest` (наш, режим 0) | исходная точность — запомнить цифры | — |
| 1 | Localization → **Localization Test** | ездишь руками, поза на поле должна совпадать с реальной | — (плохо → `OdometryCheck`, `PinpointOffsetFinder`) |
| 2 | Automatic → **Forward Velocity Tuner** | едет вперёд 72" на полной, меряет скорость | `driveConstants.xVelocity(...)` |
| 3 | Automatic → **Lateral Velocity Tuner** | то же боком | `driveConstants.yVelocity(...)` |
| 4 | Automatic → **Forward Zero Power Acceleration Tuner** | разгон и выбег без мощности | `followerConstants.forwardZeroPowerAcceleration(...)` (число отрицательное) |
| 5 | Automatic → **Lateral Zero Power Acceleration Tuner** | то же боком | `followerConstants.lateralZeroPowerAcceleration(...)` |
| 6 | Manual → **Translational Tuner** | держит точку; толкай робота **боком** — должен вернуться без раскачки | `translationalPIDFCoefficients(P, I, D, F)` |
| 7 | Manual → **Heading Tuner** | держит курс; поворачивай робота руками — должен вернуться | `headingPIDFCoefficients(P, I, D, F)` |
| 8 | Manual → **Drive Tuner** | едет вперёд-назад 40" — должен останавливаться в точке без перелёта | `drivePIDFCoefficients(P, I, D, T, F)` |
| 9 | Manual → **Centripetal Tuner** | едет по дуге — не должен выносить наружу/внутрь | `centripetalScaling(...)` |
| 10 | Tests → **Line / Triangle / Circle** | общая проверка | — |
| 11 | `PathAccuracyTest` режимы 0–3 | итог: < 1" и < 2° — хорошо | — |

Как крутить PIDF (шаги 6–9): значения меняются в Panels → Configurables → `Constants` прямо во время работы.
Увеличивай **P**, пока робот не начнёт раскачиваться, потом убавь на ~30%. Раскачка или перелёт → добавь **D**.
Остаётся постоянная ошибка → чуть **F**. Итог — переписать в `Constants.java`.

Localization → Forward / Lateral / Turn Tuner и Offsets Tuner для Pinpoint не нужны: масштаб считает сам Pinpoint
(проверка — `OdometryCheck`), офсеты — наш `PinpointOffsetFinder`.
Automatic → Predictive Braking Tuner — по желанию, замена drive PIDF:
`followerConstants.predictiveBrakingCoefficients(new PredictiveBrakingCoefficients(P, kLinearBraking, kQuadraticFriction))`.
Без необходимости не включать — сначала добейся хорошего результата с Drive Tuner.

Сейчас в `Constants` скорости и замедления **скопированы из старого Pedro 3**, а PIDF — стартовые.
После новых офсетов Pinpoint стоит пройти шаги 2–9 заново.
Шаги 1–3 и 8–9 переделывать после любой переборки базы или турели. Шаги 10–12 — после замены маховика/моторов шутера.

## Где что настраивать (Panels → Configurables, http://192.168.43.1:8001)

| Что                          | Класс          |
|------------------------------|----------------|
| регулятор шутера, допуск     | `Shooter`      |
| калибровка турели            | `Turret`       |
| позиции гейта / пушбэка      | `Gate`, `PushArm` |
| медленный режим, поворот     | `Drivetrain`   |
| мощности интейка, задержка подачи, скорости шутера | `Robot` |
| упреждение при стрельбе на ходу | `AimMath`   |
| PIDF езды по пути            | `pedroPathing/Constants` (+ опмод Tuning) |

FTC Dashboard больше не используется — все `@Config` заменены на `@Configurable` (Panels).
