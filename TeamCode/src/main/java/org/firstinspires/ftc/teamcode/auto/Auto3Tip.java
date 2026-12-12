package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelRaceGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.util.Timing;
import java.util.concurrent.TimeUnit;
import java.util.function.Supplier;
import org.firstinspires.ftc.teamcode.door.*;
import org.firstinspires.ftc.teamcode.intake.*;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.ramp.*;
import org.firstinspires.ftc.teamcode.shooter.*;
import org.firstinspires.ftc.teamcode.transfer.*;
import org.firstinspires.ftc.teamcode.turret.*;

// 3 TIP AUTO. Order (follows the path names in AutoPaths3Tip, and each path starts where the last one ends):
//   1. shoot the preloads from the start spot
//   2. corner intake           (paths.intakecorner)
//   3. drive to spot 2, shoot  (paths.shot2)
//   4. drive to spot 3, shoot  (paths.shot3)
//   5. flower intake 1         (paths.intakeflower)
//   6. drive to the start spot, shoot   (paths.shot4)
//   7. flower intake 2         (paths.intakeflower2)
//   8. drive to the start spot, shoot   (paths.shot5)
//   9. park                    (paths.park)
// setup: robot at the START pose below, turret at TURRET_START_DEG.
//
// HOW TO TUNE: everything you would want to change is a constant in the sections right below. Values are read when you
// press INIT, so after changing one in Panels, press INIT again. The "step" and "auto time" lines on the Driver Station
// show where the auto is and how much of the 30 s it has used.
@Configurable
@Autonomous(name = "Auto 3 Tip", group = "Auto")
public class Auto3Tip extends CommandOpMode {

    // =====================================================================================================
    // 1. START
    // =====================================================================================================
    // Where the robot starts, in field inches / degrees. These MUST match `start` in AutoPaths3Tip (56, 5, 90). That
    // file's poses are private, so they can't be read from here: if you move the start in Pedro, change it here too.
    public static double START_X = 56;
    public static double START_Y = 5;
    public static double START_HEADING_DEG = 90;

    // Where the turret physically points when the auto starts (0 = front, + = left, - = right).
    // It needs to be within about 60 deg of this for the turret's encoder to start with the right turn count.
    public static double TURRET_START_DEG = 0;

    // =====================================================================================================
    // 2. SHOTS: turret angle (deg, 0 = front, + = left, - = right), flywheel rpm and waits for each shot
    //    The defaults were computed from your ShotCalculator targets and the pose each shot is fired from,
    //    so they are a starting point: check them on the field and adjust.
    // =====================================================================================================
    // How long the door stays open before the transfer starts, for every shot (ms)
    public static long DOOR_OPEN_MS = 200;

    // ---- Shot 1: preloads, fired from the start spot ----
    public static double SHOT1_TURRET_DEG = 0;
    public static int SHOT1_RPM = 3480;
    public static long SHOT1_SPIN_UP_MS = 1500;   // flywheel starts from 0, so this one waits longer
    public static long SHOT1_FEED_MS = 2000;      // how long the transfer runs to fire the balls

    // ---- Shot 2: after the corner intake, first spot (36, 120) ----
    public static double SHOT2_TURRET_DEG = -148;
    public static int SHOT2_RPM = 3250;
    public static long SHOT2_SETTLE_MS = 500;     // wait after arriving so the turret and flywheel settle
    public static long SHOT2_FEED_MS = 2000;

    // ---- Shot 3: second spot (36, 132), just up the wall from shot 2 ----
    public static double SHOT3_TURRET_DEG = -155;
    public static int SHOT3_RPM = 3440;
    public static long SHOT3_SETTLE_MS = 300;
    public static long SHOT3_FEED_MS = 2000;

    // ---- Shot 4: back at the start spot after flower intake 1 ----
    // NOTE: the turret swings from about -155 (shot 3) to +91 here, about 246 deg through the front. That is the move most
    // likely to lose the encoder turn count if it is going to happen.
    public static double SHOT4_TURRET_DEG = 91;
    public static int SHOT4_RPM = 3500;
    public static long SHOT4_SETTLE_MS = 500;
    public static long SHOT4_FEED_MS = 2000;

    // ---- Shot 5: back at the start spot after flower intake 2 ----
    public static double SHOT5_TURRET_DEG = 91;
    public static int SHOT5_RPM = 3500;
    public static long SHOT5_SETTLE_MS = 500;
    public static long SHOT5_FEED_MS = 2000;

    // =====================================================================================================
    // 3. INTAKE LEGS: drive speed (0-1), whether the ramp goes down, and how long to keep intaking after arriving (ms)
    // =====================================================================================================
    // how long to wait after lowering the ramp before driving (ms)
    public static long RAMP_DOWN_MS = 500;

    // ---- Corner intake: start spot -> corner (10, 5) ----
    public static double CORNER_SPEED = 0.6;
    public static boolean CORNER_RAMP_DOWN = false;
    public static long CORNER_AFTER_MS = 500;

    // ---- Flower intake 1: (36, 132) -> (47, 132) ----
    public static double FLOWER1_SPEED = 0.5;
    public static boolean FLOWER1_RAMP_DOWN = true;
    public static long FLOWER1_AFTER_MS = 500;

    // ---- Flower intake 2: start spot -> (10, 47) ----
    public static double FLOWER2_SPEED = 0.6;
    public static boolean FLOWER2_RAMP_DOWN = true;
    public static long FLOWER2_AFTER_MS = 500;

    // =====================================================================================================
    // 4. TIME LIMIT: this auto is long, so it can cut itself off and park
    // =====================================================================================================
    // If the shooting routine is still running this many ms after START, it is stopped (door closed, intake/transfer off,
    // ramp up) and the robot drives to the park spot from wherever it is. 0 = never cut off.
    public static long PARK_DEADLINE_MS = 26000;
    // Park spot used ONLY by the cut-off. Must match `park` in AutoPaths3Tip (4, 100, 90). On a normal finish the
    // park path from AutoPaths3Tip is used instead.
    public static double PARK_X = 4;
    public static double PARK_Y = 100;
    public static double PARK_HEADING_DEG = 90;

    // =====================================================================================================
    // code below: you shouldn't need to change anything past this line
    // =====================================================================================================
    private RampSubsystem rampSub;
    private Follower follower;
    private Localizer localizer;
    private TurretSubsystem turret;
    private double turretTargetDeg;   // sent to the turret every loop, like teleop
    private String step = "init";     // shown on the Driver Station
    private boolean cutOff = false;   // set if the time limit stopped the routine
    private final Timing.Stopwatch autoTimer = new Timing.Stopwatch(TimeUnit.MILLISECONDS);
    private boolean started = false;

    @Override
    public void initialize() {
        Timing.Stopwatch timer = new Timing.Stopwatch(TimeUnit.MILLISECONDS);
        timer.start();

        AutoPaths3Tip paths = new AutoPaths3Tip();
        Constants.foresightConfig.maxPathSpeed.set(1.0); // speed caps can stick around between runs: start at full speed

        localizer = Constants.localizer(hardwareMap);
        follower = new Follower(localizer, Constants.drivetrain(hardwareMap), Constants.algorithm());
        follower.setPose(PoseFactory.degrees().of(START_X, START_Y, START_HEADING_DEG));

        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap, "shooterL", timer);
        if (shooter.isRunning()) shooter.toggleMotor(); // make sure it starts off (it's static)
        turret = new TurretSubsystem(hardwareMap, "turretRight", "turretLeft", "turretEncoder");
        turret.setStartAngleDeg(TURRET_START_DEG);
        turretTargetDeg = SHOT1_TURRET_DEG;
        RampSubsystem ramp = new RampSubsystem(hardwareMap, "ramp");
        rampSub = ramp;
        ramp.setRamp(true); // ramp starts up
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap, "intake");
        DoorSubsystem door = new DoorSubsystem(hardwareMap, "door");
        TransferSubsystem transfer = new TransferSubsystem(hardwareMap, "transfer");
        door.close();

        SequentialCommandGroup routine = new SequentialCommandGroup(
                // 1. preloads from the start spot
                label("1 preload shot"),
                new SetRPMCommand(shooter, SHOT1_RPM),
                new ShootCommand(shooter), // flywheel on
                new WaitCommand(SHOT1_SPIN_UP_MS),
                shoot(SHOT1_FEED_MS, door, transfer, intake),

                // 2. corner intake
                label("2 corner intake"),
                intakeLeg(paths.intakecorner(), CORNER_SPEED, CORNER_RAMP_DOWN, CORNER_AFTER_MS, ramp, intake, transfer),

                // 3. spot 2: turret + rpm are set before driving so they are ready on arrival
                driveAndShoot("3 shot 2", paths.shot2(), SHOT2_TURRET_DEG, SHOT2_RPM, SHOT2_SETTLE_MS, SHOT2_FEED_MS,
                        shooter, door, transfer, intake),

                // 4. spot 3
                driveAndShoot("4 shot 3", paths.shot3(), SHOT3_TURRET_DEG, SHOT3_RPM, SHOT3_SETTLE_MS, SHOT3_FEED_MS,
                        shooter, door, transfer, intake),

                // 5. flower intake 1
                label("5 flower intake 1"),
                intakeLeg(paths.intakeflower(), FLOWER1_SPEED, FLOWER1_RAMP_DOWN, FLOWER1_AFTER_MS, ramp, intake, transfer),

                // 6. back to the start spot
                driveAndShoot("6 shot 4", paths.shot4(), SHOT4_TURRET_DEG, SHOT4_RPM, SHOT4_SETTLE_MS, SHOT4_FEED_MS,
                        shooter, door, transfer, intake),

                // 7. flower intake 2
                label("7 flower intake 2"),
                intakeLeg(paths.intakeflower2(), FLOWER2_SPEED, FLOWER2_RAMP_DOWN, FLOWER2_AFTER_MS, ramp, intake, transfer),

                // 8. back to the start spot again
                driveAndShoot("8 shot 5", paths.shot5(), SHOT5_TURRET_DEG, SHOT5_RPM, SHOT5_SETTLE_MS, SHOT5_FEED_MS,
                        shooter, door, transfer, intake)
        );

        // everything that has to be put back to a safe state if the routine is cut off mid-step
        InstantCommand safeState = new InstantCommand(() -> {
            door.close();
            transfer.setTransfer(false);
            transfer.setTransferAssist(false);
            intake.setIntake(false);
            ramp.setRamp(true);
            Constants.foresightConfig.maxPathSpeed.set(1.0);
        });

        if (PARK_DEADLINE_MS > 0) {
            schedule(new SequentialCommandGroup(
                    // lets START happen first, so the deadline timer below starts at START and not at INIT
                    new InstantCommand(() -> {}),
                    new ParallelRaceGroup(
                            routine,
                            new SequentialCommandGroup(
                                    new WaitCommand(PARK_DEADLINE_MS),
                                    new InstantCommand(() -> cutOff = true))),
                    safeState,
                    // normal finish: your Pedro park path. cut off: a straight line from wherever we are
                    new FollowLaterCommand(follower, () -> cutOff ? parkFromHere() : paths.park()),
                    new ShootCommand(shooter) // flywheel off
            ));
        } else {
            schedule(new SequentialCommandGroup(
                    routine,
                    safeState,
                    new FollowPathCommand(follower, paths.park()),
                    new ShootCommand(shooter) // flywheel off
            ));
        }
    }

    // shows the current step on the Driver Station
    private InstantCommand label(String name) {
        return new InstantCommand(() -> step = name);
    }

    // open the door, run the transfer for feedMs to fire the balls, close the door
    private SequentialCommandGroup shoot(long feedMs, DoorSubsystem door, TransferSubsystem transfer, IntakeSubsystem intake) {
        return new SequentialCommandGroup(
                new DoorOpenCommand(door),
                new WaitCommand(DOOR_OPEN_MS),
                new TransferOnCommand(transfer, intake),
                new WaitCommand(feedMs),
                new TransferOffCommand(transfer, intake),
                new DoorCloseCommand(door)
        );
    }

    // set the turret angle and rpm for this shot, drive to the spot, let everything settle, shoot
    private SequentialCommandGroup driveAndShoot(String name, Path path, double turretDeg, int rpm, long settleMs, long feedMs,
                                                 ShooterSubsystem shooter, DoorSubsystem door,
                                                 TransferSubsystem transfer, IntakeSubsystem intake) {
        return new SequentialCommandGroup(
                label(name),
                new InstantCommand(() -> turretTargetDeg = turretDeg),
                new SetRPMCommand(shooter, rpm),
                new FollowPathCommand(follower, path),
                new WaitCommand(settleMs),
                shoot(feedMs, door, transfer, intake)
        );
    }

    // [ramp down] -> intake on -> drive the path slowly -> keep intaking a moment -> intake off -> ramp up, full speed again
    private SequentialCommandGroup intakeLeg(Path path, double speed, boolean rampDown, long afterMs,
                                             RampSubsystem ramp, IntakeSubsystem intake, TransferSubsystem transfer) {
        return new SequentialCommandGroup(
                new InstantCommand(() -> { if (rampDown) ramp.setRamp(false); }),
                new WaitCommand(rampDown ? RAMP_DOWN_MS : 0),
                new IntakeOnCommand(intake),
                new TransferAssistOnCommand(transfer),
                new FollowPathCommand(follower, path.with(Constants.foresightConfig.maxPathSpeed.at(speed))),
                new WaitCommand(afterMs),
                new IntakeOffCommand(intake),
                new TransferAssistOffCommand(transfer),
                new InstantCommand(() -> {
                    ramp.setRamp(true);
                    Constants.foresightConfig.maxPathSpeed.set(1.0); // back to full speed
                })
        );
    }

    // straight line from the current pose to the park spot (only used after the time limit cut the routine off)
    private Path parkFromHere() {
        Pose from = localizer.pose();
        Pose to = PoseFactory.degrees().of(PARK_X, PARK_Y, PARK_HEADING_DEG);
        return Paths.line(from, to).linear(from, to);
    }

    // like FollowPathCommand, but the path is built when the command starts (so it can depend on what happened before)
    private static class FollowLaterCommand extends CommandBase {
        private final Follower follower;
        private final Supplier<Path> pathSupplier;

        FollowLaterCommand(Follower f, Supplier<Path> supplier) {
            follower = f;
            pathSupplier = supplier;
        }

        @Override
        public void initialize() {
            follower.follow(pathSupplier.get());
        }

        @Override
        public boolean isFinished() {
            return follower.atParametricEnd();
        }
    }

    @Override
    public void initialize_loop() {
        rampSub.setRamp(true); // keep sending ramp up during INIT
    }

    @Override
    public void run() {
        if (!started) {
            autoTimer.start();
            started = true;
        }
        follower.update();
        turret.setAimAngleDeg(turretTargetDeg); // every loop so the turret's startup reset can't wipe it
        super.run();
        Pose pose = localizer.pose();
        telemetry.addData("step", step);
        telemetry.addData("auto time (s)", autoTimer.elapsedTime() / 1000.0);
        telemetry.addData("x / y / heading", pose.x() + " / " + pose.y() + " / " + Math.toDegrees(pose.heading()));
        telemetry.addData("turret target", turret.getTargetAngleDeg());
        telemetry.addData("turret angle", turret.getAngleDeg());
        telemetry.addData("cut off by time limit", cutOff);
        telemetry.update();
    }
}