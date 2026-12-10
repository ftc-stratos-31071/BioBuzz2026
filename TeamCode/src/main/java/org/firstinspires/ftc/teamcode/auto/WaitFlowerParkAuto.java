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
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.util.Timing;
import java.util.concurrent.TimeUnit;
import org.firstinspires.ftc.teamcode.door.*;
import org.firstinspires.ftc.teamcode.intake.*;
import org.firstinspires.ftc.teamcode.localization.LocalizationSubsystem;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.ramp.*;
import org.firstinspires.ftc.teamcode.shooter.*;
import org.firstinspires.ftc.teamcode.transfer.*;
import org.firstinspires.ftc.teamcode.turret.*;

// wait for partner to tip, shoot preloads, pull the bottom flower, shoot, park
// setup: sideways against the bottom wall (same as Wait Shoot Park), turret facing forward
// INIT: dpad left/right = wait -/+ 1 s, dpad up/down = park top/bottom
@Configurable
@Autonomous(name = "Wait Flower Park", group = "Auto")
public class WaitFlowerParkAuto extends CommandOpMode {

    public static double START_X = 83.3, START_Y = 6.25;
    public static double UP_Y = 24; // move up this far before turning, so the corners clear the wall

    public static long WAIT_MS = 0;
    // everything after the wait takes about this long; used to cap the wait so the auto finishes in time
    public static long REST_OF_AUTO_MS = 14000;
    public static long SAFETY_MS = 1500;

    // goal cell {x, y} and rpm at each shooting spot
    public static double[] TARGET = {83, 59};
    public static double RPM_START = 3450;
    public static double RPM_FLOWER = 3300;

    public static long SPIN_UP_MS = 1500;
    public static long DOOR_OPEN_MS = 200;
    public static long FEED_MS = 2500;
    public static long RAMP_DOWN_MS = 500;
    public static long AFTER_PULL_MS = 1000;
    public static double FLOWER_IN_SPEED = 0.5;
    public static double FLOWER_PUSH_SPEED = 0.3;
    public static double FLOWER_PULL_SPEED = 0.3;
    // max time for the push in / back off moves (ms)
    public static long PUSH_MAX_MS = 1500;
    public static long PULL_MAX_MS = 2500;

    private long waitMs;
    private boolean parkTop = true;
    private boolean atStart = true; // picks the rpm: start spot vs flower spot

    private Follower follower;
    private Localizer localizer;
    private TurretSubsystem turret;
    private ShooterSubsystem shooter;

    @Override
    public void initialize() {
        Timing.Stopwatch timer = new Timing.Stopwatch(TimeUnit.MILLISECONDS);
        timer.start();

        AutoPaths paths = new AutoPaths(); // bottom flower + park spots are shared with Main Auto
        Constants.foresightConfig.maxPathSpeed.set(1.0); // start every run at full speed
        PoseFactory pf = PoseFactory.degrees();
        Pose start = pf.of(START_X, START_Y, 0);
        Pose up = pf.of(START_X, UP_Y, 0);
        waitMs = WAIT_MS;

        localizer = Constants.localizer(hardwareMap);
        follower = new Follower(localizer, Constants.drivetrain(hardwareMap), Constants.algorithm());
        follower.setPose(start);

        shooter = new ShooterSubsystem(hardwareMap, "shooterL", timer);
        if (shooter.isRunning()) shooter.toggleMotor();
        turret = new TurretSubsystem(hardwareMap, "turretRight", "turretLeft", "turretEncoder");
        RampSubsystem ramp = new RampSubsystem(hardwareMap, "ramp");
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap, "intake");
        DoorSubsystem door = new DoorSubsystem(hardwareMap, "door");
        TransferSubsystem transfer = new TransferSubsystem(hardwareMap, "transfer");
        door.close();

        schedule(new SequentialCommandGroup(
                new RampUpCommand(ramp),

                // 1. wait, then shoot preloads (flywheel spins up during the end of the wait)
                waitFor(() -> Math.max(0, waitMs - SPIN_UP_MS)),
                new ShootCommand(shooter), // flywheel on
                new WaitCommand(SPIN_UP_MS),
                shoot(door, transfer, intake),

                // 2. up off the wall, then turn to face the bottom flower
                new FollowPathCommand(follower, Paths.line(start, up).constant(up)),
                new FollowPathCommand(follower, Paths.line(up, paths.bottomBack).linear(up, paths.bottomBack)),
                new CommandBase() { @Override public boolean isFinished() { atStart = false; return true; } },

                // 3. pull the bottom flower, shoot
                pullFlower(paths.bottomToDrop(), paths.bottomPush(), paths.bottomOut(), ramp, intake, transfer),
                shoot(door, transfer, intake),

                // 4. park
                new ParkPathCommand(follower, paths, () -> parkTop),
                new ShootCommand(shooter) // flywheel off
        ));
    }

    private SequentialCommandGroup shoot(DoorSubsystem door, TransferSubsystem transfer, IntakeSubsystem intake) {
        return new SequentialCommandGroup(
                new DoorOpenCommand(door),
                new WaitCommand(DOOR_OPEN_MS),
                new TransferOnCommand(transfer, intake),
                new WaitCommand(FEED_MS),
                new TransferOffCommand(transfer, intake),
                new DoorCloseCommand(door)
        );
    }

    // drive to the drop spot, ramp down, push in with the ramp down, back off slowly to pull the balls, ramp up
    private SequentialCommandGroup pullFlower(Path toDrop, Path push, Path out, RampSubsystem ramp,
                                              IntakeSubsystem intake, TransferSubsystem transfer) {
        return new SequentialCommandGroup(
                new FollowPathCommand(follower, toDrop.with(Constants.foresightConfig.maxPathSpeed.at(FLOWER_IN_SPEED))),
                new RampDownCommand(ramp),
                new IntakeOnCommand(intake),
                new TransferAssistOnCommand(transfer),
                new WaitCommand(RAMP_DOWN_MS),
                // push can get blocked by the flower, so it gives up after PUSH_MAX_MS
                new com.seattlesolvers.solverslib.command.ParallelRaceGroup(
                        new FollowPathCommand(follower, push.with(Constants.foresightConfig.maxPathSpeed.at(FLOWER_PUSH_SPEED))),
                        new WaitCommand(PUSH_MAX_MS)),
                new com.seattlesolvers.solverslib.command.ParallelRaceGroup(
                        new FollowPathCommand(follower, out.with(Constants.foresightConfig.maxPathSpeed.at(FLOWER_PULL_SPEED))),
                        new WaitCommand(PULL_MAX_MS)),
                new WaitCommand(AFTER_PULL_MS),
                new RampUpCommand(ramp),
                new IntakeOffCommand(intake),
                new TransferAssistOffCommand(transfer)
        );
    }

    // wait decided when the step starts, so the INIT choice is used
    private CommandBase waitFor(java.util.function.LongSupplier ms) {
        return new CommandBase() {
            private long end;
            @Override public void initialize() { end = System.currentTimeMillis() + ms.getAsLong(); }
            @Override public boolean isFinished() { return System.currentTimeMillis() >= end; }
        };
    }

    private boolean lastLeft, lastRight;

    @Override
    public void initialize_loop() {
        long maxWait = 30000 - REST_OF_AUTO_MS - SAFETY_MS;
        if (gamepad1.dpad_right && !lastRight) waitMs = Math.min(maxWait, waitMs + 1000);
        if (gamepad1.dpad_left && !lastLeft) waitMs = Math.max(0, waitMs - 1000);
        lastRight = gamepad1.dpad_right;
        lastLeft = gamepad1.dpad_left;
        if (gamepad1.dpad_up) parkTop = true;
        if (gamepad1.dpad_down) parkTop = false;

        long firstShot = Math.max(waitMs, SPIN_UP_MS) + DOOR_OPEN_MS;
        telemetry.addData("WAIT", "%.1f s  (dpad left/right, max %.1f)", waitMs / 1000.0, maxWait / 1000.0);
        telemetry.addData("first shot at", "~%.1f s", firstShot / 1000.0);
        telemetry.addData("done at", "~%.1f s", (Math.max(waitMs, SPIN_UP_MS) + REST_OF_AUTO_MS - SPIN_UP_MS) / 1000.0);
        telemetry.addData("PARK", (parkTop ? "TOP" : "BOTTOM") + " of loading zone  (dpad up/down)");
        telemetry.update();
    }

    @Override
    public void run() {
        follower.update();
        aim();
        super.run();
    }

    private void aim() {
        Pose pose = localizer.pose();
        double bearing = Math.atan2(TARGET[1] - pose.y(), TARGET[0] - pose.x());
        turret.setAimAngleDeg(Math.toDegrees(LocalizationSubsystem.wrapRad(bearing - pose.heading())));
        shooter.setTargetRPM(atStart ? RPM_START : RPM_FLOWER);
    }
}
