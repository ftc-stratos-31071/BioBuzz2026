package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.util.Timing;
import java.util.concurrent.TimeUnit;
import org.firstinspires.ftc.teamcode.door.*;
import org.firstinspires.ftc.teamcode.intake.*;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.shooter.*;
import org.firstinspires.ftc.teamcode.transfer.*;
import org.firstinspires.ftc.teamcode.turret.*;

// wait for partner to tip, shoot preloads, park. setup: sideways against the bottom wall
// INIT: dpad left/right = wait -/+ 1 s, dpad up/down = park top/bottom
@Configurable
@Autonomous(name = "Wait Shoot Park", group = "Auto")
public class WaitShootParkAuto extends CommandOpMode {

    public static double START_X = 83.3, START_Y = 6.25, START_HEADING = 0;
    public static double PARK_X = 129, PARK_HEADING = 0;
    public static double PARK_TOP_Y = 36;    // above ~38 gets close to the hive
    public static double PARK_BOTTOM_Y = 26;

    // fixed aim (turret: + = left)
    public static double TURRET_DEG = 90;
    public static double RPM = 3450;

    public static long WAIT_MS = 500;
    public static long SPIN_UP_MS = 1500;
    public static long DOOR_OPEN_MS = 200;
    public static long FEED_MS = 2500;

    private long waitMs;
    private boolean parkTop = true;

    private Follower follower;
    private Localizer localizer;
    private TurretSubsystem turret;
    private ShooterSubsystem shooter;

    @Override
    public void initialize() {
        Timing.Stopwatch timer = new Timing.Stopwatch(TimeUnit.MILLISECONDS);
        timer.start();

        PoseFactory pf = PoseFactory.degrees();
        Pose start = pf.of(START_X, START_Y, START_HEADING);
        waitMs = WAIT_MS;

        localizer = Constants.localizer(hardwareMap);
        follower = new Follower(localizer, Constants.drivetrain(hardwareMap), Constants.algorithm());
        follower.setPose(start);

        shooter = new ShooterSubsystem(hardwareMap, "shooterL", timer);
        if (shooter.isRunning()) shooter.toggleMotor();
        turret = new TurretSubsystem(hardwareMap, "turretRight", "turretLeft", "turretEncoder");
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap, "intake");
        DoorSubsystem door = new DoorSubsystem(hardwareMap, "door");
        TransferSubsystem transfer = new TransferSubsystem(hardwareMap, "transfer");
        door.close();

        schedule(new SequentialCommandGroup(
                // 1. wait
                waitFor(() -> Math.max(0, waitMs - SPIN_UP_MS)),
                new ShootCommand(shooter), // flywheel on
                new WaitCommand(SPIN_UP_MS),

                // 2. shoot
                new DoorOpenCommand(door),
                new WaitCommand(DOOR_OPEN_MS),
                new TransferOnCommand(transfer, intake),
                new WaitCommand(FEED_MS),
                new TransferOffCommand(transfer, intake),
                new DoorCloseCommand(door),
                new ShootCommand(shooter), // flywheel off

                // 3. park: up, then right
                followLater(() -> {
                    Pose up = pf.of(START_X, parkY(), PARK_HEADING);
                    return Paths.line(start, up).linear(start, up);
                }),
                followLater(() -> {
                    Pose up = pf.of(START_X, parkY(), PARK_HEADING);
                    Pose park = pf.of(PARK_X, parkY(), PARK_HEADING);
                    return Paths.line(up, park).linear(up, park);
                })
        ));
    }

    private double parkY() {
        return parkTop ? PARK_TOP_Y : PARK_BOTTOM_Y;
    }

    private boolean lastLeft, lastRight;

    @Override
    public void initialize_loop() {
        if (gamepad1.dpad_right && !lastRight) waitMs += 1000;
        if (gamepad1.dpad_left && !lastLeft) waitMs = Math.max(0, waitMs - 1000);
        lastRight = gamepad1.dpad_right;
        lastLeft = gamepad1.dpad_left;
        if (gamepad1.dpad_up) parkTop = true;
        if (gamepad1.dpad_down) parkTop = false;

        telemetry.addData("WAIT", "%.1f s  (dpad left/right)", waitMs / 1000.0);
        telemetry.addData("PARK", (parkTop ? "TOP" : "BOTTOM") + " of loading zone  (dpad up/down)");
        telemetry.update();
    }

    // wait/path decided when the step starts, so the INIT choice is used
    private CommandBase waitFor(java.util.function.LongSupplier ms) {
        return new CommandBase() {
            private long end;
            @Override public void initialize() { end = System.currentTimeMillis() + ms.getAsLong(); }
            @Override public boolean isFinished() { return System.currentTimeMillis() >= end; }
        };
    }

    private CommandBase followLater(java.util.function.Supplier<com.pedropathing.paths.Path> path) {
        return new CommandBase() {
            @Override public void initialize() { follower.follow(path.get()); }
            @Override public boolean isFinished() { return follower.atParametricEnd(); }
        };
    }

    @Override
    public void run() {
        follower.update();
        aim();
        super.run();
    }

    private void aim() {
        turret.setAimAngleDeg(TURRET_DEG);
        shooter.setTargetRPM(RPM);
    }
}
