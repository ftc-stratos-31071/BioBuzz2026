package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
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

// preloads -> right flower -> bottom flower -> park. works on red too (mirrored start)
// setup: sideways against the top wall, turret turned 90 deg right
@Configurable
@Autonomous(name = "Main Auto BLUE", group = "Auto")
public class MainAuto extends CommandOpMode {

    // goal cells {x, y}
    public static double[] TARGET_LOW_Y = {56, 55};   // cell on the low-y half (from CAD), 55
    public static double[] TARGET_HIGH_Y = {56, 89};  // cell on the high-y half (from CAD), 85
    public static double SPLIT_Y = 72;

    public static double RPM_HIGH_Y = 3450;
    public static double RPM_LOW_Y = 3300;

    // waits (ms)
    public static long DOOR_OPEN_MS = 200;
    public static long SPIN_UP_MS = 1500;
    public static long SETTLE_MS = 500;
    public static long FEED_MS = 2500;
    public static long INTAKE_MS = 1500;
    public static long RAMP_DOWN_MS = 500;
    public static long AFTER_PULL_MS = 1000;

    // flower speeds (0-1)
    public static double FLOWER_IN_SPEED = 0.5;
    public static double FLOWER_PUSH_SPEED = 0.3;
    public static double FLOWER_PULL_SPEED = 0.3;
    // max time for the push in / back off moves (ms)
    public static long PUSH_MAX_MS = 1500;
    public static long PULL_MAX_MS = 2500;

    public static double TURRET_START_DEG = -92;
    // turret aim correction in degrees (+ = left, - = right)
    public static double AIM_OFFSET_DEG = 0;

    private boolean parkTop = true;

    private RampSubsystem rampSub;
    private AutoPaths pathsRef;
    private double creepReachedX = Double.NaN;
    private Follower follower;
    private Localizer localizer;
    private TurretSubsystem turret;
    private ShooterSubsystem shooter;

    @Override
    public void initialize() {
        Timing.Stopwatch timer = new Timing.Stopwatch(TimeUnit.MILLISECONDS);
        timer.start();

        AutoPaths paths = new AutoPaths();
        pathsRef = paths;
        // speed caps from the flower moves can stick around between runs: start every run at full speed
        Constants.foresightConfig.maxPathSpeed.set(1.0);

        localizer = Constants.localizer(hardwareMap);
        follower = new Follower(localizer, Constants.drivetrain(hardwareMap), Constants.algorithm());
        follower.setPose(paths.start);

        shooter = new ShooterSubsystem(hardwareMap, "shooterL", timer);
        if (shooter.isRunning()) shooter.toggleMotor();
        turret = new TurretSubsystem(hardwareMap, "turretRight", "turretLeft", "turretEncoder");
        turret.setStartAngleDeg(TURRET_START_DEG);
        RampSubsystem ramp = new RampSubsystem(hardwareMap, "ramp");
        rampSub = ramp;
        ramp.setRamp(true); // ramp starts up
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap, "intake");
        DoorSubsystem door = new DoorSubsystem(hardwareMap, "door");
        TransferSubsystem transfer = new TransferSubsystem(hardwareMap, "transfer");
        door.close();

        SequentialCommandGroup mainAuto = new SequentialCommandGroup(
                // 1. preloads
                new SetTurretAngleCommand(turret, (int) TURRET_START_DEG),
                new SetRPMCommand(shooter, 3340),
                new ShootCommand(shooter), // flywheel on
                new WaitCommand(SPIN_UP_MS),
                new DoorOpenCommand(door),
                new WaitCommand(DOOR_OPEN_MS),
                new TransferOnCommand(transfer, intake),
                new WaitCommand(FEED_MS),
                new TransferOffCommand(transfer, intake),
                new DoorCloseCommand(door),
//
//                // 2. right flower
                new FollowPathCommand(follower, paths.path1()),
                pullFlower(paths.rightToDrop(), paths.rightPush(), paths.rightOut(), ramp, intake, transfer),
//
                // 3. drive to bottom flower, shoot
                new SetTurretAngleCommand(turret, -179),
                new FollowPathCommand(follower, paths.path2()),
                new WaitCommand(SETTLE_MS), // let the flywheel settle at the new rpm and the turret aim
                new DoorOpenCommand(door),
                new WaitCommand(DOOR_OPEN_MS),
                new SetRPMCommand(shooter, 3250),
                new TransferOnCommand(transfer, intake),
                new WaitCommand(FEED_MS),
                new TransferOffCommand(transfer, intake),
                new DoorCloseCommand(door),
//
                // 4. bottom flower
                pullFlower(paths.bottomToDrop(), paths.bottomPush(), paths.bottomOut(), ramp, intake, transfer),
//
                // 5. shoot
                new SetRPMCommand(shooter, 3200),
                new WaitCommand(SPIN_UP_MS),
                new DoorOpenCommand(door),
                new WaitCommand(DOOR_OPEN_MS),
                new TransferOnCommand(transfer, intake),
                new WaitCommand(FEED_MS),
                new TransferOffCommand(transfer, intake),
                new DoorCloseCommand(door),
//
                // 6. park
                new FollowPathCommand(follower, paths.path3(true))
//                new ParkPathCommand(follower, paths, () -> parkTop)
        );

        schedule(new SequentialCommandGroup(
                mainAuto,
                new ShootCommand(shooter) // flywheel off
        ));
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
                new com.seattlesolvers.solverslib.command.InstantCommand(() -> creepReachedX = localizer.pose().x()),
                new WaitCommand(FEED_MS),
                new com.seattlesolvers.solverslib.command.ParallelRaceGroup(
                        new FollowPathCommand(follower, out.with(Constants.foresightConfig.maxPathSpeed.at(FLOWER_PULL_SPEED))),
                        new WaitCommand(PULL_MAX_MS)),
                new WaitCommand(AFTER_PULL_MS),
                new RampUpCommand(ramp),
                new IntakeOffCommand(intake),
                new TransferAssistOffCommand(transfer)
        );
    }

    // INIT: dpad up/down picks the park spot
    @Override
    public void initialize_loop() {
        rampSub.setRamp(true); // keep sending ramp up during INIT
//        if (gamepad1.dpad_up) parkTop = true;
//        if (gamepad1.dpad_down) parkTop = false;
//        telemetry.addData("PARK", parkTop ? "TOP of loading zone" : "BOTTOM of loading zone");
//        telemetry.addData("change", "dpad up = top, dpad down = bottom");
//        telemetry.update();
    }

    @Override
    public void run() {
//        telemetry.addData("drop / close (in)", AutoPaths.FLOWER_DROP_IN + " / " + AutoPaths.FLOWER_CLOSE_IN);
//        telemetry.addData("push target x", pathsRef.rightClose.x());
//        telemetry.addData("push reached x", creepReachedX);
//        telemetry.addData("x now", localizer.pose().x());
//        telemetry.update();
        follower.update();
//        aim();
        super.run();
    }

//    private void aim() {
//        Pose pose = localizer.pose();
//        boolean highY = pose.y() > SPLIT_Y;
//        double[] target = highY ? TARGET_HIGH_Y : TARGET_LOW_Y;
//
//        double bearing = Math.atan2(target[1] - pose.y(), target[0] - pose.x());
//        double relative = LocalizationSubsystem.wrapRad(bearing - pose.heading());
//
//        turret.setAimAngleDeg(Math.toDegrees(relative) + AIM_OFFSET_DEG);
//        shooter.setTargetRPM(highY ? RPM_HIGH_Y : RPM_LOW_Y);
//
//        PanelsTelemetry.INSTANCE.getTelemetry().addData("auto x", pose.x());
//        PanelsTelemetry.INSTANCE.getTelemetry().addData("auto y", pose.y());
//        PanelsTelemetry.INSTANCE.getTelemetry().addData("auto heading", Math.toDegrees(pose.heading()));
//        PanelsTelemetry.INSTANCE.getTelemetry().addData("turret target", turret.getTargetAngleDeg());
//        PanelsTelemetry.INSTANCE.getTelemetry().addData("turret angle", turret.getAngleDeg());
//        PanelsTelemetry.INSTANCE.getTelemetry().addData("turret raw angle", TurretSubsystem.rawAngleDeg);
//        PanelsTelemetry.INSTANCE.getTelemetry().update();
//    }
}