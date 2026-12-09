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

// BLUE auto (works on red too, mirrored start): shoot preloads -> right flower (pull) -> bottom flower (shoot, pull, shoot) -> park
// robot starts sideways against the top wall (start pose in AutoPaths), intake facing right, turret turned 90 deg right (at the goal)
@Configurable
@Autonomous(name = "Main Auto BLUE", group = "Auto")
public class MainAutoBlue extends CommandOpMode {

    // blue hive cells in Pedro field coords {x, y} (red CAD cells mirrored across x = 72) - check these
    public static double[] TARGET_HIGH_Y = {83, 89};
    public static double[] TARGET_LOW_Y = {83, 59};
    public static double SPLIT_Y = 72;

    // flywheel rpm for each half (from the rpm table at those distances)
    public static double RPM_HIGH_Y = 3360;
    public static double RPM_LOW_Y = 3300;

    // waits (ms)
    public static long DOOR_OPEN_MS = 200; // same wait as teleop before feeding
    public static long SPIN_UP_MS = 1500;
    public static long FEED_MS = 2500;
    public static long INTAKE_MS = 1500;
    public static long RAMP_DOWN_MS = 500;  // let the ramp drop onto the flower before backing off
    public static long AFTER_PULL_MS = 1000; // keep intaking after backing off

    // speeds at the flowers (fraction of top speed, lower = slower)
    public static double FLOWER_IN_SPEED = 0.5;
    public static double FLOWER_PULL_SPEED = 0.3;

    // turret starts already pointed at the goal: 90 deg to the right
    public static double TURRET_START_DEG = -90;

    // park spot, picked with the dpad during INIT (up = top of loading zone, down = bottom)
    private boolean parkTop = true;

    private Follower follower;
    private Localizer localizer;
    private TurretSubsystem turret;
    private ShooterSubsystem shooter;

    @Override
    public void initialize() {
        Timing.Stopwatch timer = new Timing.Stopwatch(TimeUnit.MILLISECONDS);
        timer.start();

        AutoPaths paths = new AutoPaths();

        // PEDRO
        localizer = Constants.localizer(hardwareMap);
        follower = new Follower(localizer, Constants.drivetrain(hardwareMap), Constants.algorithm());
        follower.setPose(paths.start);

        // SUBSYSTEMS
        shooter = new ShooterSubsystem(hardwareMap, "shooterL", timer);
        if (shooter.isRunning()) shooter.toggleMotor(); // make sure it starts off (it's static)
        turret = new TurretSubsystem(hardwareMap, "turretRight", "turretLeft", "turretEncoder");
        turret.setStartAngleDeg(TURRET_START_DEG);
        RampSubsystem ramp = new RampSubsystem(hardwareMap, "ramp");
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap, "intake");
        DoorSubsystem door = new DoorSubsystem(hardwareMap, "door");
        TransferSubsystem transfer = new TransferSubsystem(hardwareMap, "transfer");
        door.close();

        SequentialCommandGroup mainAuto = new SequentialCommandGroup(
                // 1. shoot the 4 preloads
                // robot doesn't move, the turret turns to aim
                new ShootCommand(shooter), // flywheel on
                new WaitCommand(SPIN_UP_MS),
                new DoorOpenCommand(door),
                new WaitCommand(DOOR_OPEN_MS),
                new TransferOnCommand(transfer, intake),
                new RampUpCommand(ramp),
                new WaitCommand(FEED_MS),
                new TransferOffCommand(transfer, intake),
                new DoorCloseCommand(door),

                // 2. right-wall flower: drive in, ramp down, back off slowly to pull the balls
                new FollowPathCommand(follower, paths.path1()),
                pullFlower(paths.rightIn(), paths.rightOut(), ramp, intake, transfer),

                // 3. drive to the bottom flower and shoot the right flower's balls
                new FollowPathCommand(follower, paths.path2()),
                new DoorOpenCommand(door),
                new WaitCommand(DOOR_OPEN_MS),
                new TransferOnCommand(transfer, intake),
                new WaitCommand(FEED_MS),
                new TransferOffCommand(transfer, intake),
                new DoorCloseCommand(door),

                // 4. bottom flower: drive in, ramp down, back off slowly to pull the balls
                pullFlower(paths.bottomIn(), paths.bottomOut(), ramp, intake, transfer),

                // 5. shoot the bottom flower's balls
                new DoorOpenCommand(door),
                new WaitCommand(DOOR_OPEN_MS*10),
                new TransferOnCommand(transfer, intake),
                new WaitCommand(FEED_MS),
                new TransferOffCommand(transfer, intake),
                new DoorCloseCommand(door),

                // 6. park
                new ParkPathCommand(follower, paths, () -> parkTop)
        );

        schedule(new SequentialCommandGroup(
                mainAuto,
                new ShootCommand(shooter) // flywheel off
        ));
    }

    // drive in to a flower, drop the ramp, back off slowly with the ramp down + intake on, then ramp up
    private SequentialCommandGroup pullFlower(Path in, Path out, RampSubsystem ramp,
                                              IntakeSubsystem intake, TransferSubsystem transfer) {
        return new SequentialCommandGroup(
                new FollowPathCommand(follower, in.with(Constants.foresightConfig.maxPathSpeed.at(FLOWER_IN_SPEED))),
                new RampDownCommand(ramp),
                new IntakeOnCommand(intake),
                new TransferAssistOnCommand(transfer),
                new WaitCommand(RAMP_DOWN_MS),
                new FollowPathCommand(follower, out.with(Constants.foresightConfig.maxPathSpeed.at(FLOWER_PULL_SPEED))),
                new WaitCommand(AFTER_PULL_MS),
                new RampUpCommand(ramp),
                new IntakeOffCommand(intake),
                new TransferAssistOffCommand(transfer)
        );
    }

    // runs over and over during INIT: pick the park spot
    @Override
    public void initialize_loop() {
        if (gamepad1.dpad_up) parkTop = true;
        if (gamepad1.dpad_down) parkTop = false;
        telemetry.addData("PARK", parkTop ? "TOP of loading zone" : "BOTTOM of loading zone");
        telemetry.addData("change", "dpad up = top, dpad down = bottom");
        telemetry.update();
    }

    @Override
    public void run() {
        follower.update();
        aim();
        super.run(); // runs the commands and subsystems
    }

    // points the turret at our cell and sets the rpm, using Pedro's pose
    private void aim() {
        Pose pose = localizer.pose();
        boolean highY = pose.y() > SPLIT_Y;
        double[] target = highY ? TARGET_HIGH_Y : TARGET_LOW_Y;

        double bearing = Math.atan2(target[1] - pose.y(), target[0] - pose.x());
        double relative = LocalizationSubsystem.wrapRad(bearing - pose.heading());

        turret.setAimAngleDeg(Math.toDegrees(relative));
        shooter.setTargetRPM(highY ? RPM_HIGH_Y : RPM_LOW_Y);

        PanelsTelemetry.INSTANCE.getTelemetry().addData("auto x", pose.x());
        PanelsTelemetry.INSTANCE.getTelemetry().addData("auto y", pose.y());
        PanelsTelemetry.INSTANCE.getTelemetry().addData("auto heading", Math.toDegrees(pose.heading()));
        PanelsTelemetry.INSTANCE.getTelemetry().update();
    }
}