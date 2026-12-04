package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.ParallelRaceGroup;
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

// RED auto: shoot preloads -> corner balls -> top flower (shoot, ramp pull, shoot) -> park
// same as MainAutoBlue, using RedAutoPaths and the red cells
// robot must start at the start pose in RedAutoPaths with the turret facing forward
@Configurable
@Autonomous(name = "Main Auto RED", group = "Auto")
public class MainAutoRed extends CommandOpMode {

    // red hive cells in Pedro field coords {x, y} (from the CAD, same as ShotCalculator)
    public static double[] TARGET_HIGH_Y = {61, 85};
    public static double[] TARGET_LOW_Y = {61, 55};
    public static double SPLIT_Y = 72;

    // flywheel rpm for each half (from the rpm table at those distances)
    public static double RPM_HIGH_Y = 3300; // shooting from the top flower
    public static double RPM_LOW_Y = 3360;  // shooting the preloads at the start

    // waits (ms)
    public static long DOOR_OPEN_MS = 200; // same wait as teleop before feeding
    public static long SPIN_UP_MS = 1500;
    public static long FEED_MS = 2500;
    public static long INTAKE_MS = 1500;
    public static long RAMP_MS = 1500;
    public static long GO_PARK_MS = 25000;

    private Follower follower;
    private Localizer localizer;
    private TurretSubsystem turret;
    private ShooterSubsystem shooter;

    @Override
    public void initialize() {
        Timing.Stopwatch timer = new Timing.Stopwatch(TimeUnit.MILLISECONDS);
        timer.start();

        RedAutoPaths paths = new RedAutoPaths();

        // PEDRO
        localizer = Constants.localizer(hardwareMap);
        follower = new Follower(localizer, Constants.drivetrain(hardwareMap), Constants.algorithm());
        follower.setPose(paths.start);

        // SUBSYSTEMS
        shooter = new ShooterSubsystem(hardwareMap, "shooterL", timer);
        if (shooter.isRunning()) shooter.toggleMotor(); // make sure it starts off (it's static)
        turret = new TurretSubsystem(hardwareMap, "turretRight", "turretLeft", "turretEncoder");
        RampSubsystem ramp = new RampSubsystem(hardwareMap, "ramp");
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap, "intake");
        DoorSubsystem door = new DoorSubsystem(hardwareMap, "door");
        TransferSubsystem transfer = new TransferSubsystem(hardwareMap, "transfer");
        door.close();

        SequentialCommandGroup mainAuto = new SequentialCommandGroup(
                // 1. shoot the 4 preloads
                new ShootCommand(shooter), // flywheel on
                new FollowPathCommand(follower, paths.path1()),
                new WaitCommand(SPIN_UP_MS),
                new DoorOpenCommand(door),
                new WaitCommand(DOOR_OPEN_MS),
                new TransferOnCommand(transfer, intake),
                new WaitCommand(FEED_MS),
                new TransferOffCommand(transfer, intake),
                new DoorCloseCommand(door),

                // 2. intake the corner balls
                new IntakeOnCommand(intake),
                new TransferAssistOnCommand(transfer),
                new FollowPathCommand(follower, paths.path2()),
                new WaitCommand(INTAKE_MS),
                new IntakeOffCommand(intake),
                new TransferAssistOffCommand(transfer),

                // 3. drive to the bottom flower and shoot the corner balls
                new FollowPathCommand(follower, paths.path3()),
                new DoorOpenCommand(door),
                new WaitCommand(DOOR_OPEN_MS),
                new TransferOnCommand(transfer, intake),
                new WaitCommand(FEED_MS),
                new TransferOffCommand(transfer, intake),
                new DoorCloseCommand(door),

                // 4. pull the flower with the ramp and intake
                new RampDownCommand(ramp),
                new IntakeOnCommand(intake),
                new TransferAssistOnCommand(transfer),
                new WaitCommand(RAMP_MS),
                new RampUpCommand(ramp),
                new IntakeOffCommand(intake),
                new TransferAssistOffCommand(transfer),

                // 5. shoot the flower balls
                new DoorOpenCommand(door),
                new WaitCommand(DOOR_OPEN_MS),
                new TransferOnCommand(transfer, intake),
                new WaitCommand(FEED_MS),
                new TransferOffCommand(transfer, intake),
                new DoorCloseCommand(door),

                // 6. park
                new FollowPathCommand(follower, paths.path4())
        );

        schedule(new SequentialCommandGroup(
                // stop whatever we're doing at 25 s
                new ParallelRaceGroup(mainAuto, new WaitCommand(GO_PARK_MS)),
                // then make sure we're parked (tiny move if already there)
                new TransferOffCommand(transfer, intake),
                new DoorCloseCommand(door),
                new GoParkCommand(follower, localizer, paths.point4),
                new ShootCommand(shooter) // flywheel off
        ));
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