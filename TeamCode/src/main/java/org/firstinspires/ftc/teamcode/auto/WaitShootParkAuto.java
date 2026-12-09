package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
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

// simple auto on the other side: wait for our alliance partner, shoot the preloads, turn + park
// robot starts sideways against the bottom wall (START pose), turret facing forward
@Configurable
@Autonomous(name = "Wait Shoot Park", group = "Auto")
public class WaitShootParkAuto extends CommandOpMode {

    // start: exact opposite of Main Auto's start (bottom wall instead of top wall)
    public static double START_X = 83.3, START_Y = 6.25, START_HEADING = 0; // y = half the 12.5 in width
    // park: a few inches off the wall and away from the flower, turned 90 deg (bigger y = further off the wall)
    public static double PARK_X = 129, PARK_Y = 26, PARK_HEADING = 0;

    // shooting: fixed turret angle + rpm, no auto-aim (turret: 0 = front, + = left, - = right)
    public static double TURRET_DEG = 90;
    public static double RPM = 3450;

    public static long WAIT_MS = 500; // wait for our partner to tip the hive first, 17500
    public static long SPIN_UP_MS = 1500;
    public static long DOOR_OPEN_MS = 200;
    public static long FEED_MS = 2500;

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
        Pose park = pf.of(START_X, PARK_Y, PARK_HEADING);
        Pose park2 = pf.of(PARK_X, PARK_Y, PARK_HEADING);


        localizer = Constants.localizer(hardwareMap);
        follower = new Follower(localizer, Constants.drivetrain(hardwareMap), Constants.algorithm());
        follower.setPose(start);

        shooter = new ShooterSubsystem(hardwareMap, "shooterL", timer);
        if (shooter.isRunning()) shooter.toggleMotor(); // make sure it starts off (it's static)
        turret = new TurretSubsystem(hardwareMap, "turretRight", "turretLeft", "turretEncoder");
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap, "intake");
        DoorSubsystem door = new DoorSubsystem(hardwareMap, "door");
        TransferSubsystem transfer = new TransferSubsystem(hardwareMap, "transfer");
        door.close();

        schedule(new SequentialCommandGroup(
                // 1. wait (flywheel spins up at the end of the wait)
                new WaitCommand(Math.max(0, WAIT_MS - SPIN_UP_MS)),
                new ShootCommand(shooter), // flywheel on
                new WaitCommand(SPIN_UP_MS),

                // 2. shoot the preloads
                new DoorOpenCommand(door),
                new WaitCommand(DOOR_OPEN_MS),
                new TransferOnCommand(transfer, intake),
                new WaitCommand(FEED_MS),
                new TransferOffCommand(transfer, intake),
                new DoorCloseCommand(door),
                new ShootCommand(shooter), // flywheel off

                // 3. turn while moving a bit off the wall, then park
                new FollowPathCommand(follower, Paths.line(start, park).linear(start, park)),
                new FollowPathCommand(follower, Paths.line(park, park2).linear(park, park2))
        ));
    }

    @Override
    public void run() {
        follower.update();
        aim(); // fixed turret angle + rpm
        super.run();
    }

    // fixed aim, no auto-aim
    private void aim() {
        turret.setAimAngleDeg(TURRET_DEG);
        shooter.setTargetRPM(RPM);
    }
}
