package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelRaceGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.util.Timing;
import java.util.concurrent.TimeUnit;
import org.firstinspires.ftc.teamcode.door.*;
import org.firstinspires.ftc.teamcode.intake.*;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.ramp.*;
import org.firstinspires.ftc.teamcode.shooter.*;
import org.firstinspires.ftc.teamcode.transfer.*;
import org.firstinspires.ftc.teamcode.turret.*;

// preloads -> right flower -> bottom flower -> park
// setup: sideways against the top wall, turret turned 90 deg right
@Configurable
@Autonomous(name = "Main Auto", group = "Auto")
public class MainAuto extends CommandOpMode {

    // per-shot turret angle and rpm
    public static double TURRET_START_DEG = -92;
    public static double SHOT1_TURRET_DEG = -92;
    public static int SHOT1_RPM = 3300;
    public static double SHOT2_TURRET_DEG = -177;
    public static int SHOT2_RPM = 3350;
    public static double SHOT3_TURRET_DEG = -177;
    public static int SHOT3_RPM = 3400;

    // waits (ms)
    public static long SPIN_UP_MS = 1500;    // only for the first shot (flywheel starts from 0)
    public static long SETTLE_MS = 500;      // later shots, flywheel already spinning
    public static long DOOR_OPEN_MS = 200;
    public static long SHOOT_MS = 2000;      // transfer on time to fire 4 balls
    public static long RAMP_DOWN_MS = 500;
    public static long PUSH_HOLD_MS = 1000;  // sit pushed into the flower with intake on
    public static long AFTER_PULL_MS = 500;

    // flower speeds (0-1)
    public static double FLOWER_IN_SPEED = 0.5;
    public static double FLOWER_PUSH_SPEED = 0.3;
    public static double FLOWER_PULL_SPEED = 0.3;
    // max time for the push in / back off moves (ms)
    public static long PUSH_MAX_MS = 1500;
    public static long PULL_MAX_MS = 2500;

    private RampSubsystem rampSub;
    private AutoPaths pathsRef;
    private Follower follower;
    private Localizer localizer;
    private TurretSubsystem turret;
    private double turretTargetDeg; // sent to the turret every loop, like teleop
    private final Timing.Stopwatch autoTimer = new Timing.Stopwatch(TimeUnit.MILLISECONDS);
    private boolean started = false;

    @Override
    public void initialize() {
        Timing.Stopwatch timer = new Timing.Stopwatch(TimeUnit.MILLISECONDS);
        timer.start();

        AutoPaths paths = new AutoPaths();
        pathsRef = paths;
        Constants.foresightConfig.maxPathSpeed.set(1.0);

        localizer = Constants.localizer(hardwareMap);
        follower = new Follower(localizer, Constants.drivetrain(hardwareMap), Constants.algorithm());
        follower.setPose(paths.start);

        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap, "shooterL", timer);
        if (shooter.isRunning()) shooter.toggleMotor();
        turret = new TurretSubsystem(hardwareMap, "turretRight", "turretLeft", "turretEncoder");
        turret.setStartAngleDeg(TURRET_START_DEG);
        turretTargetDeg = SHOT1_TURRET_DEG;
        RampSubsystem ramp = new RampSubsystem(hardwareMap, "ramp");
        rampSub = ramp;
        ramp.setRamp(true);
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap, "intake");
        DoorSubsystem door = new DoorSubsystem(hardwareMap, "door");
        TransferSubsystem transfer = new TransferSubsystem(hardwareMap, "transfer");
        door.close();

        SequentialCommandGroup mainAuto = new SequentialCommandGroup(
                // 0. strafe 1 in off the wall so the wires don't rub it while driving
                new ParallelRaceGroup(new FollowPathCommand(follower, paths.wallOffPath()), new WaitCommand(500)),

                // 1. preloads
                new SetRPMCommand(shooter, SHOT1_RPM),
                new ShootCommand(shooter), // flywheel on
                new WaitCommand(SPIN_UP_MS),
                shoot(door, transfer, intake),

                // 2. right flower
                new FollowPathCommand(follower, paths.path1()),
                pullFlower(paths.rightToDrop(), paths.rightPush(), paths.rightOut(), ramp, intake, transfer),

                // 3. drive to bottom flower, shoot (turret + rpm set before driving so they're ready)
                new InstantCommand(() -> turretTargetDeg = SHOT2_TURRET_DEG),
                new SetRPMCommand(shooter, SHOT2_RPM),
                new FollowPathCommand(follower, paths.path2()),
                new WaitCommand(SETTLE_MS),
                shoot(door, transfer, intake),

                // 4. bottom flower, then back to the same shooting spot
                pullFlower(paths.bottomToDrop(), paths.bottomPush(), paths.bottomOut(), ramp, intake, transfer),
                new InstantCommand(() -> turretTargetDeg = SHOT3_TURRET_DEG),
                new SetRPMCommand(shooter, SHOT3_RPM),
                new FollowPathCommand(follower, paths.bottomReturn()),

                // 5. shoot
                new WaitCommand(SETTLE_MS),
                shoot(door, transfer, intake)
        );

        schedule(new SequentialCommandGroup(
                mainAuto,
                // 6. park
                new FollowPathCommand(follower, paths.path3(true)),
                new ShootCommand(shooter) // flywheel off
        ));
    }

    private SequentialCommandGroup shoot(DoorSubsystem door, TransferSubsystem transfer, IntakeSubsystem intake) {
        return new SequentialCommandGroup(
                new DoorOpenCommand(door),
                new WaitCommand(DOOR_OPEN_MS),
                new TransferOnCommand(transfer, intake),
                new WaitCommand(SHOOT_MS),
                new TransferOffCommand(transfer, intake),
                new DoorCloseCommand(door)
        );
    }

    // drive to the drop spot, ramp down, push in, hold, back off slowly to pull the balls, ramp up
    private SequentialCommandGroup pullFlower(Path toDrop, Path push, Path out, RampSubsystem ramp,
                                              IntakeSubsystem intake, TransferSubsystem transfer) {
        return new SequentialCommandGroup(
                new FollowPathCommand(follower, toDrop.with(Constants.foresightConfig.maxPathSpeed.at(FLOWER_IN_SPEED))),
                new RampDownCommand(ramp),
                new IntakeOnCommand(intake),
                new TransferAssistOnCommand(transfer),
                new WaitCommand(RAMP_DOWN_MS),
                // push can get blocked by the flower, so it gives up after PUSH_MAX_MS
                new ParallelRaceGroup(
                        new FollowPathCommand(follower, push.with(Constants.foresightConfig.maxPathSpeed.at(FLOWER_PUSH_SPEED))),
                        new WaitCommand(PUSH_MAX_MS)),
                new WaitCommand(PUSH_HOLD_MS),
                new ParallelRaceGroup(
                        new FollowPathCommand(follower, out.with(Constants.foresightConfig.maxPathSpeed.at(FLOWER_PULL_SPEED))),
                        new WaitCommand(PULL_MAX_MS)),
                new WaitCommand(AFTER_PULL_MS),
                new RampUpCommand(ramp),
                new IntakeOffCommand(intake),
                new TransferAssistOffCommand(transfer),
                new InstantCommand(() -> Constants.foresightConfig.maxPathSpeed.set(1.0)) // back to full speed
        );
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
        telemetry.addData("auto time (s)", autoTimer.elapsedTime() / 1000.0);
        telemetry.addData("turret target", turret.getTargetAngleDeg());
        telemetry.addData("turret angle", turret.getAngleDeg());
        telemetry.update();
    }
}
