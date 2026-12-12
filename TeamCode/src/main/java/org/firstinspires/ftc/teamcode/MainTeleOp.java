package org.firstinspires.ftc.teamcode;

import com.bylazar.telemetry.PanelsTelemetry;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.button.GamepadButton;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.seattlesolvers.solverslib.util.Timing;
import java.util.concurrent.TimeUnit;
import org.firstinspires.ftc.teamcode.door.*;
import org.firstinspires.ftc.teamcode.drivetrain.*;
import org.firstinspires.ftc.teamcode.intake.*;
import org.firstinspires.ftc.teamcode.localization.*;
import org.firstinspires.ftc.teamcode.ramp.*;
import org.firstinspires.ftc.teamcode.transfer.*;
import org.firstinspires.ftc.teamcode.shooter.*;
import org.firstinspires.ftc.teamcode.turret.*;

@TeleOp(name = "Main TeleOp", group = "TeleOp")
public class MainTeleOp extends CommandOpMode {

    private ShooterSubsystem shooter;
    private TurretSubsystem turret;
    private DrivetrainSubsystem drivetrain;
    private RampSubsystem ramp;
    private DoorSubsystem door;
    private IntakeSubsystem intake;
    private GamepadEx driver1;
    private GamepadEx driver2;
    public Timing.Stopwatch timer;
    private LocalizationSubsystem localization;
    private AutoAimSubsystem autoAim;

    @Override
    public void initialize() {
        timer = new Timing.Stopwatch(TimeUnit.MILLISECONDS);
        timer.start();

        driver1 = new GamepadEx(gamepad1);
        driver2 = new GamepadEx(gamepad2);

        // SHOOTER
        shooter = new ShooterSubsystem(hardwareMap, "shooterL", timer);

        // turn shooter on at the start of teleop (it then stays on)
        GamepadButton shootButton = new GamepadButton(driver1, GamepadKeys.Button.Y);
        shootButton.whenPressed(new ShootCommand(shooter));

        // rpm trim: nudges the auto-aim rpm up/down by 100 (acts as plain rpm +/- while auto-aim is off)
        GamepadButton increaseRPMButton = new GamepadButton(driver1, GamepadKeys.Button.DPAD_RIGHT);
        increaseRPMButton.whenPressed(new IncreaseRPMCommand(shooter));

        GamepadButton decreaseRPMButton = new GamepadButton(driver1, GamepadKeys.Button.DPAD_LEFT);
        decreaseRPMButton.whenPressed(new DecreaseRPMCommand(shooter));

        // TURRET
        turret = new TurretSubsystem(hardwareMap, "turretRight", "turretLeft", "turretEncoder");

        // LOCALIZATION
        // start pose = blue auto start spot (against the top wall, facing it)
        localization = new LocalizationSubsystem(hardwareMap, "pinpoint", 5, 144-24, Math.toRadians(0), false);
        GamepadButton resetLocationButton = new GamepadButton(driver1, GamepadKeys.Button.OPTIONS);
        resetLocationButton.whenPressed(new ResetPositionCommand(localization));

//        // AUTO AIM - must be created after localization, shooter and turret
        autoAim = new AutoAimSubsystem(localization, shooter, turret, telemetry);
        // manual fallback: turns auto-aim off/on (turret and shooter then keep their last commands)
        GamepadButton autoAimToggleButton = new GamepadButton(driver1, GamepadKeys.Button.BACK);
        autoAimToggleButton.whenPressed(new InstantCommand(autoAim::toggleEnabled));

        // DRIVETRAIN
        drivetrain = new DrivetrainSubsystem(hardwareMap, "FL", "FR", "BL", "BR", driver1, localization);
        // all controls already defined and checked for within class

        // INTAKE - run intake independent of transfer
        intake = new IntakeSubsystem(hardwareMap, "intake");

        // intake on/off
        GamepadButton intakeButton = new GamepadButton(driver1, GamepadKeys.Button.LEFT_BUMPER);
        intakeButton.whenPressed(new IntakeOnCommand(intake));
        intakeButton.whenReleased(new IntakeOffCommand(intake));

        // RAMP
        ramp = new RampSubsystem(hardwareMap, "ramp");
        GamepadButton rampButton = new GamepadButton(driver1, GamepadKeys.Button.RIGHT_BUMPER);
        rampButton.whenPressed(new RampDownCommand(ramp));
        rampButton.whenReleased(new RampUpCommand(ramp));
        rampButton.whenPressed(new IntakeOnCommand(intake)); // if ramp is down it means we're collecting balls from flower --> turn ramp on
        rampButton.whenReleased(new IntakeOffCommand(intake));

        // DOOR - closes when intaking (L1), opens when feeding the shooter (cross)
        door = new DoorSubsystem(hardwareMap, "door");
        intakeButton.whenPressed(new DoorCloseCommand(door));

        // TRANSFER - all transfer actions do equivalent for intake - they run in parallel
        TransferSubsystem transfer = new TransferSubsystem(hardwareMap, "transfer");

        // transfer runs slowly while intaking (L1)
        intakeButton.whenPressed(new TransferAssistOnCommand(transfer));
        intakeButton.whenReleased(new TransferAssistOffCommand(transfer));

        // transfer+intake on/off
        GamepadButton transferButton = new GamepadButton(driver1, GamepadKeys.Button.A);
        transferButton.whenPressed(new SequentialCommandGroup(new DoorOpenCommand(door), new WaitCommand(100), new TransferOnCommand(transfer, intake))); // when shoot button pressed: open door, wait for door to fully open, begin shooting
        transferButton.whenReleased(new TransferOffCommand(transfer, intake));

        // transfer+intake out on/off
        GamepadButton transferOutButton = new GamepadButton(driver1, GamepadKeys.Button.B);
        transferOutButton.whenPressed(new TransferOutOnCommand(transfer, intake));
        transferOutButton.whenReleased(new TransferOutOffCommand(transfer, intake));

        // driver 2

        // rpm trim increase
        GamepadButton rpmTrimIncreaseButton = new GamepadButton(driver2, GamepadKeys.Button.DPAD_RIGHT);
        rpmTrimIncreaseButton.whenPressed(new IncreaseRPMCommand(shooter));

        // rpm trim decrease
        GamepadButton rpmTrimDecreaseButton = new GamepadButton(driver2, GamepadKeys.Button.DPAD_LEFT);
        rpmTrimDecreaseButton.whenPressed(new DecreaseRPMCommand(shooter));

        // rpm trim reset + turret angle trim reset
        GamepadButton trimResetButton = new GamepadButton(driver2, GamepadKeys.Button.TOUCHPAD);
        trimResetButton.whenPressed(new ResetTrimCommand(shooter));
        trimResetButton.whenPressed(new InstantCommand(() -> {ShotCalculator.xOffset=0;}));



        // turret manual movement increase
        GamepadButton turretTrimIncreaseButton = new GamepadButton(driver2, GamepadKeys.Button.RIGHT_BUMPER);
        turretTrimIncreaseButton.whenPressed(new TurretIncreaseCommand(turret));

        // turret manual movement decrease
        GamepadButton turretTrimDecreaseButton = new GamepadButton(driver2, GamepadKeys.Button.LEFT_BUMPER);
        turretTrimDecreaseButton.whenPressed(new TurretDecreaseCommand(turret));

        // stop turret after manual movements on release of movement buttons
        turretTrimIncreaseButton.whenReleased(new TurretStopCommand(turret));
        turretTrimDecreaseButton.whenReleased(new TurretStopCommand(turret));



        // turret encoder count increase
        GamepadButton turretEncoderCountIncrease = new GamepadButton(driver2, GamepadKeys.Button.B);
        turretEncoderCountIncrease.whenPressed(new InstantCommand(() -> {turret.addEncoderTurn();}));

        // turret encoder count decrease
        GamepadButton turretEncoderCountDecrease = new GamepadButton(driver2, GamepadKeys.Button.X);
        turretEncoderCountDecrease.whenPressed(new InstantCommand(() -> {turret.subtractEncoderTurn();}));


        // trims of target x coordinates:
        GamepadButton shotAimYTrimIncreaseButton = new GamepadButton(driver2, GamepadKeys.Button.Y);
        shotAimYTrimIncreaseButton.whenPressed(new InstantCommand(() -> {ShotCalculator.xOffset+=1;}));

        GamepadButton shotAimYTrimDecreaseButton = new GamepadButton(driver2, GamepadKeys.Button.A);
        shotAimYTrimDecreaseButton.whenPressed(new InstantCommand(() -> {ShotCalculator.xOffset-=1;}));
    }
}