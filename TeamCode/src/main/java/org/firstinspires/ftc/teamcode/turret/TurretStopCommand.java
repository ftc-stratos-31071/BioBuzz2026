package org.firstinspires.ftc.teamcode.turret;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.shooter.AutoAimSubsystem;

public class TurretStopCommand extends CommandBase {
    private final TurretSubsystem turret;

    public TurretStopCommand(TurretSubsystem t) {
        turret = t;
        addRequirements(t);
    }

    @Override
    public void initialize() {
//        turret.reset(); commenting this out is the difference from the set zero command
        AutoAimSubsystem.CONTROL_TURRET = true;
        TurretSubsystem.MANUAL_TEST = false;
    }

    @Override
    public boolean isFinished() {
        return true; // Ends immediately after toggling
    }
}