package org.firstinspires.ftc.teamcode.turret;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.shooter.AutoAimSubsystem;

public class TurretDecreaseCommand extends CommandBase {
    private final TurretSubsystem turret;

    public TurretDecreaseCommand(TurretSubsystem t) {
        turret = t;
        addRequirements(t);
    }

    @Override
    public void initialize() {
        AutoAimSubsystem.CONTROL_TURRET = false;
        TurretSubsystem.MANUAL_POWER = -0.2;
        TurretSubsystem.MANUAL_TEST = true;
    }

    @Override
    public boolean isFinished() {
        return true; // Ends immediately after toggling
    }
}