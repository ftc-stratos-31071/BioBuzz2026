package org.firstinspires.ftc.teamcode.turret;

import com.seattlesolvers.solverslib.command.CommandBase;

public class SetTurretAngleCommand extends CommandBase {
    private final TurretSubsystem turret;
    private int angle;
    private boolean done = false;

    public SetTurretAngleCommand(TurretSubsystem t, int a) {
        turret = t;
        angle = a;
        addRequirements(t);
    }

    @Override
    public void execute() {
        turret.setAimAngleDeg(angle); // needs to be in execute, not initialize, to give the turretsubsystem time to get past the first periodic() loop and reinitialized is set to true
        done = true;

    }

    @Override
    public boolean isFinished() {
        return done; }
}