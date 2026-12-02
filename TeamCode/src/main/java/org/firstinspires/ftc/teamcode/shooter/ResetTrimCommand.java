package org.firstinspires.ftc.teamcode.shooter;

import com.seattlesolvers.solverslib.command.CommandBase;

public class ResetTrimCommand extends CommandBase {
    private final ShooterSubsystem shooter;

    public ResetTrimCommand(ShooterSubsystem s) {
        shooter = s;
        addRequirements(s);
    }

    @Override
    public void initialize() {
        ShooterSubsystem.rpmTrim = 0;
    }

    @Override
    public boolean isFinished() {
        return true; // Ends immediately after toggling
    }
}