// this is for autonomous
package org.firstinspires.ftc.teamcode.shooter;

import com.seattlesolvers.solverslib.command.CommandBase;

public class SetRPMCommand extends CommandBase {
    private final ShooterSubsystem shooter;
    private int rpm;

    public SetRPMCommand(ShooterSubsystem s, int r) {
        shooter = s;
        rpm = r;
        addRequirements(s);
    }

    @Override
    public void initialize() {
        shooter.setTargetRPM(rpm);
    }

    @Override
    public boolean isFinished() {
        return true; // Ends immediately after toggling
    }
}