package org.firstinspires.ftc.teamcode.transfer;

import com.seattlesolvers.solverslib.command.CommandBase;

public class TransferAssistOffCommand extends CommandBase {
    private final TransferSubsystem transfer;

    public TransferAssistOffCommand(TransferSubsystem t) {
        transfer = t;
        addRequirements(t);
    }

    @Override
    public void initialize() {
        transfer.setTransferAssist(false);
    }

    @Override
    public boolean isFinished() {
        return true;
    }
}
