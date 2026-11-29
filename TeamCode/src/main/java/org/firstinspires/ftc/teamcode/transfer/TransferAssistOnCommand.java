package org.firstinspires.ftc.teamcode.transfer;

import com.seattlesolvers.solverslib.command.CommandBase;

public class TransferAssistOnCommand extends CommandBase {
    private final TransferSubsystem transfer;

    public TransferAssistOnCommand(TransferSubsystem t) {
        transfer = t;
        addRequirements(t);
    }

    @Override
    public void initialize() {
        transfer.setTransferAssist(true);
    }

    @Override
    public boolean isFinished() {
        return true;
    }
}
