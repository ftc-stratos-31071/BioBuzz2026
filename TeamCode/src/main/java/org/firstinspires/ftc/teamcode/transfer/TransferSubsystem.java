package org.firstinspires.ftc.teamcode.transfer;

import com.bylazar.configurables.annotations.Configurable;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.hardware.motors.Motor;

@Configurable
public class TransferSubsystem extends SubsystemBase {
    private final Motor transfer;

    // transfer power while intaking (L1)
    public static double INTAKE_ASSIST_POWER = 0.4;
    public static double TRANSFER_POWER = 0.9;

    public TransferSubsystem(final HardwareMap hMap, final String transferID) {
        transfer = new Motor(hMap, transferID);
    }

    public void setTransfer(boolean power) {
        if (power) transfer.set(TRANSFER_POWER);
        else transfer.set(0);
    }

    public void setTransferOut(boolean power) {
        if (power) transfer.set(-1);
        else transfer.set(0);
    }

    public void setTransferAssist(boolean on) {
        if (on) transfer.set(INTAKE_ASSIST_POWER);
        else transfer.set(0);
    }
}
