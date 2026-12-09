package org.firstinspires.ftc.teamcode.ramp;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.SubsystemBase;
@Configurable
public class RampSubsystem extends SubsystemBase {
    private final Servo ramp;

    // gotta tune ts (complete guess)
    public static double UP_POSITION = 0.15;
    public static double DOWN_POSITION = 0.97;
    private boolean isUp = false;

    public RampSubsystem(final HardwareMap hMap, final String rampID) {
        ramp = hMap.get(Servo.class, rampID);
        setRamp(false);
    }
    public void setRamp(boolean up) {
        isUp = up;
        if (up) {
            ramp.setPosition(UP_POSITION);
        } else {
            ramp.setPosition(DOWN_POSITION);
        }
    }
    public void toggle() {
        setRamp(!isUp);
    }
    public boolean isUp() {
        return isUp;
    }
}