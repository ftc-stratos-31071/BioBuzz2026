package org.firstinspires.ftc.teamcode.ramp;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.SubsystemBase;
@Configurable
public class RampSubsystem extends SubsystemBase {
    private final Servo ramp;
    private final Servo ramp2;

    public static String RAMP2_NAME = "ramp2";
    public static boolean RAMP2_REVERSED = true;

    // gotta tune ts (complete guess)
    public static double UP_POSITION = 0.15;
    public static double DOWN_POSITION = 0.97;
    private boolean isUp = false;

    public RampSubsystem(final HardwareMap hMap, final String rampID) {
        ramp = hMap.get(Servo.class, rampID);
        ramp2 = hMap.get(Servo.class, RAMP2_NAME);
        ramp2.setDirection(RAMP2_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        setRamp(false);
    }
    public void setRamp(boolean up) {
        isUp = up;
        double pos = up ? UP_POSITION : DOWN_POSITION;
        ramp.setPosition(pos);
        ramp2.setPosition(pos);
    }
    public void toggle() {
        setRamp(!isUp);
    }
    public boolean isUp() {
        return isUp;
    }
}