package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

// Main Auto paths (visualizer file: autoo.pp.json)
@Configurable
public class AutoPaths {

    // flower distances, measured from the WALL to the FRONT of the robot (inches)
    public static double FLOWER_DROP_IN = 18;  // ramp comes down here
    public static double FLOWER_CLOSE_IN = 9;  // then pushes in this far with the ramp down
    public static double FLOWER_BACK_IN = 19;
    public static double HALF_LENGTH_IN = 8;

    // park spots, picked with the dpad during INIT
    public static double PARK_X = 127; // 3 in off the wall so we get leave points
    public static double PARK_TOP_Y = 44;
    public static double PARK_BOTTOM_Y = 28;
    public static double PARK_HEADING = -180;

    // shooting spot by the bottom flower (shot 2 and 3). was (80, 18), moved back ~4 in from the hive
    // along the same line so the turret angle stays the same, only the distance changes
    public static double SHOOT_X = 82;
    public static double SHOOT_Y = 14;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose start = poseFactory.of(87, 137.75, 0);
    public final Pose wallOff = poseFactory.of(87, 136.75, 0); // 1 in sideways off the wall so the wires don't rub it
    // right-wall flower
    public final Pose rightBack = poseFactory.of(144 - FLOWER_BACK_IN - HALF_LENGTH_IN, 97, 0);
    public final Pose rightDrop = poseFactory.of(144 - FLOWER_DROP_IN - HALF_LENGTH_IN, 97, 0);
    public final Pose rightClose = poseFactory.of(144 - FLOWER_CLOSE_IN - HALF_LENGTH_IN, 97, 0);
    // bottom flower
    // between the hive base and the bottom flower. bigger CURVE_X = further from the hive, smaller = further from the flower
    public static double CURVE_X = 108;
    public static double CURVE_Y = 32;
    public final Pose bottomFlowerControl = poseFactory.of(CURVE_X, CURVE_Y, 0);
    public final Pose bottomBack = poseFactory.of(SHOOT_X, SHOOT_Y, -90); // shot 2 and shot 3 spot
    public final Pose bottomDrop = poseFactory.of(90, FLOWER_DROP_IN + HALF_LENGTH_IN + 4, -90);
    public final Pose bottomClose = poseFactory.of(90, FLOWER_CLOSE_IN + HALF_LENGTH_IN - 2, -90); // -2: 1 in deeper so the ramp reaches the balls
    // straight back from the bottom flower so the balls get pulled out
    public final Pose bottomOutPose = poseFactory.of(90, FLOWER_BACK_IN + HALF_LENGTH_IN, -90);
    // corner points so the robot goes up/over first instead of cutting the corner by the bottom flower
    public final Pose toDropControl = poseFactory.of(SHOOT_X, FLOWER_DROP_IN + HALF_LENGTH_IN + 4, -90);
    public final Pose returnControl = poseFactory.of(SHOOT_X, FLOWER_BACK_IN + HALF_LENGTH_IN, -90);
    public final Pose parkControl = poseFactory.of(SHOOT_X, 40, 0);

    // start -> right flower
    // tiny strafe off the wall before anything else
    public Path wallOffPath() {
        return Paths.line(start, wallOff).constant(wallOff);
    }

    public Path path1() {
        return Paths.line(wallOff, rightBack).constant(rightBack);
    }

    public Path rightToDrop() {
        return Paths.line(rightBack, rightDrop).constant(rightDrop);
    }

    public Path rightPush() {
        return Paths.line(rightDrop, rightClose).constant(rightClose);
    }

    public Path rightOut() {
        return Paths.line(rightClose, rightBack).constant(rightBack);
    }

    // right flower -> bottom flower
    public Path path2() {
        return Paths.curve(rightBack, bottomFlowerControl, bottomBack).linear(rightBack, bottomBack);
    }

    public Path bottomToDrop() {
        return Paths.curve(bottomBack, toDropControl, bottomDrop).constant(bottomDrop);
    }

    public Path bottomPush() {
        return Paths.line(bottomDrop, bottomClose).constant(bottomClose);
    }

    public Path bottomOut() {
        return Paths.line(bottomClose, bottomOutPose).constant(bottomOutPose);
    }

    // back to the shooting spot after the bottom flower
    public Path bottomReturn() {
        return Paths.curve(bottomOutPose, returnControl, bottomBack).constant(bottomBack);
    }

    public Pose park(boolean top) {
        return poseFactory.of(PARK_X, top ? PARK_TOP_Y : PARK_BOTTOM_Y, PARK_HEADING);
    }

    // bottom flower -> park
    public Path path3(boolean top) {
        Pose park = park(top);
        return Paths.curve(bottomBack, parkControl, park).linear(bottomBack, park);
    }
}
