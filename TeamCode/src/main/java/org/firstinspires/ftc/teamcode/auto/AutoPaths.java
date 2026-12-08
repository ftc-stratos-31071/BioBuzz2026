package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

// made in the Pedro visualizer (autoo.pp.json)
// start -> right-wall flower -> bottom flower -> park
@Configurable
public class AutoPaths {

    // flower distances, measured from the WALL to the FRONT of the robot (inches)
    public static double FLOWER_CLOSE_IN = 4;  // drive in this close, ramp goes down here
    public static double FLOWER_BACK_IN = 13;  // then back off to here with the ramp down (pulls the balls)
    public static double HALF_LENGTH_IN = 8;   // robot is 16 in long

    // two park spots in the loading zone, picked with the dpad during INIT (numbers can also be changed in Panels)
    public static double PARK_X = 130;
    public static double PARK_TOP_Y = 44;    // top part of the loading zone
    public static double PARK_BOTTOM_Y = 28; // bottom part of the loading zone
    public static double PARK_HEADING = -137;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // sideways against the top wall, intake facing right
    public final Pose start = poseFactory.of(83.3, 137.75, 0); // y = 144 - half the 12.5 in width
    // right-wall flower (wall at x = 144), robot facing it (heading 0)
    public final Pose rightBack = poseFactory.of(144 - FLOWER_BACK_IN - HALF_LENGTH_IN, 96, 0);
    public final Pose rightClose = poseFactory.of(144 - FLOWER_CLOSE_IN - HALF_LENGTH_IN, 96, 0);
    // bottom flower (wall at y = 0), robot facing it (heading -90)
    public final Pose bottomFlowerControl = poseFactory.of(126, 40, 0);
    public final Pose bottomBack = poseFactory.of(97, FLOWER_BACK_IN + HALF_LENGTH_IN, -90);
    public final Pose bottomClose = poseFactory.of(97, FLOWER_CLOSE_IN + HALF_LENGTH_IN, -90);
    // park partly in the loading zone
    public final Pose parkControl = poseFactory.of(112, 22, 0);

    // path 1: start -> in front of the right-wall flower (straight, keeps facing right)
    public Path path1() {
        return Paths.line(start, rightBack).constant(rightBack);
    }

    // drive in to the right flower / back off from it
    public Path rightIn() {
        return Paths.line(rightBack, rightClose).constant(rightClose);
    }

    public Path rightOut() {
        return Paths.line(rightClose, rightBack).constant(rightBack);
    }

    // path 2: right flower -> in front of the bottom flower (curves wide of the hive, turns 0 -> -90)
    public Path path2() {
        return Paths.curve(rightBack, bottomFlowerControl, bottomBack).linear(rightBack, bottomBack);
    }

    // drive in to the bottom flower / back off from it
    public Path bottomIn() {
        return Paths.line(bottomBack, bottomClose).constant(bottomClose);
    }

    public Path bottomOut() {
        return Paths.line(bottomClose, bottomBack).constant(bottomBack);
    }

    // park spot: top or bottom of the loading zone
    public Pose park(boolean top) {
        return poseFactory.of(PARK_X, top ? PARK_TOP_Y : PARK_BOTTOM_Y, PARK_HEADING);
    }

    // path 3: bottom flower -> park (turns -90 -> -137)
    public Path path3(boolean top) {
        Pose park = park(top);
        return Paths.curve(bottomBack, parkControl, park).linear(bottomBack, park);
    }
}
