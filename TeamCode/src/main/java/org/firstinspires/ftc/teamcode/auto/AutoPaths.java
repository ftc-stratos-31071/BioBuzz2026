package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

// exported from the Pedro visualizer (v2.0.0)
@Configurable
public class AutoPaths {

    // how far to stop back from the bottom flower so the ramp clears it (inches, bigger = further away)
    public static double FLOWER_BACKOFF_IN = 3;
    // only the last this-many inches before the corner balls are driven slowly
    public static double SLOW_LAST_IN = 14;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // sideways along the top wall, intake facing the corner balls
    public final Pose start = poseFactory.of(83.3, 136, 0);
    public final Pose point2 = poseFactory.of(131, 136, 0);
    public final Pose point2Control1 = poseFactory.of(88, 136, 0);
    public final Pose point3Start = poseFactory.of(129, 136, 0);
    public final Pose point3 = poseFactory.of(97, 17 + FLOWER_BACKOFF_IN, -90);
    public final Pose point3Control1 = poseFactory.of(128, 70, 0);
    public final Pose point4 = poseFactory.of(127, 44, -136.9749);
    public final Pose point4Control1 = poseFactory.of(112, 22, 0);

    // where the slow part starts (SLOW_LAST_IN before the corner balls)
    public final Pose slowStart = poseFactory.of(point2.x() - SLOW_LAST_IN, point2.y(), 0);

    // start -> just before the corner balls, full speed along the wall
    public Path toCorner() {
        return Paths.line(start, slowStart).constant(point2);
    }

    // last bit into the corner balls (driven slowly, see MainAutoBlue)
    public Path collect() {
        return Paths.line(slowStart, point2).constant(point2);
    }

    // curve down to the bottom flower
    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }

    // park partly in the loading zone
    public Path path4() {
        return Paths.curve(point3, point4Control1, point4).reverseTangent();
    }
}
