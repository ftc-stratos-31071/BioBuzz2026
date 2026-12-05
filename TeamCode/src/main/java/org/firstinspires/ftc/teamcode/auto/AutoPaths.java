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

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // sideways along the top wall, intake facing the corner balls
    public final Pose start = poseFactory.of(83.3, 136, 0);
    public final Pose point2 = poseFactory.of(129, 136, 0);
    public final Pose point2Control1 = poseFactory.of(88, 136, 0);
    public final Pose point3Start = poseFactory.of(129, 136, 0);
    public final Pose point3 = poseFactory.of(97, 17 + FLOWER_BACKOFF_IN, -90);
    public final Pose point3Control1 = poseFactory.of(128, 70, 0);
    public final Pose point4 = poseFactory.of(127, 36, -136.9749);
    public final Pose point4Control1 = poseFactory.of(112, 22, 0);

    // start -> corner balls, straight along the wall (driven slowly, see MainAutoBlue)
    public Path collect() {
        return Paths.line(start, point2).constant(point2);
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
