package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

// exported from the Pedro visualizer (v2.0.0)
public class AutoPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose start = poseFactory.of(83.3, 134, 270);
    public final Pose path1 = poseFactory.of(84, 134, 270);
    public final Pose point2 = poseFactory.of(129, 136, 0);
    public final Pose point2Control1 = poseFactory.of(88, 136, 0);
    public final Pose point3Start = poseFactory.of(129, 136, 0);
    public final Pose point3 = poseFactory.of(97, 17, -90);
    public final Pose point3Control1 = poseFactory.of(128, 70, 0);
    public final Pose point4 = poseFactory.of(127, 36, -136.9749);
    public final Pose point4Control1 = poseFactory.of(112, 22, 0);

    // start -> preload shooting spot
    public Path path1() {
        return Paths.line(start, path1).constant(path1);
    }

    // curve to the corner balls (intake)
    public Path path2() {
        return Paths.curve(path1, point2Control1, point2).tangent();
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
