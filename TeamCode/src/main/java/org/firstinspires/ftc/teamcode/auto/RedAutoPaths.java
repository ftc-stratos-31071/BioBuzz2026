package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

// RED version of AutoPaths: every blue point turned 180 degrees around the field center
// (x -> 144 - x, y -> 144 - y, heading + 180)
public class RedAutoPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose start = poseFactory.of(60.7, 10, 270);
    public final Pose path1 = poseFactory.of(60, 10, 270);
    public final Pose point2 = poseFactory.of(13, 12, 180);
    public final Pose point2Control1 = poseFactory.of(56, 12, 180);
    public final Pose point3Start = poseFactory.of(13, 12, 180);
    public final Pose point3 = poseFactory.of(47, 127, 90);
    public final Pose point3Control1 = poseFactory.of(16, 74, 180);
    public final Pose point4 = poseFactory.of(17, 108, 43.0251);
    public final Pose point4Control1 = poseFactory.of(32, 122, 180);

    // start -> preload shooting spot
    public Path path1() {
        return Paths.line(start, path1).constant(path1);
    }

    // curve to the corner balls (intake)
    public Path path2() {
        return Paths.curve(path1, point2Control1, point2).tangent();
    }

    // curve up to the top flower
    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }

    // park partly in the loading zone
    public Path path4() {
        return Paths.curve(point3, point4Control1, point4).reverseTangent();
    }
}
