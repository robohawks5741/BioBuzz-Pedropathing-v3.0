package org.firstinspires.ftc.teamcode.pedro.paths.lvlPaths;

import static com.pedropathing.api.Paths.*;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class redLvl1 {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose start = poseFactory.of(58, 9, 90);
    private final Pose path1 = poseFactory.of(58, 22, 90);

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }
}
