package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class autoConstants {
    PoseFactory poseFactory = PoseFactory.degrees();

    public void setAutoSide(boolean isRedSide){
        poseFactory = isRedSide? PoseFactory.degrees() : PoseFactory.degrees().mirrorAroundPoint(70.75, 70.75);
    }

        public Pose auto1Start = poseFactory.of(65, 9, 0);
        public final Pose start = poseFactory.of(65, 12, 90);
        public final Pose path2 = poseFactory.of(10, 100, 90);
        public final Pose path2Control1 = poseFactory.of(64.6287, 110.8146, 0);
        public final Pose path2Control2 = poseFactory.of(69.7054, 111.9366, 0);

        public Path path2() {
            return Paths.curve(start, path2Control1, path2Control2, path2).linear(start, path2);
        }

}
