package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class autoConstants {
    PoseFactory poseFactory = PoseFactory.degrees();
    public Pose auto1Start = poseFactory.of(65, 0, 90);
    public Pose start = poseFactory.of(65, 12, 90);
    public Pose path2 = poseFactory.of(10, 100, 90);
    public Pose path2Control1 = poseFactory.of(71.38, 112.77, 0);
    public Pose path2Control2 = poseFactory.of(77.76, 114.98, 0);
    public void setAutoSide(boolean isRedSide){
        poseFactory = isRedSide? PoseFactory.degrees() : PoseFactory.degrees().mirrorAroundPoint(70.75, 70.75);
        auto1Start = poseFactory.of(65, 0, 90);
        start = poseFactory.of(65, 12, 90);
        path2 = poseFactory.of(18, 100, 90);
        path2Control1 = poseFactory.of(72.0, 125.0146, 0);
        path2Control2 = poseFactory.of(77.3, 119.0, 0);

    }



        public Path path2() {
            return Paths.curve(start, path2Control1, path2Control2, path2).linear(start, path2);
        }

}
