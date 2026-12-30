package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

public class autoConstants {
    public static PoseFactory poseFactory = PoseFactory.degrees();

    public Pose leftAim = poseFactory.of(0,0,0);
    public Pose rightAim = poseFactory.of(0,0,0);
    public Pose autoStartA = poseFactory.of(0,0,0);
    public Pose start = poseFactory.of(0,0,0);
    public Pose path2 = poseFactory.of(0,0,0);
    public Pose path2Control1 = poseFactory.of(0,0,0);
    public Pose path2Control2 = poseFactory.of(0,0,0);
    public Pose resetPose = poseFactory.of(0,0,0);
    public Pose launchSpotRight = poseFactory.of(0,0,0);
    public Pose launchSpotLeft = poseFactory.of(0,0,0);
    public Pose gardenPickup = poseFactory.of(0,0,0);

    public Pose launchLToFlowerW = poseFactory.of(0, 0, 0);
    public Pose launchLToFlowerWControl1 = poseFactory.of(0, 0, 0);
    public Pose launchLToFlowerWSegment1Start = poseFactory.of(0, 0, 0);
    public Pose launchLToFlowerWSegment1End = poseFactory.of(0, 0, 0);
    public Pose launchLToFlowerWSegment2Heading = poseFactory.of(0, 0, 0);


    /**
     * Sets up and mirrors positions depending on alliance color
     * @param isRedSide true if red alliance, false if blue
     */
    public void setAutoSide(boolean isRedSide){
        poseFactory = isRedSide? PoseFactory.degrees() : PoseFactory.degrees().mirrorAroundPoint(70.75, 70.75);
        autoStartA = poseFactory.of(59, 7, 90);

        leftAim = poseFactory.of(57.7,89.5,0);
        rightAim = poseFactory.of(57.7, 52,0);

        start = poseFactory.of(65, 12, 90);
        path2 = poseFactory.of(20, 94, 90);
        path2Control1 = poseFactory.of(72.0, 112.0146, 0);
        path2Control2 = poseFactory.of(77.3, 110.0, 0);
        resetPose = poseFactory.of(27, 132, 0);

        launchSpotRight = poseFactory.of(59,19.5,90);
        launchSpotLeft = poseFactory.of(59,122,-90);

        gardenPickup = poseFactory.of(9.5,11.5,-90);

        launchLToFlowerW = poseFactory.of(46.7, 127.5, 90);
        launchLToFlowerWControl1 = poseFactory.of(45.4511, 116.3429, 0);
        launchLToFlowerWSegment1Start = poseFactory.of(46.7, 127.5, -90);
        launchLToFlowerWSegment1End = poseFactory.of(46.7, 127.5, 90);
        launchLToFlowerWSegment2Heading = poseFactory.of(46.7, 127.5, 90);


    }

    //start pose A to right launch spot
    public Path startAToLaunchR(){return Paths.line(autoStartA, launchSpotRight).linear(autoStartA, launchSpotRight);}

    //Left launch zone to flower on line W (see field coordinate map in comp manual)
    public Path launchLToFlowerW(){return Paths.curve(launchSpotLeft, launchLToFlowerWControl1, launchLToFlowerW).heading(Interpolator.piecewise().until(0.4906, Interpolator.linear(launchLToFlowerWSegment1Start, launchLToFlowerWSegment1End)).until(1, Interpolator.constant(launchLToFlowerWSegment2Heading)));}

    public Path path2() {
        return Paths.curve(start, path2Control1, path2Control2, path2).linear(start, path2);
    }

}
