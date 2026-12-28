package org.firstinspires.ftc.teamcode.pedro.paths.realPaths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.pedro.autoConstants;

public class Solo_StartA_T2_C2 {
    private PoseFactory poseFactory = autoConstants.poseFactory;

    private Pose start = poseFactory.of(0, 0, 0);
    private Pose path1 = poseFactory.of(0, 0, 0);
    private Pose point2 = poseFactory.of(0, 0, 0);
    private Pose point2Control1 = poseFactory.of(0, 0, 0);
    private Pose point2Control2 = poseFactory.of(0, 0, 0);
    private Pose point2Segment1Start = poseFactory.of(0, 0, 0);
    private Pose point2Segment1End = poseFactory.of(0, 0, 0);
    private Pose point2Segment2Heading = poseFactory.of(0, 0, 0);
    private Pose point3 = poseFactory.of(0, 0, 0);
    private Pose point3Segment1Heading = poseFactory.of(0, 0, 0);
    private Pose point3Segment2Start = poseFactory.of(0, 0, 0);
    private Pose point3Segment2End = poseFactory.of(0, 0, 0);
    private Pose point4 = poseFactory.of(0, 0, 0);
    private Pose point4Segment2Start = poseFactory.of(0, 0, 0);
    private Pose point4Segment2End = poseFactory.of(0, 0, 0);
    private Pose point5 = poseFactory.of(0, 0, 0);
    private Pose point5Control1 = poseFactory.of(0, 0, 0);
    private Pose point5Segment1Start = poseFactory.of(0, 0, 0);
    private Pose point5Segment1End = poseFactory.of(0, 0, 0);
    private Pose point5Segment2Heading = poseFactory.of(0, 0, 0);
    private Pose point6 = poseFactory.of(0, 0, 0);
    private Pose point6Control1 = poseFactory.of(0, 0, 0);
    private Pose point6Segment1Heading = poseFactory.of(0, 0, 0);
    private Pose point6Segment2Start = poseFactory.of(0, 0, 0);
    private Pose point6Segment2End = poseFactory.of(0, 0, 0);
    private Pose point7 = poseFactory.of(0, 0, 0);
    private Pose point7Control1 = poseFactory.of(0, 0, 0);
    private Pose point7Control2 = poseFactory.of(0, 0, 0);
    private Pose point7Control3 = poseFactory.of(0, 0, 0);
    private Pose point7Segment2Start = poseFactory.of(0, 0, 0);
    private Pose point7Segment2End = poseFactory.of(0, 0, 0);
    private Pose point7Segment3Heading = poseFactory.of(0, 0, 0);
    private Pose point8 = poseFactory.of(0, 0, 0);
    private Pose point8Control1 = poseFactory.of(0, 0, 0);
    private Pose point8Control2 = poseFactory.of(0, 0, 0);
    private Pose point8Control3 = poseFactory.of(0, 0, 0);
    private Pose point8Segment1Heading = poseFactory.of(0, 0, 0);
    private Pose point8Segment3Start = poseFactory.of(0, 0, 0);
    private Pose point8Segment3End = poseFactory.of(0, 0, 0);
    private Pose point9 = poseFactory.of(0, 0, 0);
    private Pose point9Control1 = poseFactory.of(0, 0, 0);

    public void init(){
        poseFactory = autoConstants.poseFactory;
        start = poseFactory.of(59, 7, 90);
        path1 = poseFactory.of(59, 19.5, 90);
        point2 = poseFactory.of(9.5, 11.5, -90);
        point2Control1 = poseFactory.of(3.5599, 37.2533, 0);
        point2Control2 = poseFactory.of(10.0948, 20.8721, 0);
        point2Segment1Start = poseFactory.of(9.5, 11.5, 90);
        point2Segment1End = poseFactory.of(9.5, 11.5, -90);
        point2Segment2Heading = poseFactory.of(9.5, 11.5, -90);
        point3 = poseFactory.of(59, 19.5, -270);
        point3Segment1Heading = poseFactory.of(59, 19.5, -90);
        point3Segment2Start = poseFactory.of(59, 19.5, -90);
        point3Segment2End = poseFactory.of(59, 19.5, 90);
        point4 = poseFactory.of(59, 122, 270);
        point4Segment2Start = poseFactory.of(59, 122, 90);
        point4Segment2End = poseFactory.of(59, 122, -90);
        point5 = poseFactory.of(46.7, 127.5, 90);
        point5Control1 = poseFactory.of(45.4511, 116.3429, 0);
        point5Segment1Start = poseFactory.of(46.7, 127.5, -90);
        point5Segment1End = poseFactory.of(46.7, 127.5, 90);
        point5Segment2Heading = poseFactory.of(46.7, 127.5, 90);
        point6 = poseFactory.of(59, 122, 270);
        point6Control1 = poseFactory.of(44.7843, 114.6846, 0);
        point6Segment1Heading = poseFactory.of(59, 122, 90);
        point6Segment2Start = poseFactory.of(59, 122, 90);
        point6Segment2End = poseFactory.of(59, 122, -90);
        point7 = poseFactory.of(14, 46.7, 180);
        point7Control1 = poseFactory.of(57.2949, 94.7167, 0);
        point7Control2 = poseFactory.of(3.4825, 128.1361, 0);
        point7Control3 = poseFactory.of(52.5494, 40.7245, 0);
        point7Segment2Start = poseFactory.of(14, 46.7, -112.6758);
        point7Segment2End = poseFactory.of(14, 46.7, 180);
        point7Segment3Heading = poseFactory.of(14, 46.7, 180);
        point8 = poseFactory.of(59, 122, -90);
        point8Control1 = poseFactory.of(40.655, 55.6617, 0);
        point8Control2 = poseFactory.of(3.012, 127.7698, 0);
        point8Control3 = poseFactory.of(58.2477, 94.2607, 0);
        point8Segment1Heading = poseFactory.of(59, 122, 180);
        point8Segment3Start = poseFactory.of(59, 122, -152.7043);
        point8Segment3End = poseFactory.of(59, 122, -90);
        point9 = poseFactory.of(15.8124, 95.8534, -177.2415);
        point9Control1 = poseFactory.of(37.366, 96.8919, 0);

    }
    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(path1, point2Control1, point2Control2, point2).heading(Interpolator.piecewise().until(0.7426, Interpolator.linear(point2Segment1Start, point2Segment1End)).until(1, Interpolator.constant(point2Segment2Heading)));
    }

    public Path path3() {
        return Paths.line(point2, point3).heading(Interpolator.piecewise().until(0.1736, Interpolator.constant(point3Segment1Heading)).until(1, Interpolator.linear(point3Segment2Start, point3Segment2End)));
    }

    public Path path4() {
        return Paths.line(point3, point4).heading(Interpolator.piecewise().until(0.7565, Interpolator.tangent).until(1, Interpolator.linear(point4Segment2Start, point4Segment2End)));
    }

    public Path path5() {
        return Paths.curve(point4, point5Control1, point5).heading(Interpolator.piecewise().until(0.4906, Interpolator.linear(point5Segment1Start, point5Segment1End)).until(1, Interpolator.constant(point5Segment2Heading)));
    }

    public Path path6() {
        return Paths.curve(point5, point6Control1, point6).heading(Interpolator.piecewise().until(0.3137, Interpolator.constant(point6Segment1Heading)).until(1, Interpolator.linear(point6Segment2Start, point6Segment2End)));
    }

    public Path path7() {
        return Paths.curve(point6, point7Control1, point7Control2, point7Control3, point7).heading(Interpolator.piecewise().until(0.8231, Interpolator.tangent).until(0.9115, Interpolator.linear(point7Segment2Start, point7Segment2End)).until(1, Interpolator.constant(point7Segment3Heading)));
    }

    public Path path8() {
        return Paths.curve(point7, point8Control1, point8Control2, point8Control3, point8).heading(Interpolator.piecewise().until(0.1046, Interpolator.constant(point8Segment1Heading)).until(0.8445, Interpolator.tangent.reverse()).until(1, Interpolator.linear(point8Segment3Start, point8Segment3End)));
    }

    public Path path9() {
        return Paths.curve(point8, point9Control1, point9).tangent();
    }
}
