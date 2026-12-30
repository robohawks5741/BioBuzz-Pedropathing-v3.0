package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Configurable
public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, driveConfig),
                new Foresight(foresightConfig)
        );
    }
    public static MecanumConfig driveConfig = new MecanumConfig(
            c -> {
                c.frontLeftName.set("fl");
                c.backLeftName.set("bl");
                c.frontRightName.set("fr");
                c.backRightName.set("br");

                c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
            }
    );
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-2.2625379487285464);
        c.yPodOffset.set(-0.03949935511341245);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3560821787107597);
                Controller secondaryTranslationalForward = Controller.proportional(0.131562850342576);
                Controller primaryTranslationalLateral = Controller.proportional(0.5477763813322977);
                Controller secondaryTranslationalLateral = Controller.proportional(0.202388736047804);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01278668492774844));
                c.brake.set(Controller.proportionalFeedforward(0.010868682188586174));

                c.headingFeedback.set(Controller.proportional(5.221782891523806));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05682952809374199, 0.005336608035632725));

                c.linearBrakeCoefficients.set(Matrix.diag(0.05844967251516121, 0.05040398089407204));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0023493038111848824, 0.0021884664295532936));

                c.maxAchievableForwardVelocity.set(65.81273337560503);
                c.maxAchievableStrafeVelocity.set(53.90796903300943);
                c.naturalForwardDeceleration.set(35.40090601730021);
                c.naturalStrafeDeceleration.set(61.22238554402921);
            }
    );
    @Configurable

    public static class RobotConstants {
        public static int selectedPath = 0;

        public static double AALaunchRPM = 1915;
        public static double closeLaunchRPM = 1890;
        public static double farLaunchRPM = 2000;

        public static double LaunchInterpolatorM = 10.71;
        public static double LaunchInterpolatorB = 1567.59;
        public static double idlePower = 0.625;
        public static double intakepow = 0.775;

        public static double intakeTPR = 145.1;
        public static double launchTPR = 28;


        public static PoseFactory poseFactory = PoseFactory.degrees();

        public static Pose redLeftCellAim = poseFactory.of(58, 96, 0);
        public static Pose redRightCellAim = poseFactory.of(58, 46, 0);
        public static Pose blueRightCellAim = poseFactory.of(86, 96, 0);
        public static Pose blueLeftCellAim = poseFactory.of(86, 46, 0);



        public static Pose redStart = poseFactory.of(10.5, 133.25, 0);
        public static Pose blueStart = poseFactory.of(131,9,180);
        public static Pose updatedRedStart = poseFactory.of(9, 132.5, 0);
        public static Pose updatedBlueStart = poseFactory.of(132,8.5,180);
        public static Pose redLeftCell = poseFactory.of(68, 125, -90);
        public static Pose redRightCell = poseFactory.of(66, 13, 90);
        public static Pose blueRightCell = poseFactory.of(76, 126, -90);
        public static Pose blueLeftCell = poseFactory.of(76, 18, 90);
        public static Pose resetRed = poseFactory.of(25, 132, 180);
        public static Pose resetBlue = poseFactory.of(114.5, 9, 0);

    }

    @Configurable
    public static class feedPriorities {
        public static int launchCycle = 2;
        public static int atCapacity = 1;
        public static int driver = 0;
    }
}