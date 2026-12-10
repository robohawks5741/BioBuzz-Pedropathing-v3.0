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
        //Restored to the values that worked from Oct 20 to Dec 1 (12-09: the Y direction had been flipped to FORWARD,
        //which mirrors left/right and made auto align drive the same wrong way and jiggle).
        //xPodOffset = how far SIDEWAYS the forward (X) pod is from center (left = +). Moving that pod toward the front/back does NOT change it.
        //yPodOffset = how far FORWARD the strafe (Y) pod is from center (forward = +).
        //Check: push the robot forward -> X goes up. Push it to its left -> Y goes up. Turn it left -> heading goes up.
        c.xPodOffset.set(5.595218928780143);
        c.yPodOffset.set(0.7323192235991711);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                //Restored to the Dec 1 tuning (the 12-09 re-tune was done while the odometry was wrong, so those numbers were bad too)
                Controller primaryTranslationalForward = Controller.proportional(0.1866017019257954);
                Controller secondaryTranslationalForward = Controller.proportional(0.06894434277227583);
                Controller primaryTranslationalLateral = Controller.proportional(0.21698406601829842);
                Controller secondaryTranslationalLateral = Controller.proportional(0.08016981447273541);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01450348868371092));
                c.brake.set(Controller.proportionalFeedforward(0.012327965381154282));

                c.headingFeedback.set(Controller.proportional(3.1516857615952887));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.035178249439946734, 0.004353428208947162));

                c.linearBrakeCoefficients.set(Matrix.diag(0.06703500652155797, 0.045091123233582504));
                c.quadraticBrakeCoefficients.set(Matrix.diag(8.156958293523568E-4, 0.0015219858943972557));

                c.maxAchievableForwardVelocity.set(74.64342126028554);
                c.maxAchievableStrafeVelocity.set(64.51809595557175);
                c.naturalForwardDeceleration.set(56.31050512905357);
                c.naturalStrafeDeceleration.set(85.56269651583192);
            }
    );
    @Configurable

    public static class RobotConstants {
        public static int selectedPath = 0;

        public static double launchRPM = 2025;
        public static double idlePower = 0.5;

        public static double intakeTPR = 145.1;
        public static double launchTPR = 28;

        public static PoseFactory poseFactory = PoseFactory.degrees();

        public static Pose redLeftCellAim = poseFactory.of(58, 96, 0);
        public static Pose redRightCellAim = poseFactory.of(58, 46, 0);
        public static Pose blueRightCellAim = poseFactory.of(86, 96, 0);
        public static Pose blueLeftCellAim = poseFactory.of(86, 46, 0);

        public static Pose start = poseFactory.of(8, 136, 0);
        public static Pose redLeftCell = poseFactory.of(58, 110, -90);
        public static Pose redRightCell = poseFactory.of(58, 32, 90);
        public static Pose blueRightCell = poseFactory.of(86, 110, -90);
        public static Pose blueLeftCell = poseFactory.of(86, 32, 90);

    }

    @Configurable
    public static class feedPriorities {
        public static int launchCycle = 2;
        public static int atCapacity = 1;
        public static int driver = 0;
    }
}