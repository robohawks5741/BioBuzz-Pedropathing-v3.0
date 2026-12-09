package org.firstinspires.ftc.teamcode.pedro.realOpModes;


import static org.firstinspires.ftc.teamcode.pedro.Constants.RobotConstants.launchRPM;
import static java.lang.Math.clamp;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.autoControl;
import org.firstinspires.ftc.teamcode.pedro.subsystemControl;
@TeleOp(name = "TeleRed")
public class TeleRed extends LinearOpMode {
    boolean isRedSide = true; // true if red side, false if blue side
    Follower follower;
    autoControl autoController = new autoControl();
    subsystemControl subsystemController = new subsystemControl();
    boolean tempOverride = false;
    boolean aimOnly = false;
    //latches true the first time any gamepad1 input reaches the opmode, so the Driver Station can
    //show whether the gamepad is actually paired or whether the problem is further down in code
    boolean sawGamepadInput = false;

    @Override
    public void runOpMode() throws InterruptedException {

        autoController.initializeAutoControl(this,isRedSide);
        //Claims the launch motors, feed motor, launch door and voltage sensor from the hardware map.
        //Without this every subsystem handle is null and nothing downstream of a request moves.
        subsystemController.initializeSubsystems(this);

        waitForStart();
        while (opModeIsActive()) {
            //manual launcher control
            if (gamepad1.y) {
                subsystemController.submitSubSysRequest(launchRPM, Constants.feedPriorities.driver, 1);
            } else {
                subsystemController.submitSubSysRequest(0, Constants.feedPriorities.driver, 1);
            }

            //toggle auto using x and b buttons
            if (gamepad1.xWasPressed()) {
                autoController.toggleAuto(true);
            } else if (gamepad1.bWasPressed()) {
                autoController.toggleAuto(false);
            }

            //tempOverride is true if there is any input on any of the sticks
            //tempOverride is used when the driver overrides the auto pathing while in auto mode temporarily
            tempOverride = (gamepad1.left_stick_x != 0 || gamepad1.left_stick_y != 0 || gamepad1.right_stick_x != 0 || gamepad1.right_bumper);

            aimOnly = gamepad1.right_bumper;
            autoController.updateAuto(tempOverride, aimOnly);

            //manual launcher door control
            if (gamepad1.leftBumperWasPressed()) {
                subsystemController.submitSubSysRequest(subsystemController.launchDoorOpen, Constants.feedPriorities.driver, 2);
            } else if (gamepad1.rightBumperWasPressed()) {
                subsystemController.submitSubSysRequest(subsystemController.launchDoorClosed, Constants.feedPriorities.driver, 2);
            }

            //manual feed control
            subsystemController.submitSubSysRequest(clamp(gamepad1.right_trigger - gamepad1.left_trigger, -1, 1), Constants.feedPriorities.driver, 0);


            //toggles launch cycle
            if (gamepad1.aWasPressed()) {
                if (!subsystemController.launchCycle().isScheduled()) {
                    subsystemController.launchCycle().schedule();
                } else {
                    subsystemController.launchCycle().cancel();
                }
            }

            if (tempOverride || gamepad1.a || gamepad1.b || gamepad1.x || gamepad1.y
                    || gamepad1.left_trigger > 0 || gamepad1.right_trigger > 0 || gamepad1.left_bumper) {
                sawGamepadInput = true;
            }

            //If these read 0.00 while you are pushing the sticks, the gamepad is not reaching the
            //opmode at all and it is a Driver Station pairing problem, not a code problem.
            telemetry.addData("gamepad1 seen", sawGamepadInput);
            telemetry.addData("sticks LY/LX/RX", "%.2f / %.2f / %.2f",
                    gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
            telemetry.addData("tempOverride", tempOverride);
            telemetry.addData("aimOnly", aimOnly);
            telemetry.addData("Target RPM", subsystemController.targetRPM);
            telemetry.addData("Current RPM", subsystemController.launchMotor.getVelocity() * (60.0 / 28.0));
            telemetry.addData("launchCycle.isScheduled", subsystemController.launchCycle().isScheduled());
            telemetry.addData("Robot X", autoController.follower.pose().x());
            telemetry.addData("Robot Y", autoController.follower.pose().y());
            telemetry.addData("Robot Heading", Math.toDegrees(autoController.follower.pose().heading()));

            /* Must be last in the loop, and must be called every cycle: this is what actually
               drives the feed/launch/door hardware from the requests submitted above, and it is
               also the single Scheduler.execute() that steps the launch cycle and the follower's
               path commands. */
            subsystemController.updateAll();
        }



    }
}
