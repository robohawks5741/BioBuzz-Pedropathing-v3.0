package org.firstinspires.ftc.teamcode.pedro.realOpModes;


import static org.firstinspires.ftc.teamcode.pedro.Constants.RobotConstants.launchRPM;
import static java.lang.Math.clamp;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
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
    Command launchCycle = null;
    boolean backLastCycle = false;

    @Override
    public void runOpMode() throws InterruptedException {
        //the scheduler is static, so clear out commands left over from the last OpMode (same as dasPathTest1 does)
        Scheduler.reset();

        autoController.initializeAutoControl(this,isRedSide);

        subsystemController.initializeSubsystems(this);
        waitForStart();
        while (opModeIsActive()) {
            //manual launcher control
            if (gamepad1.y) {
                subsystemController.submitSubSysRequest(launchRPM, Constants.feedPriorities.driver, 1);
            } else {
                subsystemController.submitSubSysRequest(0, Constants.feedPriorities.driver, 1);
            }

            //toggle auto using x and b buttons (PlayStation: x = SQUARE = left cell, b = CIRCLE = right cell)
            if (gamepad1.xWasPressed()) {
                autoController.toggleAuto(true);
            } else if (gamepad1.bWasPressed()) {
                autoController.toggleAuto(false);
            }

            //pose reset: put the robot in the start corner, facing the same way as the red auto start, and press back (SHARE on PlayStation).
            //Use this whenever the robot position on telemetry doesn't match where the robot really is.
            if (gamepad1.back && !backLastCycle) {
                autoController.resetPose();
            }
            backLastCycle = gamepad1.back;

            //tempOverride is true if there is any input on any of the sticks
            //tempOverride is used when the driver overrides the auto pathing while in auto mode temporarily
            //uses a deadzone (0.1, same "is the driver touching it" threshold Pedro's own ManualDrive uses) instead of != 0,
            //because a stick that drifts even a tiny bit would flip override on and off by itself.
            //Every flip stopped the path and restarted it from scratch = the robot jiggles / goes and pauses.
            //If the "Sticks" telemetry shows a resting stick above 0.1, raise this number.
            tempOverride = (Math.abs(gamepad1.left_stick_x) > 0.1 || Math.abs(gamepad1.left_stick_y) > 0.1 || Math.abs(gamepad1.right_stick_x) > 0.1 || gamepad1.right_bumper);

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
            //launchCycle() builds a NEW command every call, so keep the one we scheduled to be able to cancel it
            if (gamepad1.aWasPressed()) {
                if (launchCycle != null && launchCycle.isScheduled()) {
                    launchCycle.cancel();
                } else {
                    launchCycle = subsystemController.launchCycle();
                    launchCycle.schedule();
                }
            }

            subsystemController.updateAll();
        }



    }
}
