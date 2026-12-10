package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

/*
 * HOW THE PEDRO v3 FOLLOWER WORKS (checked in the Pedro source code):
 *   follower.follow(path)    -> drive the path. When it gets to the end it automatically HOLDS the end pose.
 *   follower.hold(pose)      -> stay at / turn to that pose
 *   follower.manual(powers)  -> joystick driving
 * Whichever one was called LAST is what the robot does. follower.update() (once per loop) is what actually moves the motors.
 *
 * We call these directly instead of using the Ivy Scheduler. The Ivy follow command only calls follower.follow() anyway,
 * and staying out of the Scheduler means we never need Scheduler.reset() here (reset was also killing the launch cycle).
 */
public class autoControl {
    //targetCell represents the pose of the launcher location for the cell that is decided on based on Alliance (isRedSide) and which button was pressed (x = left, b = right)
    Pose targetCell;

    //pose of the cell to aim at in aim only mode
    Pose targetCellAim;

    Follower follower;
    OpMode clientOpMode;

    boolean isRedSide = false;
    boolean tempOverrideLastCycle = false;
    boolean aimOnlyLastCycle = false;
    boolean autoLeft = false;
    boolean autoRight = false;
    Path currentPath = null;

    public void initializeAutoControl(OpMode opMode, boolean isRedSide){
        follower = Constants.create(opMode.hardwareMap);
        //IMPORTANT: this tells the robot it is at the start pose (8, 136, facing 0).
        //If the robot is NOT really sitting there when init is pressed, every auto align target will be off / in the wrong direction.
        follower.setPose(Constants.RobotConstants.start);
        this.clientOpMode=opMode;
        this.isRedSide = isRedSide;
        //default to the right cell for our alliance (targetCellAim MUST be set or aim only crashes)
        targetCell = isRedSide? Constants.RobotConstants.redRightCell : Constants.RobotConstants.blueRightCell;
        targetCellAim = isRedSide? Constants.RobotConstants.redRightCellAim : Constants.RobotConstants.blueRightCellAim;
    }
    public void toggleAuto(boolean leftSide){
        if (leftSide){
            autoLeft = !autoLeft;
            autoRight = false;
        } else {
            autoRight = !autoRight;
            autoLeft = false;
        }
        if (autoLeft) {
            targetCell = isRedSide? Constants.RobotConstants.redLeftCell : Constants.RobotConstants.blueLeftCell;
            targetCellAim = isRedSide? Constants.RobotConstants.redLeftCellAim : Constants.RobotConstants.blueLeftCellAim;
            updatePath();

        } else if (autoRight) {
            targetCell = isRedSide? Constants.RobotConstants.redRightCell : Constants.RobotConstants.blueRightCell;
            targetCellAim = isRedSide? Constants.RobotConstants.redRightCellAim : Constants.RobotConstants.blueRightCellAim;
            updatePath();

        }
        //when auto is turned off, updateAuto() switches the follower back to manual driving on this same cycle
    }
    public void updateAuto(boolean tempOverride, boolean aimOnly){

        follower.update();

        if (aimOnly) {
            //turn in place to face targetCellAim. Only send this on the FIRST cycle the button is held
            //(sending it every cycle restarts it every cycle).
            //Uses hold() instead of a path: a path from a spot to the same spot is a zero length line, and Pedro throws an error (crash) for that.
            if (!aimOnlyLastCycle) {
                double aimHeading = Math.atan2(targetCellAim.y()-follower.pose().y(), targetCellAim.x()-follower.pose().x());
                follower.hold(new Pose(follower.pose().x(), follower.pose().y(), aimHeading));
            }

        } else if ((autoLeft || autoRight) && !tempOverride) { //in auto and not in temporary driver override
            if (tempOverrideLastCycle || aimOnlyLastCycle) { //driver just let go: start a new path from where the robot is now
                updatePath();
            }
            //otherwise do nothing: the follower keeps following the path (and holds the cell once it gets there)

        } else {
            //Manual driving (either not in auto or in auto but overridden with joystick input)
            DrivePowers powers = ManualDrive.fieldCentric(
                    -clientOpMode.gamepad1.left_stick_y,
                    -clientOpMode.gamepad1.left_stick_x,
                    -clientOpMode.gamepad1.right_stick_x,
                    follower.pose().heading()
            );
            follower.manual(powers);
        }

        //telemetry so you can SEE what auto is doing while testing
        //(subsystemControl.updateAll() calls telemetry.update(), so these show up on the driver station)
        clientOpMode.telemetry.addData("Auto", autoLeft ? "LEFT (x / square)" : autoRight ? "RIGHT (b / circle)" : "OFF");
        clientOpMode.telemetry.addData("Driver override", tempOverride);
        clientOpMode.telemetry.addData("Follower mode", follower.mode()); //FOLLOW = driving the path, HOLD = holding a spot, MANUAL = joysticks
        clientOpMode.telemetry.addData("Robot X", follower.pose().x());
        clientOpMode.telemetry.addData("Robot Y", follower.pose().y());
        clientOpMode.telemetry.addData("Robot heading (deg)", Math.toDegrees(follower.pose().heading())); //0 to 360, so -90 shows as 270
        clientOpMode.telemetry.addData("Target", targetCell.x() + ", " + targetCell.y() + ", " + Math.toDegrees(targetCell.heading()));
        clientOpMode.telemetry.addData("Sticks (LX, LY, RX)", clientOpMode.gamepad1.left_stick_x + ", " + clientOpMode.gamepad1.left_stick_y + ", " + clientOpMode.gamepad1.right_stick_x);

        //This one's obvious (makes sure that tempOverrideLastCycle / aimOnlyLastCycle in the next cycle
        // is whatever tempOverride / aimOnly is this cycle)
        tempOverrideLastCycle = tempOverride;
        aimOnlyLastCycle = aimOnly;
    }
    //tells the robot it is at the start pose again (robot must really be in the start corner, facing the start direction)
    public void resetPose(){
        follower.setPose(Constants.RobotConstants.start);
        if (autoLeft || autoRight) {
            updatePath(); //the old path was planned from the wrong position, so plan it again
        }
    }

    public void updatePath(){
        //if we are already basically at the cell, just hold it (a path from a spot to the same spot crashes)
        if (follower.pose().distance(targetCell) < 1) {
            follower.hold(targetCell);
            return;
        }
        currentPath = line( //sets the current path as current location -> targetCell
                follower.pose(),
                targetCell).linear(follower.pose().heading(), targetCell.heading());
        follower.follow(currentPath); //start following it (only do this when the path changes, NOT every cycle)
    }


}
