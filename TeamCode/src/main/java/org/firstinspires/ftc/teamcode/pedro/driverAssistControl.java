package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

public class driverAssistControl {
    //targetCell represents the pose of the launcher location for the cell that is decided on based on Alliance (isRedSide) and location (y > 72, aka North vs South)
    Pose targetCell;

    //pose of the cell to aim at in aim only mode
    Pose targetCellAim;

    Follower follower;
    OpMode clientOpMode;

    boolean isRedSide = false;
    boolean tempOverrideLastCycle = false;
    boolean aimOnlyLastCycle =false;
    //boolean inAuto = false;
    boolean autoLeft = false;
    boolean autoRight = false;
    boolean tempOverride = false;
    Path currentPath = null;
    Path aimOnlyPath = null;

    Command followCommand;

    public void clearAuto(){
        autoLeft = false;
        autoRight = false;
    }
    public Follower getFollower() {
        return follower;
    }
    public boolean getAutoLeft(){
        return autoLeft;
    }
    public boolean getAutoRight(){
        return autoRight;
    }
    public boolean getTempOverride(){
        return tempOverride;
    }

    public Pose getTargetCell() {
        return targetCell;
    }

    public Pose getTargetCellAim() {
        return targetCellAim;
    }

    public void initializeAutoControl(OpMode opMode, boolean isRedSide){
        //this.follower=follower;
        follower = Constants.create(opMode.hardwareMap);
        follower.setPose(isRedSide? Constants.RobotConstants.updatedRedStart : Constants.RobotConstants.updatedBlueStart);
        targetCell = Constants.RobotConstants.redRightCell;
        this.clientOpMode=opMode;
        this.isRedSide = isRedSide;
    }

    /**
     * Toggles auto alignment on or off, along with which side (left or right)
     *
     * @param leftSide true if left side, false if right side. Toggling one turns off the other.
     */
    public void toggleAuto(boolean leftSide){
        clearFollow(); //clear any previous follow command

        //Toggles auto on commanded side and turns off auto on the other side no matter what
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
            Scheduler.schedule(followCommand);

        } else if (autoRight) {
            targetCell = isRedSide? Constants.RobotConstants.redRightCell : Constants.RobotConstants.blueRightCell;
            targetCellAim = isRedSide? Constants.RobotConstants.redRightCellAim : Constants.RobotConstants.blueRightCellAim;
            updatePath();
            Scheduler.schedule(followCommand);

        }


    }
    public void updateAuto(boolean tempOverride, boolean aimOnly){


        follower.update();
        //if in tempOverride, update the path to be from the new current position to targetCell, else do not change the path
        currentPath = tempOverride||aimOnly ? line(follower.pose(), targetCell).linear(follower.pose().heading(), targetCell.heading()) : currentPath;

        if ((autoLeft || autoRight) && !tempOverride) { //in auto and not in temporary driver override
            if (tempOverrideLastCycle ) { //make sure there are no residual drive powers and scheduler is reset and updated with the current follow command

                follower.manual(0, 0, 0);
                clearFollow();
                updateFollowCommand();
                Scheduler.schedule(followCommand);
            }

            //Scheduler.execute(); //execute the scheduler--in this case, the follow command

            //if in aim only mode, path is just turning to aim
            if (aimOnly && !aimOnlyLastCycle) {
                currentPath = line(follower.pose(), new Pose(follower.pose().x(), follower.pose().y(), Math.atan2(targetCellAim.y()-follower.pose().y(), targetCellAim.x()-follower.pose().x())));
                follower.manual(0, 0, 0);
                clearFollow();
                updateFollowCommand();
                Scheduler.schedule(followCommand);
            }

            if (Math.abs(Math.hypot(follower.pose().x() - targetCell.x(), follower.pose().y() - targetCell.y()))<1.5){
                clearFollow();
                clearAuto();
            }

        } else {
            clearFollow();
            //Manual driving (either not in auto or in auto but overridden with joystick input)
            DrivePowers powers;
            if (isRedSide){
                powers = ManualDrive.fieldCentric(
                        -clientOpMode.gamepad1.left_stick_y,
                        -clientOpMode.gamepad1.left_stick_x,
                        -clientOpMode.gamepad1.right_stick_x,
                        follower.pose().heading()
                );
            } else {
               powers = ManualDrive.fieldCentric(
                        clientOpMode.gamepad1.left_stick_y,
                        clientOpMode.gamepad1.left_stick_x,
                        -clientOpMode.gamepad1.right_stick_x,
                        follower.pose().heading()
                );
            }

            ManualDrive.driveOrHold(follower, powers);
           // follower.manual(powers);
            follower.update();
        }

        //This one's obvious (makes sure that tempOverrideLastCycle in the next cycle
        // is whatever tempOverride is this cycle)
        tempOverrideLastCycle = tempOverride;
        aimOnlyLastCycle=aimOnly;
    }
    public void updatePath(){
        currentPath = line( //sets the current path as current location -> targetCell
                follower.pose(),
                targetCell).linear(follower.pose().heading(), targetCell.heading());
        updateFollowCommand();
       /*Scheduler.schedule(follow(follower, currentPath)); /* Schedule the path to the scheduler (Do not do this every cycle
                only when path has changed due to driver input) */
    }

    /**
     * Updates follow command with currentPath
     */
    public void updateFollowCommand(){
        followCommand = follow(follower, currentPath);
    }


    /**
     * Clears the follow command if it exists
     */
    public void clearFollow(){
        if (followCommand != null) {
            followCommand.cancel();
            followCommand = null;
        }
    }


}
