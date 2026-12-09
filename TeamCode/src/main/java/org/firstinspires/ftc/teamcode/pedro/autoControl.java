package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

public class autoControl {
    //targetCell represents the pose of the launcher location for the cell that is decided on based on Alliance (isRedSide) and location (y > 72, aka North vs South)
    Pose targetCell;

    //pose of the cell to aim at in aim only mode
    Pose targetCellAim;

    Follower follower;
    OpMode clientOpMode;

    boolean isRedSide = false;
    boolean tempOverrideLastCycle = false;
    //boolean inAuto = false;
    boolean autoLeft = false;
    boolean autoRight = false;
    boolean tempOverride = false;
    Path currentPath = null;
    Path aimOnlyPath = null;

    public void initializeAutoControl(OpMode opMode, boolean isRedSide){
        //this.follower=follower;
        follower = Constants.create(opMode.hardwareMap);
        follower.setPose(Constants.RobotConstants.start);
        targetCell = Constants.RobotConstants.redRightCell;
        this.clientOpMode=opMode;
        this.isRedSide = isRedSide;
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
            updatePath();

        } else if (autoRight) {
            targetCell = isRedSide? Constants.RobotConstants.redRightCell : Constants.RobotConstants.blueRightCell;
            updatePath();

        }

        if (!(autoLeft || autoRight)){
            Scheduler.reset();
        }
    }
    public void updateAuto(boolean tempOverride, boolean aimOnly){

        follower.update();
        //if in tempOverride, update the path to be from the new current position to targetCell, else do not change the path
        currentPath = tempOverride ? line(follower.pose(), targetCell).linear(follower.pose().heading(), targetCell.heading()) : currentPath;

        if ((autoLeft || autoRight) && !tempOverride) { //in auto and not in temporary driver override
            if (tempOverrideLastCycle) { //make sure there are no residual drive powers and scheduler is reset and updated with the current follow command

                follower.manual(0, 0, 0);
                Scheduler.reset();
                Scheduler.schedule(follow(follower, currentPath));
            }
            Scheduler.execute(); //execute the scheduler--in this case, the follow command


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
        if (aimOnly) {
            aimOnlyPath = line(follower.pose(), new Pose(follower.pose().x(), follower.pose().y(), Math.atan2(targetCellAim.y()-follower.pose().y(), targetCellAim.x()-follower.pose().x())));
            follower.manual(0, 0, 0);
            Scheduler.reset();
            Scheduler.schedule(follow(follower, aimOnlyPath));
        }
        //This one's obvious (makes sure that tempOverrideLastCycle in the next cycle
        // is whatever tempOverride is this cycle)
        tempOverrideLastCycle = tempOverride;
    }
    public void updatePath(){
        Scheduler.reset();
        currentPath = line( //sets the current path as current location -> targetCell
                follower.pose(),
                targetCell).linear(follower.pose().heading(), targetCell.heading());
        Scheduler.schedule(follow(follower, currentPath)); /* Schedule the path to the scheduler (Do not do this every cycle
                only when path has changed due to driver input) */
    }


}
