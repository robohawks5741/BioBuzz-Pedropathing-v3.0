package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import static java.lang.Math.clamp;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

public class autoControl {
    //targetCell represents the pose of the launcher location for the cell that is decided on based on Alliance (isRedSide) and side (left/right from the driver's perspective)
    Pose targetCell;

    //pose of the cell to aim at in aim only mode
    Pose targetCellAim;

    //public so opmodes in other packages (realOpModes) can read the pose for telemetry
    public Follower follower;
    OpMode clientOpMode;

    boolean isRedSide = false;
    boolean tempOverrideLastCycle = false;
    //boolean inAuto = false;
    boolean autoLeft = false;
    boolean autoRight = false;
    Path currentPath = null;

    /* Aim-only heading controller gains. Aim only used to be a line() path from the current pose to
       the same x/y with a different heading -- a zero-length path, whose tangent is (0,0), so
       normalizing it hands the follower NaN powers. A plain proportional turn does the same job
       without the degenerate geometry. */
    public double aimKp = 1.2;              //power per radian of heading error
    public double aimMaxPower = 0.6;        //cap so it can't snap around at full power
    public double aimDeadbandDegrees = 1.5; //stop correcting once it's this close

    /* The follow commands that are currently on the scheduler, held onto so they can be
       cancelled individually. Do NOT use Scheduler.reset() for this -- the scheduler is global,
       so resetting it also kills subsystemControl's commands (spinTo, launchCycle), which would
       leave the launch cycle's setEnd() unrun and the feed locked at launchCycle priority. */
    Command followCommand = null;

    public void initializeAutoControl(OpMode opMode, boolean isRedSide){
        //this.follower=follower;
        follower = Constants.create(opMode.hardwareMap);
        follower.setPose(Constants.RobotConstants.start);
        this.clientOpMode=opMode;
        this.isRedSide = isRedSide;

        /* Pick a default target cell so targetCell/targetCellAim are never null before the driver
           has chosen a side with x/b. Without this, the first stick input (or right bumper) threw
           an NPE and killed the opmode. Defaults to whichever cell is on the robot's half of the
           field: red's left cell is north (y=110), blue's left cell is south (y=32). */
        selectTargets(isRedSide == (follower.pose().y() > 72));
    }

    /**
     * Sets both the drive-to pose and the aim-at pose for one launch cell.
     * @param leftSide true for the alliance's left cell, false for its right cell
     */
    private void selectTargets(boolean leftSide) {
        if (leftSide) {
            targetCell = isRedSide ? Constants.RobotConstants.redLeftCell : Constants.RobotConstants.blueLeftCell;
            targetCellAim = isRedSide ? Constants.RobotConstants.redLeftCellAim : Constants.RobotConstants.blueLeftCellAim;
        } else {
            targetCell = isRedSide ? Constants.RobotConstants.redRightCell : Constants.RobotConstants.blueRightCell;
            targetCellAim = isRedSide ? Constants.RobotConstants.redRightCellAim : Constants.RobotConstants.blueRightCellAim;
        }
    }

    public void toggleAuto(boolean leftSide){
        if (leftSide){
            autoLeft = !autoLeft;
            autoRight = false;
        } else {
            autoRight = !autoRight;
            autoLeft = false;
        }
        if (autoLeft || autoRight) {
            selectTargets(autoLeft);
            /* Don't schedule the path here -- updateAuto() schedules it on the next cycle (and
               rebuilds it from the pose at that moment). Scheduling here as well used to stack a
               second follow command on the scheduler every time auto was toggled back on. */
        } else {
            //auto was toggled off, so stop following and hand the drivetrain back to the driver
            cancelFollow();
        }
    }

    public void updateAuto(boolean tempOverride, boolean aimOnly){
        /* Must be first, and must run every single cycle. follower.manual(...) and the follow
           commands only STAGE drive powers -- update() is what reads the localizer and actually
           writes those powers to the motors. Without it the sticks do nothing and pose() stays
           frozen at the start pose, which also breaks field-centric drive and all pathing. */
        follower.update();

        if (aimOnly) {
            //Aim only: hold position and turn in place until the robot faces the target cell
            cancelFollow();
            follower.manual(0, 0, aimTurnPower());
        } else {
            if ((autoLeft || autoRight) && !tempOverride) { //in auto and not in temporary driver override
                if (followCommand == null) { /* either auto was just turned on or the driver just
                       let go of the sticks, so make sure there are no residual drive powers and
                       build a fresh path from where the robot actually is now */
                    follower.manual(0, 0, 0);
                    updatePath();
                }
            } else {
                //Manual driving (either not in auto or in auto but overridden with joystick input)
                cancelFollow();
                DrivePowers powers = ManualDrive.fieldCentric(
                        -clientOpMode.gamepad1.left_stick_y,
                        -clientOpMode.gamepad1.left_stick_x,
                        -clientOpMode.gamepad1.right_stick_x,
                        follower.pose().heading()
                );
                follower.manual(powers);
            }
        }

        /* Scheduler.execute() is deliberately NOT called here. The scheduler is global and must be
           stepped exactly once per loop; subsystemControl.updateAll() owns that call. */

        //This one's obvious (makes sure that tempOverrideLastCycle in the next cycle
        // is whatever tempOverride is this cycle)
        tempOverrideLastCycle = tempOverride;
    }

    /**
     * Builds the path from the robot's current pose to targetCell and schedules it,
     * replacing any follow command that is already running.
     */
    public void updatePath(){
        cancelFollow();
        /* A line() path whose endpoints are the same point has no tangent, so don't build one if
           the robot is already sitting on the cell -- it would feed the follower NaN powers. */
        if (Math.hypot(targetCell.x() - follower.pose().x(), targetCell.y() - follower.pose().y()) < 1.0) {
            follower.manual(0, 0, 0);
            return;
        }
        currentPath = line( //sets the current path as current location -> targetCell
                follower.pose(),
                targetCell).linear(follower.pose().heading(), targetCell.heading());
        followCommand = follow(follower, currentPath);
        Scheduler.schedule(followCommand); /* Schedule the path to the scheduler (Do not do this every cycle
                only when path has changed due to driver input) */
    }

    /**
     * Cancels the drive-to-cell follow command if one is running. followCommand is nulled out so
     * updateAuto() knows it needs to schedule a new one when it next re-enters auto.
     */
    private void cancelFollow() {
        if (followCommand != null) {
            followCommand.cancel();
            followCommand = null;
        }
    }

    /**
     * Proportional turn power that points the robot at targetCellAim.
     * @return turn power in [-aimMaxPower, aimMaxPower], 0 once inside the deadband
     */
    private double aimTurnPower() {
        double targetHeading = Math.atan2(
                targetCellAim.y() - follower.pose().y(),
                targetCellAim.x() - follower.pose().x());

        //wrap the error into [-pi, pi] so it always turns the short way round
        double error = targetHeading - follower.pose().heading();
        error = Math.atan2(Math.sin(error), Math.cos(error));

        if (Math.abs(error) < Math.toRadians(aimDeadbandDegrees)) {
            return 0;
        }
        return clamp(error * aimKp, -aimMaxPower, aimMaxPower);
    }
}
