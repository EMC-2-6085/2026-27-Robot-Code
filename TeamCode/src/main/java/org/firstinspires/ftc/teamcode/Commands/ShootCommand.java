package org.firstinspires.ftc.teamcode.Commands;

import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.firstinspires.ftc.teamcode.SubSystems.Mephistopheles;
import org.firstinspires.ftc.teamcode.SubSystems.Vision;
import org.firstinspires.ftc.teamcode.SubSystems.Localization;
import org.firstinspires.ftc.teamcode.SubSystems.Shooter;
import org.firstinspires.ftc.teamcode.SubSystems.Indexer;
import org.firstinspires.ftc.teamcode.Util.Constants.shooterConstants;
import java.util.List;

//drives to a shooting pose then spins up shooter and indexer
//poses are {x (m), y (m), heading (rad)}
public class ShootCommand {
    private Mephistopheles mephi;
    private Vision vision;
    private Localization localization;
    private Shooter shooter;
    private Indexer indexer;
    private int speedPct;
    private boolean isRed;
    
    //pose to drive to, null until computed
    private double[] targetPose = null;
    //finished = arrived, shotPrepared = shooter already started
    private boolean finished = false;
    private boolean shotPrepared = false;

    //speedPct = drive speed for the move, isRed picks the goal side
    public ShootCommand(Mephistopheles mephi, Vision vision, Localization localization, Shooter shooter, Indexer indexer, int speedPct, boolean isRed) {
        this.mephi = mephi;
        this.vision = vision;
        this.localization = localization;
        this.shooter = shooter;
        this.indexer = indexer;
        this.speedPct = speedPct;
        this.isRed = isRed;
    }

    //figures out where to shoot from
    public void initialize() {
        //first try to aim using the camera
        List<AprilTagDetection> detections = vision.getCamDetections();
        
        boolean visionReliable = false;
        //needs 3 or more tags in view
        if (detections != null && detections.size() > 2) {
            boolean highConfidence = true;
            for (AprilTagDetection detection : detections) {
                if (detection instanceof AprilTagSingleDetection) {
                    AprilTagSingleDetection singleDet = (AprilTagSingleDetection) detection;
                    //any tag with low confidence rejects the whole set
                    if (singleDet.decisionMargin < 75) {
                        highConfidence = false;
                        break;
                    }
                }
            }
            if (highConfidence) {
                visionReliable = true;
            }
        }

        //vision turns the tags into a shooting pose
        if (visionReliable) {
            targetPose = vision.getActiveTargetPosition(localization);
        }

        //fallback, use odometry and fixed field constants
        if (!visionReliable || targetPose == null) {
            double currentX = localization.getX();
            double currentY = localization.getY();

            //middle of the field, no valid shot so give up
            if (currentY > 1.3288 && currentY < 2.3288) {
                targetPose = null;
                finished = true; 
                shotPrepared = false;
                return;
            }

            //pieces of the fallback pose
            double targetHeading;
            double targetX;
            double targetY;

            double goalYAudience = shooterConstants.GOAL_Y_AUDIENCE;     
            double goalYBackside = shooterConstants.GOAL_Y_BACKSIDE;  

            //y above 2.3288 means backside, otherwise audience side
            boolean isBackside = (currentY >= 2.3288);
            double goalY = isBackside ? goalYBackside : goalYAudience;

            //stand SHOOT_DISTANCE from the goal facing it
            if (isBackside) {
                targetHeading = shooterConstants.GOAL_HEADING_BACKSIDE; 
                targetY = goalY - shooterConstants.SHOOT_DISTANCE;
            } else {
                targetHeading = shooterConstants.GOAL_HEADING_AUDIENCE;
                targetY = goalY + shooterConstants.SHOOT_DISTANCE;
            }
            
            //goal x depends on alliance
            if (this.isRed) {
                targetX =  shooterConstants.GOAL_X_RED;
            } else {
                targetX = shooterConstants.GOAL_X_BLUE;
            }

            //pack as {x, y, heading}
            targetPose = new double[] { targetX, targetY, targetHeading };
        }

        //new target so not finished, shot not started
        finished = false;
        shotPrepared = false;
    }

    //run every loop while shooting
    public void execute() {
        //no target yet, make one unless initialize already gave up
        if (targetPose == null) {
            if (finished) return;
            initialize();
        }

        if (targetPose != null) {
            //drive to the pose, returns true on arrival
            finished = mephi.goToPosition(targetPose[0], targetPose[1], targetPose[2], speedPct, "G01");
            //on arrival start the shooter and indexer once
            //doesnt wait for the shooter to reach speed
            if (finished && !shotPrepared) {
                shooter.prepareShot();
                indexer.spinForward();
                shotPrepared = true;
            }
        } else {
            finished = true;
        }
    }
    
    //reset state and stop the shooter, doesnt stop the indexer
    public void end() {
        targetPose = null;
        finished = false;
        shotPrepared = false;
        shooter.stop();
    }

    //true once arrived or gave up
    public boolean isFinished() {
        return finished;
    }
}