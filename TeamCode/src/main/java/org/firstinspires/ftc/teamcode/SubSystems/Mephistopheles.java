package org.firstinspires.ftc.teamcode.SubSystems;

import org.firstinspires.ftc.teamcode.SubSystems.Localization.TagPose;
import org.firstinspires.ftc.teamcode.Util.Constants.mephiConstants;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.Commands.IntakeCommand;
import org.firstinspires.ftc.teamcode.Commands.ForwardIndexCommand;
import org.firstinspires.ftc.teamcode.Commands.BackwardIndexCommand;
import org.firstinspires.ftc.teamcode.Commands.OhShitCommand;
import org.firstinspires.ftc.teamcode.Util.Constants.intakeArmConstants;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

public class Mephistopheles {

    private final Localization localization;
    private final MotorPID leftRearPID, rightRearPID, leftFrontPID, rightFrontPID;

    private long targetStartTime = 0;
    private double lastTargetX = Double.NaN;
    private double lastTargetY = Double.NaN;

    private double lastHeadingError = 0;
    private long lastHeadingTime = System.currentTimeMillis();
    
    private Intake intake;
    private IntakeArm intakeArm;
    private Indexer indexer;
    
    private IntakeCommand raiseCommand;
    private IntakeCommand lowerCommand;
    private IntakeCommand inCommand;
    private ForwardIndexCommand forwardIndex;
    private BackwardIndexCommand backwardIndex;
    private OhShitCommand ohShitCommand;

    public Mephistopheles(HardwareMap hardwareMap,
                          Localization localization,
                          MotorPID leftRearPID,
                          MotorPID rightRearPID,
                          MotorPID leftFrontPID,
                          MotorPID rightFrontPID,
                          Intake intake,
                          IntakeArm intakeArm,
                          Indexer indexer) {
        this.localization = localization;
        this.leftRearPID = leftRearPID;
        this.rightRearPID = rightRearPID;
        this.leftFrontPID = leftFrontPID;
        this.rightFrontPID = rightFrontPID;
        this.intake = intake;
        this.intakeArm = intakeArm;
        this.indexer = indexer;

        this.raiseCommand = new IntakeCommand(intakeArm, intake, intakeArmConstants.ARM_UP_RADIANS);
        this.lowerCommand = new IntakeCommand(intakeArm, intake, intakeArmConstants.ARM_DOWN_RADIANS);
        this.inCommand = new IntakeCommand(intakeArm, intake, intakeArmConstants.ARM_IN_RADIANS);
        this.forwardIndex = new ForwardIndexCommand(indexer);
        this.backwardIndex = new BackwardIndexCommand(indexer);
        this.ohShitCommand = new OhShitCommand(intake, intakeArm, indexer, null);
    }

    private double normalizeAngle(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }

    public boolean goToPosition(double targetX, double targetY, double targetHeading, int speedPct, String motionType) {

        if (targetX != lastTargetX || targetY != lastTargetY) {
            targetStartTime = System.currentTimeMillis();
            lastTargetX = targetX;
            lastTargetY = targetY;
            lastHeadingError = normalizeAngle(targetHeading - localization.getHeading());
            lastHeadingTime = System.currentTimeMillis();
        }

        double dx = targetX - localization.getX();
        double dy = targetY - localization.getY();
        double distance = Math.hypot(dx, dy);

        long currentTime = System.currentTimeMillis();
        double dt = (currentTime - lastHeadingTime) / 1000.0;
        if (dt <= 0 || dt > 0.1) dt = 0.02;

        double headingError = normalizeAngle(targetHeading - localization.getHeading());
        double headingDerivative = (headingError - lastHeadingError) / dt;

        double kP_turn = mephiConstants.TURN_SCALE; 
        double kD_turn = mephiConstants.TURN_D;

        double rotationPower = (headingError * kP_turn) + (headingDerivative * kD_turn);

        lastHeadingError = headingError;
        lastHeadingTime = currentTime;

        double heading = localization.getHeading();
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);

        double forwardError = dx * sin + dy * cos;
        double strafeError  = -(dx * cos - dy * sin);

        double forwardPower  = forwardError * mephiConstants.FORWARD_SCALE;
        double strafePower   = strafeError * mephiConstants.STRAFE_SCALE;

        double leftFrontPower  = forwardPower + strafePower + rotationPower;
        double leftRearPower   = forwardPower - strafePower + rotationPower;
        double rightFrontPower = forwardPower - strafePower - rotationPower;
        double rightRearPower  = forwardPower + strafePower - rotationPower;

        double speedMultiplier = speedPct / 100.0;
        leftFrontPower *= speedMultiplier;
        leftRearPower  *= speedMultiplier;
        rightFrontPower*= speedMultiplier;
        rightRearPower *= speedMultiplier;

        leftFrontPower  = Math.max(-1.0, Math.min(1.0, leftFrontPower));
        leftRearPower   = Math.max(-1.0, Math.min(1.0, leftRearPower));
        rightFrontPower = Math.max(-1.0, Math.min(1.0, rightFrontPower));
        rightRearPower  = Math.max(-1.0, Math.min(1.0, rightRearPower));

        leftFrontPID.setPower(leftFrontPower);
        leftRearPID.setPower(leftRearPower);
        rightFrontPID.setPower(rightFrontPower);
        rightRearPID.setPower(rightRearPower);

        leftFrontPID.periodic();
        leftRearPID.periodic();
        rightFrontPID.periodic();
        rightRearPID.periodic();

        boolean isRapid = "G00".equals(motionType);
        double positionTolerance = isRapid ? 0.20 : 0.08;
        double headingTolerance  = isRapid ? 0.15 : 0.05;

        boolean positionReached = distance < positionTolerance;
        boolean headingReached  = Math.abs(headingError) < headingTolerance;

        if (positionReached && headingReached) {
            lastTargetX = Double.NaN;
            lastTargetY = Double.NaN;
            return true;
        }

        return false;
    }

    public boolean goToPosition(double targetX, double targetY, double targetHeading, int speedPct) {
        return goToPosition(targetX, targetY, targetHeading, speedPct, "G01");
    }

    public boolean goToPosition(double targetX, double targetY, double targetHeading) {
        return goToPosition(targetX, targetY, targetHeading, 100, "G01");
    }

    public void resetPIDs() {
        leftFrontPID.reset();
        leftRearPID.reset();
        rightFrontPID.reset();
        rightRearPID.reset();
    }

    public void handleMCode(int code) {
        if (code == -1) return;

        switch (code) {
            case 1:
                inCommand.execute();
                break;
            case 2:
                lowerCommand.execute();
                break;
            case 3:
                raiseCommand.execute();
                break;
            default:
                break;
        }
    }

    public void stop() {
        leftFrontPID.stop();
        leftRearPID.stop();
        rightFrontPID.stop();
        rightRearPID.stop();
    }

    public static class PathConfig {
        public List<PathPoint> targets = new ArrayList<>();
        public double xOffset = 0.0;
        public double yOffset = 0.0;
        
        public boolean hasStartPoint = false;
        public double startX = 0.0;
        public double startY = 0.0;
        public double startHeading = 0.0;
        public String debugLog = "";

        public PathConfig(String fileName) {
            File dir = new File("/sdcard/FIRST/MephiFiles/AutoPaths");
            File file = new File(dir, fileName);

            debugLog = "Path: " + file.getAbsolutePath() + " | Exists: " + file.exists();

            if (!file.exists()) return;

            try (BufferedReader br = new BufferedReader(new FileReader(file))) {
                String line;

                while ((line = br.readLine()) != null) {
                    line = line.replace("\r", "").replace("\uFEFF", "").trim();
                    if (line.isEmpty()) continue;

                    if (line.startsWith("; OFFSETS:")) {
                        String[] tokens = line.substring(10).trim().split("\\s+");
                        for (String token : tokens) {
                            if (token.startsWith("X=")) xOffset = Double.parseDouble(token.substring(2));
                            if (token.startsWith("Y=")) yOffset = Double.parseDouble(token.substring(2));
                        }
                        continue;
                    }

                    if (line.startsWith("; START:")) {
                        String[] rawParts = line.substring(7).trim().split("[:\\s,]+");
                        List<Double> nums = new ArrayList<>();
                        for (String p : rawParts) {
                            try {
                                nums.add(Double.parseDouble(p));
                            } catch (NumberFormatException ignored) {}
                        }

                        if (nums.size() >= 3) {
                            startX = nums.get(0);
                            startY = nums.get(1);
                            startHeading = Math.toRadians(nums.get(2));
                            hasStartPoint = true;
                        }
                        continue;
                    }

                    if (line.startsWith(";")) continue;

                    if (line.startsWith("G") || line.startsWith("g")) {
                        String[] tokens = line.split("\\s+");
                        double x = 0.0, y = 0.0, heading = 0.0;
                        int speedPct = 100, mCode = -1;
                        String motionType = "G01";

                        for (String token : tokens) {
                            if (token.isEmpty()) continue;
                            String upperToken = token.toUpperCase();
                            
                            if (upperToken.startsWith("G00") || upperToken.equals("G0")) {
                                motionType = "G00";
                                continue;
                            } else if (upperToken.startsWith("G01") || upperToken.equals("G1")) {
                                motionType = "G01";
                                continue;
                            }

                            if (token.length() < 2) continue;
                            char cmd = Character.toUpperCase(token.charAt(0));
                            
                            String val = token.substring(1).replaceAll("[^0-9.\\-]", "");
                            if (val.isEmpty()) continue;

                            switch (cmd) {
                                case 'X': x = Double.parseDouble(val) + xOffset; break;
                                case 'Y': y = Double.parseDouble(val) + yOffset; break;
                                case 'Z': heading = Math.toRadians(Double.parseDouble(val)); break;
                                case 'F': speedPct = Integer.parseInt(val); break;
                                case 'M': mCode = Integer.parseInt(val); break;
                            }
                        }

                        targets.add(new PathPoint(x, y, heading, speedPct, mCode, motionType));
                    }
                }
                debugLog += " | Loaded " + targets.size() + " points.";
            } catch (Exception e) {
                debugLog += " | Error: " + e.getMessage();
                e.printStackTrace();
            }
        }

        public static class PathPoint {
            public double x, y, heading;
            public int speedPct = 100;
            public int mCode = -1;
            public String motionType = "G01";

            public PathPoint(double x, double y, double heading) {
                this.x = x;
                this.y = y;
                this.heading = heading;
            }

            public PathPoint(double x, double y, double heading, int speedPct, int mCode, String motionType) {
                this.x = x;
                this.y = y;
                this.heading = heading;
                this.speedPct = speedPct;
                this.mCode = mCode;
                this.motionType = motionType != null ? motionType : "G01";
            }
        }
    }

    public static class MephistophelesPath {

        private final Mephistopheles mephi;
        private final Localization loc;
        public final PathConfig config;

        private int targetIndex = 0;

        public MephistophelesPath(Mephistopheles mephi, Localization loc, PathConfig config){
            this.mephi = mephi;
            this.loc = loc;
            this.config = config;

            if (config.hasStartPoint) {
                loc.setX(config.startX);
                loc.setY(config.startY);
            }
        }

        public boolean follow(){
            if(targetIndex >= config.targets.size()) return true;

            PathConfig.PathPoint target = config.targets.get(targetIndex);
            boolean reached = mephi.goToPosition(target.x, target.y, target.heading, target.speedPct, target.motionType);

            if(reached){
                mephi.handleMCode(target.mCode);
                targetIndex++;
            }
            return false;
        }
    }
}