package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.Robot.Robot;
import org.firstinspires.ftc.teamcode.SubSystems.GlassWindow;
import org.firstinspires.ftc.teamcode.SubSystems.Mephistopheles;
import org.firstinspires.ftc.teamcode.SubSystems.Mephistopheles.MephistophelesPath;
import org.firstinspires.ftc.teamcode.SubSystems.Mephistopheles.PathConfig;
import org.firstinspires.ftc.teamcode.Util.Constants.intakeArmConstants;

@Autonomous(name = "Blue Park Close", group = "Blue")
public class BlueParkClose extends LinearOpMode {
    
    private Robot robot;
    private GlassWindow glassWindow;
    private MephistophelesPath pathFollower;
    private VoltageSensor voltSensor; 

    @Override
    public void runOpMode() throws InterruptedException {

        robot = new Robot(hardwareMap);
        voltSensor = hardwareMap.voltageSensor.get("Control Hub");
        
        glassWindow = new GlassWindow(hardwareMap, robot.vision);
        try { 
            glassWindow.start(); 
        } catch(Exception ignored) {}

        PathConfig config = new PathConfig("BlueParkClose.gcode");

        pathFollower = new MephistophelesPath(
                robot.mephi,
                robot.local,
                config
        );
        
        telemetry.addData("Debug", pathFollower.config.debugLog);
        telemetry.addData("Targets Loaded", pathFollower.config.targets.size());
        telemetry.addData("Has Start Point", pathFollower.config.hasStartPoint);
        telemetry.addLine("Ready");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive() && !isStopRequested()) {
                
                robot.local.periodic();
                robot.intake.periodic();
                robot.intakeArm.periodic();
                robot.indexer.periodic();
                robot.shooter.periodic();
        
                boolean completed = pathFollower.follow();
                
                telemetry.addData("X", robot.local.getX());
                telemetry.addData("Y", robot.local.getY());
                telemetry.addData("Heading", robot.local.getHeading());
                telemetry.addData("Path Done", completed);
                telemetry.update();
                
                glassWindow.addDouble("Robot/X", robot.local.getX());
                    glassWindow.addDouble("Robot/Y", robot.local.getY());
                    glassWindow.addGraph("Robot/Heading", robot.local.getHeading(), null, 0.0001);
                    glassWindow.addField("Field/Vector Map", robot.local.getX(), robot.local.getY(), robot.local.getHeading());
                    glassWindow.addGraph("Battery/Volts", voltSensor.getVoltage(), "V", 0.01);
                    //glassWindow.addString("Vision/Active Cluster", robot.vision.getActiveCluster());
                    glassWindow.addDouble("Vision/Tags Visible", robot.vision.getCamDetections().size());
                    glassWindow.addDouble("Arm/Arm Target (rad)", robot.intakeArm.getTargetPosition());
                    glassWindow.addDouble("Arm/Arm Position (rad)", robot.intakeArm.intakeArmPID.getPosition() / intakeArmConstants.RADIANS_TO_TICKS);
                    glassWindow.addBoolean("Arm/Arm At Target", robot.intakeArm.checkAcceptableError());
                    glassWindow.addDouble("Intake/Intake RPM", robot.intake.getRPM());
                    glassWindow.addDouble("Intake/Intake Target RPM", robot.intake.getTargetRPM());
                    glassWindow.addBoolean("Intake/Intake At Target", robot.intake.checkAcceptableError());
                    glassWindow.addDouble("Indexer/Indexer RPM", robot.indexer.getRPM());
                    glassWindow.addDouble("Indexer/Indexer Target RPM", robot.indexer.getTargetRPM());
                    glassWindow.addBoolean("Indexer/Indexer At Target", robot.indexer.checkAcceptableError());
                    glassWindow.addDouble("Shooter/Shooter RPM", robot.shooter.getRPM());
                    glassWindow.addDouble("Shooter/Shooter Target RPM", robot.shooter.getTargetRPM());
                    glassWindow.addBoolean("Shooter/Shooter At Target", robot.shooter.checkAcceptableError());
                    
                    glassWindow.addGraph("Arm/Position", robot.intakeArm.intakeArmPID.getPosition(), null, 0.0001);
                    
                if (completed) {
                    robot.mephi.stop();
                    break;
                }
            }
        } finally {
            if (glassWindow != null) {
                glassWindow.stopServer();
            }
        }
    }
}
