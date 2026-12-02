package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.Robot.Robot;
import org.firstinspires.ftc.teamcode.SubSystems.GlassWindow;
import org.firstinspires.ftc.teamcode.SubSystems.Mephistopheles;
import org.firstinspires.ftc.teamcode.SubSystems.Mephistopheles.MephistophelesPath;
import org.firstinspires.ftc.teamcode.SubSystems.Mephistopheles.PathConfig;

@Autonomous(name = "Mephi go vroom vroom")
public class MephiTest extends LinearOpMode {
    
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

        PathConfig config = new PathConfig("DemoPath.gcode");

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