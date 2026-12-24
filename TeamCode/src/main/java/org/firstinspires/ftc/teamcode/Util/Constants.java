package org.firstinspires.ftc.teamcode.Util;

public class Constants {

  public static final boolean DEBUG = true; //disable for competition

  public static class driveTrainConstants {
    public static final double WHEEL_POWER_LARGE = 1.0;
    public static final double WHEEL_POWER_TINY = 0.5;
    
    public static final double WHEEL_P = 0.055; //temp
    public static final double WHEEL_I = 0.0003; //temp
    public static final double WHEEL_D = 0.000055; //temp
    public static final double HEADING_P = 0.025;
    
    public static final double INTERGRAL_LIMIT = 200.0;
    public static final double ACCEPTABLE_ERROR = 1.0; //Encoder ticks
    
    public static final double RED_HEADING_OFFSET = -1.5708;
    public static final double BLUE_HEADING_OFFSET = 1.5708;
  }

  public static class localizationConstants {
    public static final double WHEEL_DIAMETER = 0.104; //Meters
    public static final double TICKS_PER_REV = 537.6; //Encoder ticks per revolution
    public static final double GEAR_RATIO = 1.0; //Motor:wheel
    
    public static final double X_OFFSET = 0.0; //mm
    public static final double Y_OFFSET = -180.0; //mm
    
    public static final long CAMERA_ENCODE = 250; 
  }

  public static class mephiConstants {
    public static final double FORWARD_SCALE = 1.8;
    public static final double STRAFE_SCALE = 1.7; 
    public static final double TURN_SCALE = -1;
    public static final double TURN_D = -0.04;
  }

  public static class intakeArmConstants {
    public static final double KU = 0.034;
    public static final double TU = 0.00015;
    
    public static final double ARM_KP = 0.2 * KU;
    public static final double ARM_KI = (2.0 / 5.0) * (KU / TU);
    public static final double ARM_KD = (1.0 / 15.0) * KU * TU;
    public static final double ARM_KG = 0.12;
    public static final double ARM_KS = 0.0;
    public static final double ARM_KV = 0.04459;

    public static final double INTEGRAL_LIMIT = 0.05;
    public static final double MAX_VELOCITY = 20.0; //radians per second
    public static final double MAX_ACCELERATION = 24.0; //radians per second squared

    public static final double ARM_UP_RADIANS = 3.14159;
    public static final double ARM_DOWN_RADIANS = 1.09;
    public static final double ARM_IN_RADIANS = 0.0;
    public static final double ACCEPTABLE_ERROR = 5.0;  //ticks
    public static final double RADIANS_TO_TICKS = 117.46;
    public static final double HORIZONTAL_OFFSET_RADIANS = -Math.PI/2;
    public static final double MAX_LOOP_DT = 0.1; //seconds
  }

  public static class intakeConstants {
    public static final double ENCODER_CPR = 28;
    public static final double INTAKE_KP = 0.0003;
    public static final double INTAKE_KI = 0.0;
    public static final double INTAKE_KD = 0.0;
    public static final double INTAKE_KV = 0.01;
    public static final double INTEGRAL_LIMIT = 0.0;
    public static final double ACCEPTABLE_ERROR = 100.0;
    public static final double INTAKE_RPM = 4000.0; //target RPM
    public static final double MAX_VELOCITY = 4000.0;      //RPM per second
    public static final double MAX_ACCELERATION = 5000.0;  //RPM per second squared
  }

  public static class indexerConstants {
    public static final double ENCODER_CPR = 145.1;
    public static final double INDEXER_KP = 0.08;
    public static final double INDEXER_KI = 0.00002;
    public static final double INDEXER_KD = 0.0;
    public static final double INDEXER_KV = 0.4;
    public static final double INTEGRAL_LIMIT = 0.01;
    public static final double ACCEPTABLE_ERROR = 50.0; //RPM
    public static final double INDEXER_RPM = 1150.0; //target RPM
    public static final double MAX_VELOCITY = 1150.0;      //RPM per second
    public static final double MAX_ACCELERATION = 1150.0;  //RPM per second squared
  }

  public static class shooterConstants {
    public static final double SHOOT_DISTANCE = 0; //meters temp
    public static final double[] CAMERA_OFFSET = {-0.08, 0.16}; //meters from robot center to lens (x, y) temp
    public static final double ENCODER_CPR = 28;
    public static final double SHOOTER_KP = 0.0005;
    public static final double SHOOTER_KI = 0.0;
    public static final double SHOOTER_KD = 0.0;
    public static final double SHOOTER_KV = 0.025;
    public static final double INTEGRAL_LIMIT = 0.0;
    public static final double ACCEPTABLE_ERROR = 50.0; //RPM
    public static final double SHOOTER_RPM = 4000.0; //target RPM
    public static final double UNLOAD_RPM = -500.0;
    public static final double MAX_VELOCITY = 6000.0;      //RPM per second
    public static final double MAX_ACCELERATION = 6000.0;  //RPM per second squared
    
    public static final double GOAL_Y_AUDIENCE = 0.275; //temp
    public static final double GOAL_Y_BACKSIDE = 3.6576; //temp
    public static final double GOAL_HEADING_AUDIENCE = -0.055; //temp
    public static final double GOAL_HEADING_BACKSIDE = 3.14; //temp
    public static final double GOAL_X_RED = 1.55; //temp
    public static final double GOAL_X_BLUE = 2.30; //temp
  }

  public static class visionConstants {
    public static final int[] RED_AUDIENCE_TAGS   = {34, 35, 36, 37};
    public static final int[] RED_BACKSIDE_TAGS  = {30, 31, 32, 33};
    public static final int[] BLUE_AUDIENCE_TAGS  = {38, 39, 40, 41};
    public static final int[] BLUE_BACKSIDE_TAGS  = {42, 43, 44, 45};
  }
}