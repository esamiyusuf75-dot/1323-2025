package frc.robot;
import edu.wpi.first.math.util.Units;

public final class Constants {

  public static class elevatorConstants {

    public static final int kbottom = 0;
    public static final int kfirstMiddle = 1;
    public static final int ksecondMiddle = 2;
    public static final int ktop = 3;  
  }



  public static class ShoulderConstants {
    public static final int kminAngleDeg = 0;
    public static final int kmaxAngleDeg = 90;
  
  }



  public static final class CanIDS {
    public static final int ArcadeDriveLeft = 0;
    public static final int ArcadeDriveRight = 1;
    public static final int ArcadeDriveController = 2;
    public static final int ArcadeDriveGyro = 3;

    public static final int ElevatorMotor = 4;

    public static final int ShoulderLeader = 5;
    public static final int ShoulderFollower = 6;

    public static final int DifferentialMotorA = 7;
    public static final int DifferentialMotorB = 8;

    public static final int EndEffectorFrontRoller = 9;
    public static final int EndEffectorVerticalRoller = 10;
  }



  public static final class MeasureMents {
    public static final double ArcadeDriveGearRatio = 10.71;
    public static final double ArcadeDriveDiameterMeters = Units.inchesToMeters(6.0);

    public static final double ElevatorSpoolDiameterMeters = Units.inchesToMeters(1.75);
    public static final double ElevatorGearRatio = 6.875;
    public static final double ElevatorStageMultipier = 2.0;

    public static final double ShoulderGearRatio = 182.25;

    public static final double AlgeaPivotGearRatio = 64.0;

    public static final double CoralPivotGearRatio = 42.67;

    public static final double WristBevelGearRatio = 61.6;

    public static final double VerticalRollerGearRatio = 3.0;

    public static final double DifferentialGearRatio = 61.6;
    public static final double DifferentialDegPerRotation = 360.0 / DifferentialGearRatio;

  }

  public static final class FeedForward {
    public static final double ElevatorkS = 0.15;
    public static final double ElevatorkG = 0.45; 
    public static final double ElevatorkV = 6.5; 
    public static final double ElevatorkA = 0.05;


    public static final double ShoulderkS = 0.15;
    public static final double ShoulderkG = 0.45; 
    public static final double ShoulderkV = 6.5; 
    public static final double ShoulderkA = 0.05;
  }

  public static final class Limits {
    public static final double ShoulderMinDeg = -15.0;
    public static final double ShoulderMaxDeg = 110.0;
    public static final double ShoulderToleranceDeg = 2.0;

    public static final double ElevatorMinMeters = 0.0;
    public static final double ElevatorMaxMeters = 1.65;
    public static final double ElevatorToleranceMeters = 0.02;


  }


  public static final class CurrentLimits {
    public static final int ElevatorAmps = 40;
    public static final int ShoulderAmps = 35;
    public static final int DifferentialAmps = 35;
    public static final int RollerAmps = 30;
  }



  public static final class Setpoints {
    
    public static final double ElevatorBottomMeters = 0.0;
    public static final double ElevatorFirstMiddleMeters = 0.45;
    public static final double ElevatorSecondMiddleMeters = 0.95;
    public static final double ElevatorTopMeters = 1.55;

    public static final double ShoulderStowDeg = 0.0;
    public static final double ShoulderIntakeDeg = 25.0;
    public static final double ShoulderScoreDeg = 85.0;   

    public static final double RollerCoralIntake = 0.60;
    public static final double RollerCoralOuttake = -0.70;
    public static final double RollerAlgaeHold = 0.25;
  }


}
