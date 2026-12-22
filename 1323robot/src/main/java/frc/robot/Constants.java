package frc.robot;
import edu.wpi.first.math.util.Units;

public final class Constants {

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

    public static final int IntakeAlgeaPivot = 11;
    public static final int IntakeCoralPivot = 12;

    public static final int IntakeAlgeaRoller = 13;
    public static final int IntakeCoralRoller = 14;

    public static final int ClimbLeader = 15;
    public static final int ClimbFollower = 16;

  }



  public static final class MeasureMents {
    public static final double ArcadeDriveGearRatio = 10.71;
    public static final double ArcadeDriveDiameterMeters = Units.inchesToMeters(6.0);

    public static final double ElevatorSpoolDiameterMeters = Units.inchesToMeters(1.75);
    public static final double ElevatorGearRatio = 6.875;
    public static final double ElevatorStageMultipier = 1.0;

    public static final double ShoulderGearRatio = 182.25;

    public static final double AlgeaPivotGearRatio = 64.0;
    public static final double CoralPivotGearRatio = 42.67;

    public static final double AlgeaRollerGearRatio = 21.05;
    public static final double CoralRollerGearRatio = 23.05;

    public static final double VerticalRollerGearRatio = 3.0;

    public static final double EndEffectorYokeGearRatio = 61.6;

    public static final double ClimbGearRatio = 32.0;
    

  }
  public static final class PID {
    public static final double P = 0.02;
    public static final double I = 0.0;
    public static final double D = 0.001;
}

  public static final class FeedForward {
    public static final double kS = 0.15;
    public static final double kG = 0.45; 
    public static final double kV = 6.5; 
    public static final double kA = 0.05;

  }

  public static final class Limits {
    public static final double ShoulderMinDeg = -15.0;
    public static final double ShoulderMaxDeg = 110.0;
    public static final double ShoulderToleranceDeg = 2.0;

    public static final double ElevatorMinMeters = 0.0;
    public static final double ElevatorMaxMeters = 1.65;
    public static final double ElevatorToleranceMeters = 0.02;

    public static final double YokeMinDeg = 0.0;
    public static final double YokeMaxDeg = 140.0;


    public static final double CoralIntakeMinDeg = 0.0;    
    public static final double CoralIntakeMaxDeg = 86.0;   

    public static final double AlgeaIntakeMinDeg = 20.0;   
    public static final double AlgeaIntakeMaxDeg = 96.0;

    public static final double AlgeaRollerMin = -0.50;
    public static final double AlgeaRollerMax = 0.50;

    public static final double CoralRollerMin = -0.70;
    public static final double CoralRollerMax = 0.60;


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
    
    public static final double YokeGoCoralDeg = -30;
    public static final double YokeDirectCoralDeg = -45;
    public static final double YokeCoralScoreDeg = 140.0;
    public static final double YokeGoAlgeaDeg = -25;
    public static final double YokeAlgeaScore = 140.0;
    public static final double YokeStowDeg = 0.0;
    public static final double YokeVerticalDeg = 90.0;

    public static final double EndEffectorRollerCoralIntake = 0.60;
    public static final double EndEffectorRollerCoralOuttake = -0.70;
    public static final double EndEffectorRollerCoralHold = 0.15;
    public static final double EndEffectorRollerAlgeaIntake = 0.50;
    public static final double EndEffectorRollerAlgeaOuttake = -0.50;
    public static final double EndEffectorRollerAlgaeHold = 0.08;


    public static final double AlgeaIntakeDeg = 30;
    public static final double CoralIntakeDeg = 10;
    public static final double AlgeaStowDeg = 90;
    public static final double CoralStowDeg = 80;

    public static final double AlgeaRollerIntake = 0.50;
    public static final double AlgeaRollerOuttake = -0.50;
    public static final double AlgeaRollerHold = 0.15;
    public static final double CoralRollerIntake = 0.60;
    public static final double CoralRollerOuttake = -0.70;
    public static final double CoralRollerHold = 0.08;
  }


}
