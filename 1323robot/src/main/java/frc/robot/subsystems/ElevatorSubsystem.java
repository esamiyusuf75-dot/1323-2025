package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.CanIDS;
import frc.robot.Constants.CurrentLimits;
import frc.robot.Constants.FeedForward;
import frc.robot.Constants.Limits;
import frc.robot.Constants.MeasureMents;
import frc.robot.Constants.Setpoints;
import frc.robot.Constants.elevatorConstants;

public class ElevatorSubsystem extends SubsystemBase{

  private final SparkMax elevatorMotor = new SparkMax(CanIDS.ElevatorMotor, MotorType.kBrushless);
  private final RelativeEncoder elevatorEncoder = elevatorMotor.getEncoder();

  private final SparkClosedLoopController elevatorPID = elevatorMotor.getClosedLoopController();

  
  private static final double spoolCircumference = Math.PI * MeasureMents.ElevatorSpoolDiameterMeters;
  private static final double metersPerMotorRotation = (spoolCircumference / MeasureMents.ElevatorGearRatio)*MeasureMents.ElevatorStageMultipier;

  private boolean isRunning = false;
  private int state = 0;

  public ElevatorSubsystem(){
    SparkMaxConfig elevatorConfig = new SparkMaxConfig();

    elevatorConfig.closedLoop.
    p(0).
    i(0).
    d(0).
    outputRange(-1, 1);

    elevatorConfig.closedLoop.feedForward.
    kA(FeedForward.ElevatorkA).
    kV(FeedForward.ElevatorkV).
    kG(FeedForward.ElevatorkG).
    kS(FeedForward.ElevatorkS);

    elevatorConfig.softLimit.
    forwardSoftLimit(Limits.ElevatorMaxMeters).
    reverseSoftLimit(Limits.ElevatorMinMeters).
    forwardSoftLimitEnabled(true).
    reverseSoftLimitEnabled(true);

    elevatorConfig.encoder.positionConversionFactor(metersPerMotorRotation).
    velocityConversionFactor(metersPerMotorRotation/60);

    elevatorConfig.inverted(true);
    elevatorConfig.idleMode(IdleMode.kBrake);
    elevatorConfig.smartCurrentLimit(CurrentLimits.ElevatorAmps);

    elevatorMotor.configure(elevatorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }


  public double getPosition(){
    return elevatorEncoder.getPosition();
  }

  public double getVelocity(){
    return elevatorEncoder.getVelocity();
  }

  public int getState(){
    if(getPosition()<Setpoints.ElevatorFirstMiddleMeters){
      state = 0;
    }else if(getPosition()<Setpoints.ElevatorSecondMiddleMeters){
      state = 1;
    }else if(getPosition()<Setpoints.ElevatorTopMeters){
      state = 2;
    }else{
      state = 3;
    }
    return state;
  }

  public void goToBottom(){
    elevatorPID.setSetpoint(elevatorConstants.kbottom, ControlType.kPosition);
    state = 0;
  }

  public void goToBottomOrdinary(){
    switch (getState()){
      case 3 : elevatorPID.setSetpoint(Setpoints.ElevatorSecondMiddleMeters,ControlType.kPosition);
      state--;
      break;

      case 2 : elevatorPID.setSetpoint(Setpoints.ElevatorFirstMiddleMeters, ControlType.kPosition);
      state--;
      break;

      case 1 : elevatorPID.setSetpoint(Setpoints.ElevatorBottomMeters, ControlType.kPosition);
      state--;
      break;

      default : elevatorPID.setSetpoint(Setpoints.ElevatorBottomMeters, ControlType.kPosition);
      state=0;
      break;
    }
  }

  public void goToTopOrdinary(){
    switch (getState()){
      case 0 :
      elevatorPID.setSetpoint(Setpoints.ElevatorFirstMiddleMeters,ControlType.kPosition);
      state++;
      break;

      case 1 : 
      elevatorPID.setSetpoint(Setpoints.ElevatorSecondMiddleMeters, ControlType.kPosition);
      state++;
      break;

      case 2 : 
      elevatorPID.setSetpoint(Setpoints.ElevatorTopMeters, ControlType.kPosition);
      state++;
      break;

      default : 
      elevatorPID.setSetpoint(Setpoints.ElevatorTopMeters, ControlType.kPosition);
      state=3;
      break;
    }
  }

  public boolean isRunning() {
    if(Math.abs(elevatorEncoder.getVelocity()) > 0.5){
      isRunning = true;
    }else{
      isRunning = false;
    }
    return isRunning;
  }
  
  @Override
  public void periodic(){
    SmartDashboard.putNumber("elevator/position", getPosition());
    SmartDashboard.putNumber("elevator/velocity", getVelocity());
    SmartDashboard.putNumber("elevator/state", getState());
    SmartDashboard.putBoolean("elevator/isRunning", isRunning());
  }
}