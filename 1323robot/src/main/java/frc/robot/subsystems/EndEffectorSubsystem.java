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

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.CanIDS;
import frc.robot.Constants.CurrentLimits;
import frc.robot.Constants.FeedForward;
import frc.robot.Constants.MeasureMents;
import frc.robot.Constants.PID;
import frc.robot.Constants.Setpoints;

public class EndEffectorSubsystem extends SubsystemBase{
    private final SparkMax frontRoller = new SparkMax(CanIDS.EndEffectorFrontRoller, MotorType.kBrushless);
    private final SparkMax verticalRoller = new SparkMax(CanIDS.EndEffectorVerticalRoller, MotorType.kBrushless);

    private final RelativeEncoder frontEncoder = frontRoller.getEncoder();
    private final RelativeEncoder verticalEncoder = verticalRoller.getEncoder();

    private final SparkClosedLoopController frontPID = frontRoller.getClosedLoopController();
    private final SparkClosedLoopController verticalPID = verticalRoller.getClosedLoopController();

    private double verticalDegPerRotation = 360.0/MeasureMents.VerticalRollerGearRatio;

    private double frontRollerTargetSpeed;
    private double verticalRollerTargetSpeed;

    public EndEffectorSubsystem(){
        SparkMaxConfig frontConfig = new SparkMaxConfig();

        frontConfig.closedLoop.
        p(PID.P).
        i(PID.I).
        d(PID.D).
        outputRange(-1, 1);

        frontConfig.closedLoop.feedForward.
        kA(FeedForward.kA).
        kV(FeedForward.kV).
        kS(FeedForward.kS).
        kG(FeedForward.kG);

        frontConfig.inverted(false);
        frontConfig.idleMode(IdleMode.kCoast);
        frontConfig.smartCurrentLimit(CurrentLimits.RollerAmps);

        frontConfig.encoder.positionConversionFactor(360.0).velocityConversionFactor(360.0/60);

        SparkMaxConfig verticalConfig = new SparkMaxConfig();

        verticalConfig.closedLoop.
        p(PID.P).
        i(PID.I).
        d(PID.D).
        outputRange(-1, 1);

        verticalConfig.closedLoop.feedForward.
        kA(FeedForward.kA).
        kV(FeedForward.kV).
        kS(FeedForward.kS).
        kG(FeedForward.kG);

        verticalConfig.inverted(true);
        verticalConfig.idleMode(IdleMode.kCoast);
        verticalConfig.smartCurrentLimit(CurrentLimits.RollerAmps);
        
        verticalConfig.encoder.positionConversionFactor(verticalDegPerRotation).velocityConversionFactor(verticalDegPerRotation/60);


        frontRoller.configure(frontConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        verticalRoller.configure(verticalConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    public double getFrontVelocity(){
        return frontEncoder.getVelocity();
    }

    public double getVerticalVelocity(){
        return verticalEncoder.getVelocity();
    }

    
    public void setFrontRoller(double speed){
        frontRollerTargetSpeed = MathUtil.clamp(speed, -1, 1);
        frontPID.setSetpoint(frontRollerTargetSpeed, ControlType.kVelocity);
    }

    public void setVerticalRoller(double speed){
        verticalRollerTargetSpeed = MathUtil.clamp(speed, -1, 1);
        verticalPID.setSetpoint(verticalRollerTargetSpeed, ControlType.kVelocity);
    }
    

    public void coralIntake(){
        setFrontRoller(Setpoints.EndEffectorRollerCoralIntake);
        setVerticalRoller(Setpoints.EndEffectorRollerCoralIntake);
    }

    public void coralOut(){
        setFrontRoller(Setpoints.EndEffectorRollerCoralOuttake);
        setVerticalRoller(Setpoints.EndEffectorRollerCoralOuttake);
    }

    public void coralHold(){
        setFrontRoller(Setpoints.EndEffectorRollerCoralHold);
        setVerticalRoller(Setpoints.EndEffectorRollerCoralHold);
    }

    public void algeaIntake(){
        setFrontRoller(Setpoints.EndEffectorRollerAlgeaIntake);
        setVerticalRoller(Setpoints.EndEffectorRollerAlgeaIntake);
    }

    public void algeaOuttake(){
        setFrontRoller(Setpoints.EndEffectorRollerAlgeaOuttake);
        setVerticalRoller(Setpoints.EndEffectorRollerAlgeaOuttake);
    }

    public void algeaHold(){
        setFrontRoller(Setpoints.EndEffectorRollerAlgaeHold);
        setVerticalRoller(Setpoints.EndEffectorRollerAlgaeHold);
    }

    public void stop(){
        frontRoller.stopMotor();
        verticalRoller.stopMotor();
    }

    public boolean isFrontRollerRunning(){
        return Math.abs(getFrontVelocity())>0.5;
    }

    public boolean isVerticalRollerRunning(){
        return Math.abs(getVerticalVelocity())>0.5;
    }

    public boolean frontHasGamePieceByCurrent(double thresholdAmps) {
        return frontRoller.getOutputCurrent() >= thresholdAmps;
    }

    public boolean verticalHasGamePieceByCurrent(double thresholdAmps) {
        return verticalRoller.getOutputCurrent() >= thresholdAmps;
    }


    @Override
    public void periodic(){
        SmartDashboard.putNumber("endEffector/frontVelocity", getFrontVelocity());
        SmartDashboard.putNumber("endEffector/verticalVelocity", getVerticalVelocity());
        
        SmartDashboard.putNumber("endEffector/frontRollerTargetSpeed", frontRollerTargetSpeed);
        SmartDashboard.putNumber("endEffector/verticalRollerTargetSpeed", verticalRollerTargetSpeed);

        SmartDashboard.putBoolean("endEffector/İsFrontRollerRunning", isFrontRollerRunning());
        SmartDashboard.putBoolean("endEffector/isVerticalRollerRunning", isVerticalRollerRunning());

        SmartDashboard.putBoolean("endEffector/frontHasGmePieceByCurrent", frontHasGamePieceByCurrent(20.0));
        SmartDashboard.putBoolean("endEffector/verticalHasGmePieceByCurrent", verticalHasGamePieceByCurrent(20.0));
    }
}
