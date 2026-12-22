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
import frc.robot.Constants.Limits;
import frc.robot.Constants.MeasureMents;
import frc.robot.Constants.PID;
import frc.robot.Constants.Setpoints;

public class endEffectorYokeSubsystem extends SubsystemBase{
    private final SparkMax leftMotor = new SparkMax(CanIDS.DifferentialMotorA, MotorType.kBrushless);
    private final SparkMax rightMotor = new SparkMax(CanIDS.DifferentialMotorB, MotorType.kBrushless);

    private final RelativeEncoder leftEncoder = leftMotor.getEncoder();
    private final RelativeEncoder rightEncoder = rightMotor.getEncoder();

    private final SparkClosedLoopController leftPID = leftMotor.getClosedLoopController();
    private final SparkClosedLoopController rightPID = rightMotor.getClosedLoopController();

    private double degPerRotataion = 360.0/MeasureMents.EndEffectorYokeGearRatio;

    private double leftTargetDeg  = 0;
    private double rightTargetDeg  = 0;

    public endEffectorYokeSubsystem(){
        SparkMaxConfig rightConfig = new SparkMaxConfig();

        rightConfig.closedLoop.
        p(PID.P).
        i(PID.I).
        d(PID.D).
        outputRange(-1, 1);

        rightConfig.closedLoop.feedForward.
        kA(FeedForward.kA).
        kV(FeedForward.kV).
        kG(FeedForward.kG).
        kS(FeedForward.kS);

        rightConfig.softLimit.
        forwardSoftLimit(Limits.YokeMaxDeg).
        reverseSoftLimit(Limits.YokeMinDeg).
        forwardSoftLimitEnabled(true).
        reverseSoftLimitEnabled(true);

        rightConfig.encoder.positionConversionFactor(degPerRotataion).
        velocityConversionFactor(degPerRotataion/60);

        rightConfig.smartCurrentLimit(CurrentLimits.DifferentialAmps);
        rightConfig.idleMode(IdleMode.kBrake);
        rightConfig.inverted(true);

        rightMotor.configure(rightConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        SparkMaxConfig leftConfig = new SparkMaxConfig();

        leftConfig.closedLoop.
        p(PID.P).
        i(PID.I).
        d(PID.D).
        outputRange(-1, 1);

        leftConfig.closedLoop.feedForward.
        kA(FeedForward.kA).
        kV(FeedForward.kV).
        kG(FeedForward.kG).
        kS(FeedForward.kS);

        leftConfig.softLimit.
        forwardSoftLimit(Limits.YokeMaxDeg).
        reverseSoftLimit(Limits.YokeMinDeg).
        forwardSoftLimitEnabled(true).
        reverseSoftLimitEnabled(true);

        leftConfig.encoder.positionConversionFactor(degPerRotataion).
        velocityConversionFactor(degPerRotataion/60);

        leftConfig.smartCurrentLimit(CurrentLimits.DifferentialAmps);
        leftConfig.idleMode(IdleMode.kBrake);

        leftMotor.configure(leftConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }
    public double getLeftPosition(){
        return leftEncoder.getPosition();
    }

    public double getRightPosition(){
        return rightEncoder.getPosition();
    }

    public void setLeft(double deg){
        leftTargetDeg = MathUtil.clamp(deg, Limits.YokeMinDeg, Limits.YokeMaxDeg);
        leftPID.setSetpoint(leftTargetDeg, ControlType.kPosition);
    }

    public void setRight(double deg){
        rightTargetDeg = MathUtil.clamp(deg, Limits.YokeMinDeg, Limits.YokeMaxDeg);
        rightPID.setSetpoint(rightTargetDeg, ControlType.kPosition);
    }

    public void coralIntake(){
        setLeft(Setpoints.YokeGoCoralDeg);
        setRight(Setpoints.YokeGoCoralDeg);
    }

    public void directCoral(){
        setLeft(Setpoints.YokeDirectCoralDeg);
        setRight(Setpoints.YokeDirectCoralDeg);
    }

    public void coralScore(){
        setLeft(Setpoints.YokeCoralScoreDeg);
        setRight(Setpoints.YokeCoralScoreDeg);
    }

    public void algeaIntake(){
        setLeft(Setpoints.YokeGoAlgeaDeg);
        setRight(Setpoints.YokeGoAlgeaDeg);
    }

    public void algeaScore(){
        setLeft(Setpoints.YokeAlgeaScore);
        setRight(Setpoints.YokeAlgeaScore);
    }

    public void stow(){
        setLeft(Setpoints.YokeStowDeg);
        setRight(Setpoints.YokeStowDeg);
    }

    public void vertical(){
        setLeft(Setpoints.YokeVerticalDeg);
        setRight(Setpoints.YokeVerticalDeg);
    }

    public void stop(){
        leftMotor.stopMotor();
        rightMotor.stopMotor();
    }

    @Override
    public void periodic(){
        SmartDashboard.putNumber("Yoke/leftPosition",getLeftPosition());
        SmartDashboard.putNumber("Yoke/rightPosition",getRightPosition());
        
        SmartDashboard.putNumber("Yoke/lefTargetDeg",leftTargetDeg);
        SmartDashboard.putNumber("Yoke/rightTargetDeg",rightTargetDeg);
    }
}
