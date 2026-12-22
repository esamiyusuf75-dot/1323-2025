package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.CanIDS;
import frc.robot.Constants.FeedForward;
import frc.robot.Constants.MeasureMents;
import frc.robot.Constants.PID;

public class ClimbSubsystem extends SubsystemBase {
    private final SparkMax leader = new SparkMax(CanIDS.ClimbLeader, MotorType.kBrushless);
    private final SparkMax follower = new SparkMax(CanIDS.ClimbFollower, MotorType.kBrushless);
    
    private final RelativeEncoder leaderEncoder = leader.getEncoder();
    
    private final SparkClosedLoopController leaderPID = leader.getClosedLoopController();
    

    private final double degPerRotation = 360.0 / MeasureMents.ClimbGearRatio;

    private double targetSpeed;

    public ClimbSubsystem() {
        SparkMaxConfig leaderConfig = new SparkMaxConfig();
        
        leaderConfig.closedLoop.
        p(PID.P).
        i(PID.I).
        d(PID.D).
        outputRange(-1, 1);

        leaderConfig.closedLoop.feedForward.
        kA(FeedForward.kA).
        kV(FeedForward.kV).
        kS(FeedForward.kS).
        kG(FeedForward.kG);


        
        leaderConfig.idleMode(IdleMode.kBrake);
        leaderConfig.smartCurrentLimit(40);

        leaderConfig.encoder.positionConversionFactor(degPerRotation).velocityConversionFactor(degPerRotation / 60.0);
        leader.configure(leaderConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        SparkMaxConfig followerConfig = new SparkMaxConfig();

        followerConfig.closedLoop.
        p(PID.P).
        i(PID.I).
        d(PID.D).
        outputRange(-1, 1);

        followerConfig.closedLoop.feedForward.
        kA(FeedForward.kA).
        kV(FeedForward.kV).
        kS(FeedForward.kS).
        kG(FeedForward.kG);

        followerConfig.idleMode(IdleMode.kBrake);
        followerConfig.smartCurrentLimit(40);
        followerConfig.follow(CanIDS.ClimbLeader, true);
        follower.configure(followerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    
    public double getPosition() {
        return leaderEncoder.getPosition();
    }

    public double getVelocity(){
        return leaderEncoder.getVelocity();
    }

    public double getCurrentAmps() {
        return leader.getOutputCurrent();
    }
    
    public void setSpeed(double speed) {
        targetSpeed = MathUtil.clamp(speed, -1, 1);
        leaderPID.setSetpoint(targetSpeed, ControlType.kVelocity);
    }

    public void deploy() {
        setSpeed(0.5); 
    }

    public void pullUp() {
        setSpeed(-0.8); 
    }

    public void stop() {
        leader.stopMotor();
        follower.stopMotor();
    }

    public void resetEncoder() {
        leaderEncoder.setPosition(0.0);
    }

    public boolean isRunning(){
        return Math.abs(getVelocity())>0.5;
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Climb/Position", getPosition());
        SmartDashboard.putNumber("Climb/Velocity", getVelocity());
        SmartDashboard.putNumber("Climb/CurrentAmps", getCurrentAmps());

        SmartDashboard.putBoolean("climb/isRunning", isRunning());
    }
}
