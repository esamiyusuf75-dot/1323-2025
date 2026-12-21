package frc.robot.subsystems;

import com.revrobotics.ResetMode;
import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj.simulation.AnalogGyroSim;
import edu.wpi.first.wpilibj.simulation.DifferentialDrivetrainSim;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.DifferentialDriveOdometry;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.AnalogGyro;
import edu.wpi.first.wpilibj.RobotController;
import frc.robot.Constants.CanIDS;
import frc.robot.Constants.MeasureMents;

public class ArcadeDriveSubsystem extends SubsystemBase{
  private AnalogGyro gyro = new AnalogGyro(CanIDS.ArcadeDriveGyro);

  private final SparkMax leftMotor = new SparkMax(CanIDS.ArcadeDriveLeft,MotorType.kBrushless);
  private final SparkMax rightMotor = new SparkMax(CanIDS.ArcadeDriveRight,MotorType.kBrushless);

  private final RelativeEncoder leftEncoder = leftMotor.getEncoder();
  private final RelativeEncoder rightEncoder = rightMotor.getEncoder();
  
  private final DifferentialDrive drive = new DifferentialDrive(leftMotor,rightMotor);

  private final CommandXboxController controller = new CommandXboxController(CanIDS.ArcadeDriveController);


  private AnalogGyroSim gyrosim = new AnalogGyroSim(gyro);

  private final SparkMaxSim leftMotorSim = new SparkMaxSim(leftMotor,DCMotor.getNEO(1));
  private final SparkMaxSim rightMotorSim = new SparkMaxSim(rightMotor,DCMotor.getNEO(1));

  DifferentialDrivetrainSim driveSim = new DifferentialDrivetrainSim(
  DCMotor.getNEO(2),       
  7.29,                    
  7.5,                     
  60.0,                   
  Units.inchesToMeters(3), 
  0.7112, 
  VecBuilder.fill(0.001, 0.001, 0.001, 0.1, 0.1, 0.005, 0.005));



  private DifferentialDriveOdometry odometry;
  
  private final double GearRatio = MeasureMents.ArcadeDriveGearRatio;
  private final double WheelDiameterMeters = MeasureMents.ArcadeDriveDiameterMeters;
  private final double conversationFactor = (Math.PI*WheelDiameterMeters)/GearRatio ;
  
  private final Field2d field2d = new Field2d();

  private final SendableChooser<Pose2d> autoposeChooser = new SendableChooser<Pose2d>();

  public ArcadeDriveSubsystem(){

    SmartDashboard.putData("Field", field2d);
    
    autoposeChooser.setDefaultOption("center",(new Pose2d(3.5,4.0,Rotation2d.fromDegrees(0.0))));
    autoposeChooser.addOption("left",(new Pose2d(3.5,5.1,Rotation2d.fromDegrees(0.0))));
    autoposeChooser.addOption("right",(new Pose2d(3.5,2.9,Rotation2d.fromDegrees(0.0))));
    SmartDashboard.putData("autoposeChooser",autoposeChooser);
    
    SparkMaxConfig rightConfig = new SparkMaxConfig();
    SparkMaxConfig leftConfig = new SparkMaxConfig();
    
    rightConfig.inverted(true);
    leftConfig.inverted(false);

    leftConfig.encoder.positionConversionFactor(conversationFactor);
    leftConfig.encoder.velocityConversionFactor(conversationFactor/60);
    leftConfig.idleMode(IdleMode.kBrake);

    rightConfig.encoder.positionConversionFactor(conversationFactor);
    rightConfig.encoder.velocityConversionFactor(conversationFactor/60);
    rightConfig.idleMode(IdleMode.kBrake);

    rightMotor.configure(rightConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    leftMotor.configure(leftConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    odometry = new DifferentialDriveOdometry(getRotation2d(),leftMotorPosition(),rightMotorPosition());
  }
  
  public void arcadeDrive(double xSpeed ,double ySpeed){
    drive.arcadeDrive(-controller.getLeftY(),-controller.getRightX());
  }

  public Rotation2d getRotation2d(){
    return gyro.getRotation2d();
  }
  
  public Pose2d getPose(){
    return odometry.getPoseMeters();
  }

  public double leftMotorPosition(){
    return leftEncoder.getPosition();
  }
  
  public double rightMotorPosition(){
    return rightEncoder.getPosition();
  }

  public double rightMotorVelocity(){
    return rightEncoder.getVelocity();
  }

  public double leftMotorVelocity(){
    return leftEncoder.getVelocity();
  }

  @Override
  public void periodic(){
    odometry.update(getRotation2d(),leftMotorPosition(),rightMotorPosition());

    field2d.setRobotPose(odometry.getPoseMeters());
    
    SmartDashboard.putNumber("leftMotor position",leftMotorPosition());
    SmartDashboard.putNumber("leftMotor velocity",leftMotorVelocity());

    SmartDashboard.putNumber("rightMotor position",rightMotorPosition());
    SmartDashboard.putNumber("rightMotor velocity",rightMotorVelocity());
  }

  @Override
  public void simulationPeriodic(){
    driveSim.setInputs(
    leftMotor.get()*RobotController.getInputVoltage(),
    rightMotor.get()*RobotController.getInputVoltage());
  
    driveSim.update(0.02);

    leftMotorSim.getRelativeEncoderSim().setPosition(driveSim.getLeftPositionMeters());
    leftMotorSim.getRelativeEncoderSim().setVelocity(driveSim.getLeftVelocityMetersPerSecond());

    rightMotorSim.getRelativeEncoderSim().setPosition(driveSim.getRightPositionMeters());
    rightMotorSim.getRelativeEncoderSim().setVelocity(driveSim.getRightVelocityMetersPerSecond());

    gyrosim.setAngle(driveSim.getHeading().getDegrees());
  }
}