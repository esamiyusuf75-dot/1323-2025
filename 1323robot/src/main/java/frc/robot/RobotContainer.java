
// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
 
package frc.robot;
 
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.CanIDS;
import frc.robot.subsystems.ArcadeDriveSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.EndEffectorSubsystem;
import frc.robot.subsystems.ShoulderSubsystem;
 
public class RobotContainer {
    public final ArcadeDriveSubsystem arcadeDriveSubsystem = new ArcadeDriveSubsystem();
    public final ElevatorSubsystem elevatorSubsystem = new ElevatorSubsystem();
    public final ShoulderSubsystem shoulderSubsystem = new ShoulderSubsystem();
    public final EndEffectorSubsystem endEffectorSubsystem = new EndEffectorSubsystem();
 
    public final CommandXboxController controller = new CommandXboxController(CanIDS.ArcadeDriveController);
 
    public RobotContainer() {
        configureBindings();
    }
 
    private void configureBindings() {
        // Sürüş
        arcadeDriveSubsystem.setDefaultCommand(
            new RunCommand(
                () -> arcadeDriveSubsystem.arcadeDrive(
                    -controller.getLeftY(),
                    -controller.getRightX()
                ),
                arcadeDriveSubsystem
            )
        );
 
        // Asansör: RB bir kademe yukarı, LB bir kademe aşağı, Back en alta
        controller.rightBumper().onTrue(elevatorSubsystem.runOnce(elevatorSubsystem::goToTopOrdinary));
        controller.leftBumper().onTrue(elevatorSubsystem.runOnce(elevatorSubsystem::goToBottomOrdinary));
        controller.back().onTrue(elevatorSubsystem.runOnce(elevatorSubsystem::goToBottom));
 
        // Omuz: A alma, Y skor, B kapalı konum
        controller.a().onTrue(shoulderSubsystem.runOnce(shoulderSubsystem::goToIntake));
        controller.y().onTrue(shoulderSubsystem.runOnce(shoulderSubsystem::goToScore));
        controller.b().onTrue(shoulderSubsystem.runOnce(shoulderSubsystem::stow));
        // Start: kol fiziksel olarak sıfır konumundayken encoder'ı sıfırlar
        controller.start().onTrue(shoulderSubsystem.runOnce(() -> {
            shoulderSubsystem.resetToZero();
            shoulderSubsystem.stow(); // eski hedefe hareket etmesin
        }));
 
        // Coral: RT al (bırakınca tut), LT bırak
        controller.rightTrigger().whileTrue(
            endEffectorSubsystem.startEnd(endEffectorSubsystem::coralIntake, endEffectorSubsystem::coralHold));
        controller.leftTrigger().whileTrue(
            endEffectorSubsystem.startEnd(endEffectorSubsystem::coralOut, endEffectorSubsystem::stop));
 
        // Algae: D-pad aşağı al (bırakınca tut), D-pad yukarı bırak
        controller.povDown().whileTrue(
            endEffectorSubsystem.startEnd(endEffectorSubsystem::algeaIntake, endEffectorSubsystem::algeaHold));
        controller.povUp().whileTrue(
            endEffectorSubsystem.startEnd(endEffectorSubsystem::algeaOuttake, endEffectorSubsystem::stop));
 
        // X: makaraları durdur
        controller.x().onTrue(endEffectorSubsystem.runOnce(endEffectorSubsystem::stop));
    }
 
    public Command getAutonomousCommand() {
        return Commands.none(); // otonom henüz yok
    }
}