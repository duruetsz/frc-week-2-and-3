package frc.robot;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.DriveCommand;
import frc.robot.subsystems.TalonFXDifferential;

public class RobotContainer {
  public static CommandXboxController controller = new CommandXboxController(0);
  public TalonFXDifferential talonDif = new TalonFXDifferential();
  // dont create a new chassisspeeds object, we already have it in drivecommand

  public RobotContainer() {
    talonDif.setDefaultCommand(
      new DriveCommand(talonDif, 
        () -> (controller.getLeftX()),
        () -> (controller.getLeftY())));
    configureBindings();
  }

  private void configureBindings() {
    controller.a()
          .and(controller.b())
          .onTrue(new InstantCommand(() -> talonDif.resetOdometry(), talonDif)); // dont skip the requirements part
  }
}
