package frc.robot.commands;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.TalonFXConstants;
import frc.robot.subsystems.TalonFXDifferential;

public class DriveCommand extends Command {
  private TalonFXDifferential m_talon; // new talonfxdifferential yazma
  private DoubleSupplier xInputie, yInputie;

  /** @param tDifferential the subsystem we use
   * @param xInput x input from xbox controller's thumbstick
   * @param yInput y input from xbox controller's thumbstick
  */
  public DriveCommand(TalonFXDifferential tDifferential, DoubleSupplier xInput, DoubleSupplier yInput) {
    m_talon = tDifferential;
    xInputie = xInput;
    yInputie = yInput;
    addRequirements(m_talon);
  }
  @Override
  public void initialize() {
  }

  @Override
  public void execute() {
    double xClean = MathUtil.applyDeadband(xInputie.getAsDouble(), 0.05);
    double yClean = MathUtil.applyDeadband(yInputie.getAsDouble(), 0.05);

    double speed = -yClean * TalonFXConstants.kMaxSpeed;
    double rotation = xClean * TalonFXConstants.kMaxRotSpeed;
    m_talon.drive(new ChassisSpeeds(speed, 0, rotation));
  }

  @Override
  public void end(boolean interrupted) {}

  @Override
  public boolean isFinished() {
    return false;
  }
}
