package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.math.kinematics.DifferentialDriveOdometry;
import edu.wpi.first.math.kinematics.DifferentialDriveWheelPositions;
import edu.wpi.first.math.kinematics.DifferentialDriveWheelSpeeds;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import static frc.robot.Constants.TalonFXConstants.*;

public class TalonFXDifferential extends SubsystemBase {

  // devices
  private final TalonFX leftLead = new TalonFX(kLeftFrontID);
  private final TalonFX rightLead = new TalonFX(kRightFrontID);
  private final TalonFX leftFollow = new TalonFX(kLeftBackID);
  private final TalonFX rightFollow = new TalonFX(kRightBackID);
  private final Pigeon2 pigeon = new Pigeon2(kPigeonID);


  private final StaticBrake brake = new StaticBrake(); // to stop motors

  private final TalonFXConfiguration config = new TalonFXConfiguration();

  private final DifferentialDriveOdometry odometry;
  private final DifferentialDriveKinematics kinematics;

  private final SlewRateLimiter speedLimiter = new SlewRateLimiter(kMaxSpeed);
  private final SlewRateLimiter rotLimiter = new SlewRateLimiter(kMaxRotSpeed);
  private final SimpleMotorFeedforward feedforward = new SimpleMotorFeedforward(kS, kV, kA);

  public TalonFXDifferential() {
   odometry = new DifferentialDriveOdometry(pigeon.getRotation2d(), getLeftPositionAsMeters(), getRightPositionAsMeters());
   kinematics = new DifferentialDriveKinematics(kTrackWidth);

    // pid
    var slot0 = config.Slot0;
    slot0.kP = kPropotional;
    slot0.kI = kIntegral;
    slot0.kD = kDerivative;

    // applies config to all motors
    leftLead.getConfigurator().apply(config);
    leftFollow.getConfigurator().apply(config);
    rightLead.getConfigurator().apply(config);
    rightFollow.getConfigurator().apply(config);

    // follower config
    leftFollow.setControl(new Follower(kLeftFrontID, MotorAlignmentValue.Aligned));
    rightFollow.setControl(new Follower(kRightFrontID, MotorAlignmentValue.Aligned));

    // for safety, stops
    leftLead.setSafetyEnabled(true);
    rightLead.setSafetyEnabled(true);
  }
  
  // this method stops all motors
  public void stopAllMotors() {
    leftLead.setControl(brake);
    rightLead.setControl(brake); }

  // returns left motor position as meters
  public double getLeftPositionAsMeters() {
    return (leftLead.getPosition().getValueAsDouble())*kRotationsToMeters;
  }

  // returns left lead motor position as meters
  public double getRightPositionAsMeters() {
    return (rightLead.getPosition().getValueAsDouble())*kRotationsToMeters;
  }

  public void drive(ChassisSpeeds chassisSpeeds) {
    // using slew rate limiters
    double xSpeed = speedLimiter.calculate(chassisSpeeds.vxMetersPerSecond);
    double rot = rotLimiter.calculate(chassisSpeeds.omegaRadiansPerSecond);

    // translating kinematics into wheel speeds
    DifferentialDriveWheelSpeeds wheelSpeeds = kinematics.toWheelSpeeds(new ChassisSpeeds(xSpeed, 0, rot));

    // using our new wheels speeds
    leftLead.setControl(new VelocityVoltage(wheelSpeeds.leftMetersPerSecond / kRotationsToMeters));
    rightLead.setControl(new VelocityVoltage(wheelSpeeds.rightMetersPerSecond / kRotationsToMeters));
    }

  public DifferentialDriveWheelPositions getWheelPositions() {
    return new DifferentialDriveWheelPositions(getLeftPositionAsMeters(), getRightPositionAsMeters());
  }

  public void resetOdometry() {
    leftLead.setPosition(0);
    rightLead.setPosition(0);
    pigeon.reset();
    odometry.resetPosition(pigeon.getRotation2d(),
                          getWheelPositions(),
                          new Pose2d());
  }

  @Override
  public void periodic() {
    odometry.update(pigeon.getRotation2d(), getLeftPositionAsMeters(), getRightPositionAsMeters());
  }
}
