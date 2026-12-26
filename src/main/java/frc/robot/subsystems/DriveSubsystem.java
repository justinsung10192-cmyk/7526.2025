package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.Drive;

/**
 * Swerve 底盤（4 模組、8 顆 Falcon）。
 * 規格未含陀螺儀：heading 由 odometry 模組位移積分（會漂移），
 * 之後若加陀螺儀（Pigeon2/navX），改以陀螺儀 yaw 餵入 odometry。
 */
public class DriveSubsystem extends SubsystemBase {
  private final SwerveModule[] m_modules = {
    new SwerveModule("FL", Drive.kDriveCanIds[0], Drive.kSteerCanIds[0],
        Drive.kDriveInverted[0], Drive.kSteerInverted[0], Drive.kSteerOffsetsRot[0]),
    new SwerveModule("FR", Drive.kDriveCanIds[1], Drive.kSteerCanIds[1],
        Drive.kDriveInverted[1], Drive.kSteerInverted[1], Drive.kSteerOffsetsRot[1]),
    new SwerveModule("BL", Drive.kDriveCanIds[2], Drive.kSteerCanIds[2],
        Drive.kDriveInverted[2], Drive.kSteerInverted[2], Drive.kSteerOffsetsRot[2]),
    new SwerveModule("BR", Drive.kDriveCanIds[3], Drive.kSteerCanIds[3],
        Drive.kDriveInverted[3], Drive.kSteerInverted[3], Drive.kSteerOffsetsRot[3]),
  };

  private final SwerveDriveKinematics m_kinematics =
      new SwerveDriveKinematics(
          new Translation2d(Drive.kWheelBaseMeters / 2, Drive.kTrackWidthMeters / 2),
          new Translation2d(Drive.kWheelBaseMeters / 2, -Drive.kTrackWidthMeters / 2),
          new Translation2d(-Drive.kWheelBaseMeters / 2, Drive.kTrackWidthMeters / 2),
          new Translation2d(-Drive.kWheelBaseMeters / 2, -Drive.kTrackWidthMeters / 2));

  private Rotation2d m_heading = new Rotation2d();
  private SwerveModulePosition[] m_prevPositions = getModulePositions();
  private final SwerveDriveOdometry m_odometry =
      new SwerveDriveOdometry(m_kinematics, m_heading, m_prevPositions);
  private final Field2d m_field = new Field2d();
  private boolean m_fieldRelative = true;

  public DriveSubsystem() {
    SmartDashboard.putData("Field", m_field);
  }

  /** vx 前正、vy 左正（m/s），omega 逆時針正（rad/s）。 */
  public void drive(double vx, double vy, double omega) {
    ChassisSpeeds speeds =
        m_fieldRelative
            ? ChassisSpeeds.fromFieldRelativeSpeeds(vx, vy, omega, m_heading)
            : new ChassisSpeeds(vx, vy, omega);
    speeds = ChassisSpeeds.discretize(speeds, 0.02);
    SwerveModuleState[] states = m_kinematics.toSwerveModuleStates(speeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(states, Drive.kMaxSpeedMps);
    setModuleStates(states);
  }

  /** Robot-relative 駕駛（視覺對準/民眾模式用，不受 field-relative 切換影響）。 */
  public void driveRobotRelative(double vx, double vy, double omega) {
    ChassisSpeeds speeds = ChassisSpeeds.discretize(new ChassisSpeeds(vx, vy, omega), 0.02);
    SwerveModuleState[] states = m_kinematics.toSwerveModuleStates(speeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(states, Drive.kMaxSpeedMps);
    setModuleStates(states);
  }

  public void setModuleStates(SwerveModuleState[] states) {
    for (int i = 0; i < m_modules.length; i++) {
      m_modules[i].setDesiredState(states[i]);
    }
  }

  /** X 煞車姿態：四輪朝向中心，抗推擠。 */
  public void brakeStance() {
    setModuleStates(
        new SwerveModuleState[] {
          new SwerveModuleState(0, Rotation2d.fromDegrees(45)),
          new SwerveModuleState(0, Rotation2d.fromDegrees(-45)),
          new SwerveModuleState(0, Rotation2d.fromDegrees(-45)),
          new SwerveModuleState(0, Rotation2d.fromDegrees(45)),
        });
  }

  public void stop() {
    for (SwerveModule module : m_modules) {
      module.stop();
    }
  }

  public void zeroHeading() {
    m_heading = new Rotation2d();
    m_prevPositions = getModulePositions();
    m_odometry.resetPosition(m_heading, m_prevPositions, new Pose2d());
  }

  public void toggleFieldRelative() {
    m_fieldRelative = !m_fieldRelative;
  }

  public boolean isFieldRelative() {
    return m_fieldRelative;
  }

  public Rotation2d getHeading() {
    return m_heading;
  }

  public Pose2d getPose() {
    return m_odometry.getPoseMeters();
  }

  private SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] positions = new SwerveModulePosition[m_modules.length];
    for (int i = 0; i < m_modules.length; i++) {
      positions[i] = m_modules[i].getPosition();
    }
    return positions;
  }

  @Override
  public void periodic() {
    SwerveModulePosition[] positions = getModulePositions();
    // 無陀螺儀：以模組位移 twist 的 dtheta 積分 heading。
    m_heading = m_heading.plus(new Rotation2d(m_kinematics.toTwist2d(m_prevPositions, positions).dtheta));
    m_prevPositions = positions;
    m_odometry.update(m_heading, positions);
    m_field.setRobotPose(m_odometry.getPoseMeters());

    SmartDashboard.putNumber("Drive/HeadingDeg", m_heading.getDegrees());
    SmartDashboard.putBoolean("Drive/FieldRelative", m_fieldRelative);
    for (SwerveModule module : m_modules) {
      SwerveModuleState state = module.getState();
      SmartDashboard.putNumber("Drive/" + module.getName() + "AngleDeg", state.angle.getDegrees());
      SmartDashboard.putNumber("Drive/" + module.getName() + "SpeedMps", state.speedMetersPerSecond);
    }
  }
}
