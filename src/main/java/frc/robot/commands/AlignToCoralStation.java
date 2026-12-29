package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.Vision;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.VisionSubsystem;

/**
 * 按住期間自動對準珊瑚站 AprilTag：tx 橫向置中（strafe）+ yaw 旋轉對正
 * + 距離控制自動靠近/遠離到目標距離。看不到珊瑚站標籤就停車，不亂動。
 * 假設相機朝向取管方向（車頭）；方向正負號在 Constants.Vision 可翻轉校準。
 */
public class AlignToCoralStation extends Command {
  private final DriveSubsystem m_drive;
  private final VisionSubsystem m_vision;
  private double m_maxSpeedMps;
  private double m_maxAngularRadPerSec;
  private boolean m_aligned = false;

  public AlignToCoralStation(DriveSubsystem drive, VisionSubsystem vision) {
    this(drive, vision, Vision.kAlignMaxSpeedMps, Vision.kAlignMaxAngularRadPerSec);
  }

  public AlignToCoralStation(
      DriveSubsystem drive, VisionSubsystem vision, double maxSpeedMps, double maxAngularRadPerSec) {
    m_drive = drive;
    m_vision = vision;
    m_maxSpeedMps = maxSpeedMps;
    m_maxAngularRadPerSec = maxAngularRadPerSec;
    addRequirements(drive);
  }

  /** 即時調整對準速度上限（民眾速度總管理用）。 */
  public void setLimits(double maxSpeedMps, double maxAngularRadPerSec) {
    m_maxSpeedMps = Math.max(0.0, maxSpeedMps);
    m_maxAngularRadPerSec = Math.max(0.0, maxAngularRadPerSec);
  }

  public boolean isAligned() {
    return m_aligned;
  }

  /** 執行一步對準（民眾模式中央迴圈也共用此邏輯）。 */
  public void step() {
    if (!m_vision.hasCoralStationTarget()) {
      m_aligned = false;
      m_drive.stop();
      SmartDashboard.putBoolean("Vision/Aligned", false);
      return;
    }

    double tx = m_vision.getTxDeg();
    double distance = m_vision.getDistanceMeters();
    double yaw = m_vision.getTargetYawDeg();

    // 前後：距離誤差（正 = 太遠，需靠近）
    double vx = 0.0;
    boolean distanceOk = false;
    if (!Double.isNaN(distance)) {
      double error = distance - Vision.kTargetDistanceMeters;
      distanceOk = Math.abs(error) <= Vision.kDistanceToleranceMeters;
      if (!distanceOk) {
        vx = MathUtil.clamp(
            Vision.kForwardSign * Vision.kDistanceKp * error, -m_maxSpeedMps, m_maxSpeedMps);
      }
    }

    // 橫向：tx 置中（tx 右正，車需往右移 = vy 負，vy 左正）
    boolean txOk = Math.abs(tx) <= Vision.kTxToleranceDeg;
    double vy = txOk
        ? 0.0
        : MathUtil.clamp(Vision.kStrafeSign * Vision.kTxKp * tx, -m_maxSpeedMps, m_maxSpeedMps);

    // 旋轉：標籤 yaw 對正（無 3D 資料時不旋轉，只靠 strafe 置中）
    double omega = 0.0;
    boolean yawOk = true;
    if (!Double.isNaN(yaw)) {
      double yawError = MathUtil.inputModulus(yaw - Vision.kTargetYawDeg, -180.0, 180.0);
      yawOk = Math.abs(yawError) <= Vision.kYawToleranceDeg;
      if (!yawOk) {
        omega = MathUtil.clamp(
            Vision.kRotateSign * Vision.kYawKp * yawError,
            -m_maxAngularRadPerSec,
            m_maxAngularRadPerSec);
      }
    }

    // 向量總量限制：斜向合速度不超過上限（不是前後/橫向各自 clamp）
    double speed = Math.hypot(vx, vy);
    if (speed > m_maxSpeedMps) {
      vx *= m_maxSpeedMps / speed;
      vy *= m_maxSpeedMps / speed;
    }

    m_aligned = txOk && distanceOk && yawOk;
    SmartDashboard.putBoolean("Vision/Aligned", m_aligned);
    m_drive.driveRobotRelative(vx, vy, omega);
  }

  @Override
  public void execute() {
    step();
  }

  @Override
  public void end(boolean interrupted) {
    m_aligned = false;
    SmartDashboard.putBoolean("Vision/Aligned", false);
    m_drive.stop();
  }
}
