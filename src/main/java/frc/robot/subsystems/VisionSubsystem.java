package frc.robot.subsystems;

import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.Vision;

/**
 * Limelight 視覺（NetworkTables，不需 vendordep）。
 * 只認 2025 珊瑚站（Coral Station）AprilTag ID 1、2、12、13。
 * Limelight 需切到 AprilTag pipeline，table 名稱預設 "limelight"（Constants.Vision 可改）。
 */
public class VisionSubsystem extends SubsystemBase {
  private final DoubleSubscriber m_tv;
  private final DoubleSubscriber m_tid;
  private final DoubleSubscriber m_tx;
  private final DoubleSubscriber m_ty;
  private final DoubleSubscriber m_ta;
  private final DoubleArraySubscriber m_targetPose;

  public VisionSubsystem() {
    NetworkTable table = NetworkTableInstance.getDefault().getTable(Vision.kTableName);
    m_tv = table.getDoubleTopic("tv").subscribe(0.0);
    m_tid = table.getDoubleTopic("tid").subscribe(-1.0);
    m_tx = table.getDoubleTopic("tx").subscribe(0.0);
    m_ty = table.getDoubleTopic("ty").subscribe(0.0);
    m_ta = table.getDoubleTopic("ta").subscribe(0.0);
    // targetpose_cameraspace = [x, y, z, roll, pitch, yaw]，公尺/度，z 朝標籤方向
    m_targetPose = table.getDoubleArrayTopic("targetpose_cameraspace").subscribe(new double[0]);
  }

  public boolean hasTarget() {
    return m_tv.get() > 0.5;
  }

  public int getTagId() {
    return (int) Math.round(m_tid.get());
  }

  /** 目前看到的是否為珊瑚站標籤（ID 1、2、12、13）。 */
  public boolean hasCoralStationTarget() {
    if (!hasTarget()) {
      return false;
    }
    int id = getTagId();
    for (int coralId : Vision.kCoralStationTagIds) {
      if (id == coralId) {
        return true;
      }
    }
    return false;
  }

  /** tx：標籤相對畫面中心的水平角度（度，右正）。 */
  public double getTxDeg() {
    return m_tx.get();
  }

  /** ty：標籤相對畫面中心的垂直角度（度，上正）。 */
  public double getTyDeg() {
    return m_ty.get();
  }

  public double getTaPercent() {
    return m_ta.get();
  }

  private double[] getTargetPose() {
    double[] pose = m_targetPose.get();
    return pose != null && pose.length >= 6 ? pose : null;
  }

  /** 標籤相對相機的 yaw（度）；無 3D 資料回傳 NaN。 */
  public double getTargetYawDeg() {
    double[] pose = getTargetPose();
    return pose == null ? Double.NaN : pose[5];
  }

  /**
   * 到珊瑚站標籤的水平距離（公尺），無有效估算回傳 NaN。
   * 優先用 targetpose_cameraspace 的 x/z 水平距離；無效時用 ty 三角估算：
   * 距離 = (標籤中心高 - 相機高) / tan(相機俯角 + ty)。
   */
  public double getDistanceMeters() {
    double[] pose = getTargetPose();
    if (pose != null && pose[2] > 0.05) {
      return Math.hypot(pose[0], pose[2]);
    }
    double angleRad = Math.toRadians(Vision.kCameraPitchDeg + getTyDeg());
    double heightDiff = Vision.kTagCenterHeightMeters - Vision.kCameraHeightMeters;
    if (angleRad <= Math.toRadians(1.0) || heightDiff <= 0) {
      return Double.NaN;
    }
    return heightDiff / Math.tan(angleRad);
  }

  @Override
  public void periodic() {
    SmartDashboard.putBoolean("Vision/HasTarget", hasTarget());
    SmartDashboard.putBoolean("Vision/HasCoralStation", hasCoralStationTarget());
    SmartDashboard.putNumber("Vision/TagId", getTagId());
    SmartDashboard.putNumber("Vision/TxDeg", getTxDeg());
    SmartDashboard.putNumber("Vision/TyDeg", getTyDeg());
    double distance = getDistanceMeters();
    SmartDashboard.putNumber("Vision/DistanceM", Double.isNaN(distance) ? -1.0 : distance);
  }
}
