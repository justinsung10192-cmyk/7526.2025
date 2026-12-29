package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import frc.robot.Constants.OI;
import frc.robot.Constants.Public;
import frc.robot.commands.AlignToCoralStation;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.PlacerSubsystem;
import frc.robot.subsystems.VisionSubsystem;

/**
 * 民眾體驗模式（public-experience 分支）。
 *
 * 兩支 PS5 操作方式相同：民眾 port0、關主 port1。
 * 左搖桿移動、右搖桿 X 旋轉（robot-relative、低速上限，民眾更慢）、
 * L2（按住）視覺對準珊瑚站 + 電梯降 stow + 角度自動 + 推送吸入取管、
 * R2（按住）放置管子（推送推出）、方向鍵上/下電梯升/降一階
 * （stow→L1→L2→L3→L4）、放管器角度依電梯高度自動判定。
 *
 * 關主權限較高：關主有輸入時覆蓋民眾；關主 Create 鍵切換暫停民眾控制器
 * （再按復原），暫停時民眾所有輸入無效，關主照常可操作。
 */
public class RobotContainer {
  private final DriveSubsystem m_drive = new DriveSubsystem();
  private final ElevatorSubsystem m_elevator = new ElevatorSubsystem();
  private final PlacerSubsystem m_placer = new PlacerSubsystem();
  private final VisionSubsystem m_vision = new VisionSubsystem();

  private final CommandPS5Controller m_public = new CommandPS5Controller(Public.kPublicPort);
  private final CommandPS5Controller m_host = new CommandPS5Controller(Public.kHostPort);

  private final AlignToCoralStation m_alignPublic =
      new AlignToCoralStation(
          m_drive, m_vision, Public.kPublicAlignMaxSpeedMps,
          Public.kPublicAlignMaxAngularRadPerSec);
  private final AlignToCoralStation m_alignHost =
      new AlignToCoralStation(
          m_drive, m_vision, Public.kHostAlignMaxSpeedMps, Public.kHostAlignMaxAngularRadPerSec);

  private boolean m_publicPaused = false;
  private int m_levelIndex = 0; // 0=stow, 1=L1, 2=L2, 3=L3, 4=L4
  private int m_prevPublicPov = -1;
  private int m_prevHostPov = -1;

  public RobotContainer() {
    configureBindings();
  }

  private void configureBindings() {
    // 關主停止按鈕：切換暫停/復原民眾控制器（只能關主觸發）
    m_host.create().onTrue(Commands.runOnce(() -> m_publicPaused = !m_publicPaused));

    // 中央控制迴圈：統一仲裁關主/民眾輸入，保證暫停與覆蓋規則
    m_drive.setDefaultCommand(Commands.run(this::controlLoop, m_drive, m_elevator, m_placer));
  }

  private boolean hasInput(CommandPS5Controller c) {
    return Math.abs(c.getLeftX()) > OI.kDeadband
        || Math.abs(c.getLeftY()) > OI.kDeadband
        || Math.abs(c.getRightX()) > OI.kDeadband
        || c.getL2Axis() > 0.3
        || c.getR2Axis() > 0.3
        || c.getHID().getPOV() != -1;
  }

  private void controlLoop() {
    // 民眾速度總管理：-1~1 總倍率，負值視為 0（停），只影響民眾、不影響關主
    double speedScale =
        MathUtil.clamp(
            SmartDashboard.getNumber("Public/SpeedScale", Public.kPublicSpeedScaleDefault),
            0.0,
            1.0);
    m_alignPublic.setLimits(
        Public.kPublicAlignMaxSpeedMps * speedScale,
        Public.kPublicAlignMaxAngularRadPerSec * speedScale);
    SmartDashboard.putNumber("Public/SpeedScaleEffective", speedScale);

    boolean hostActive = hasInput(m_host);
    boolean publicActive = !m_publicPaused && hasInput(m_public);

    CommandPS5Controller active = null;
    boolean isHost = false;
    if (hostActive) {
      active = m_host; // 關主覆蓋民眾
      isHost = true;
    } else if (publicActive) {
      active = m_public;
    }

    // 方向鍵升/降一階（邊緣觸發；暫停時民眾方向鍵無效）
    int hostPov = m_host.getHID().getPOV();
    int publicPov = m_public.getHID().getPOV();
    if (hostPov != m_prevHostPov) {
      stepLevel(hostPov);
    } else if (!m_publicPaused && publicPov != m_prevPublicPov && !hostActive) {
      stepLevel(publicPov);
    }
    m_prevHostPov = hostPov;
    m_prevPublicPov = publicPov;

    boolean aligning = active != null && active.getL2Axis() > 0.3;
    if (aligning) {
      // L2：對準珊瑚站取管，電梯降 stow、推送吸入
      m_levelIndex = 0;
      m_elevator.setGoal(Public.kLevelHeightsMeters[0]);
      m_placer.setPush(Public.kPushIntakeOutput);
      (isHost ? m_alignHost : m_alignPublic).step();
    } else {
      // 手動駕駛（robot-relative、低速上限）
      double maxSpeed =
          isHost ? Public.kHostMaxSpeedMps : Public.kPublicMaxSpeedMps * speedScale;
      // 電梯高（L3 以上）時民眾降速，關主不受限
      if (!isHost && m_levelIndex >= Public.kHighElevatorLevelIndex) {
        maxSpeed *= Public.kHighElevatorSpeedScale;
      }
      double maxAngular =
          isHost
              ? Public.kHostMaxAngularRadPerSec
              : Public.kPublicMaxAngularRadPerSec * speedScale;
      double vx = 0.0;
      double vy = 0.0;
      double omega = 0.0;
      if (active != null) {
        vx = -square(MathUtil.applyDeadband(active.getLeftY(), OI.kDeadband)) * maxSpeed;
        vy = -square(MathUtil.applyDeadband(active.getLeftX(), OI.kDeadband)) * maxSpeed;
        omega = -square(MathUtil.applyDeadband(active.getRightX(), OI.kDeadband)) * maxAngular;
      }
      // 向量總量限制：斜推合速度不超過上限
      double speed = Math.hypot(vx, vy);
      if (speed > maxSpeed) {
        vx *= maxSpeed / speed;
        vy *= maxSpeed / speed;
      }
      m_drive.driveRobotRelative(vx, vy, omega);
      SmartDashboard.putNumber("Public/SpeedLimitMps", maxSpeed);

      // R2：放置管子；沒按扳機就停推送
      if (active != null && active.getR2Axis() > 0.3) {
        m_placer.setPush(Public.kPushScoreOutput);
      } else {
        m_placer.stopPush();
      }
    }

    // 電梯到目前階層高度；放管器角度依高度自動判定
    double goalHeight = Public.kLevelHeightsMeters[m_levelIndex];
    if (!aligning) {
      m_elevator.setGoal(goalHeight);
    }
    m_placer.setGoalDeg(Public.angleForHeight(goalHeight));

    SmartDashboard.putBoolean("Public/Paused", m_publicPaused);
    SmartDashboard.putNumber("Public/Level", m_levelIndex);
    SmartDashboard.putString(
        "Public/ActiveController", active == null ? "none" : (isHost ? "host" : "public"));
  }

  private void stepLevel(int pov) {
    if (pov == 0) { // 方向鍵上：升一階
      m_levelIndex = Math.min(m_levelIndex + 1, Public.kLevelHeightsMeters.length - 1);
    } else if (pov == 180) { // 方向鍵下：降一階
      m_levelIndex = Math.max(m_levelIndex - 1, 0);
    }
  }

  private static double square(double value) {
    return Math.copySign(value * value, value);
  }

  /** 民眾體驗模式不跑自動，避免無人預期下動作。 */
  public Command getAutonomousCommand() {
    return Commands.none();
  }

  /** disable 時停所有機構。 */
  public void stopAll() {
    m_drive.stop();
    m_elevator.stop();
    m_placer.stop();
  }
}
