package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import frc.robot.Constants.Drive;
import frc.robot.Constants.OI;
import frc.robot.commands.AlignToCoralStation;
import frc.robot.commands.Autos;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.PlacerSubsystem;
import frc.robot.subsystems.VisionSubsystem;

/**
 * 按鍵表（兩支 PS5 操作方式相同，與民眾體驗版同一套）：
 * 主控制器 port 0、關主控制器 port 1。左搖桿移動、右搖桿 X 旋轉、
 * L2（按住）視覺對準珊瑚站取管（電梯降 stow + 角度自動 + 推送吸入）、
 * R2（按住）放置管子（推送推出）、方向鍵上/下電梯升/降一階（stow→L1→L2→L3→L4）、
 * 放管器角度依電梯高度自動判定。
 * 輔助：L1 慢速、△ 歸零 heading、○ 切換 field/robot-relative、□（按住）煞車姿態。
 * 關主權限較高：關主有輸入時覆蓋主控制器；關主 Create 鍵切換暫停主控制器
 * （再按復原），暫停時主控制器所有輸入無效，關主照常操作。
 */
public class RobotContainer {
  private final DriveSubsystem m_drive = new DriveSubsystem();
  private final ElevatorSubsystem m_elevator = new ElevatorSubsystem();
  private final PlacerSubsystem m_placer = new PlacerSubsystem();
  private final VisionSubsystem m_vision = new VisionSubsystem();
  private final AlignToCoralStation m_align = new AlignToCoralStation(m_drive, m_vision);

  private final CommandPS5Controller m_main = new CommandPS5Controller(OI.kDriverPort);
  private final CommandPS5Controller m_host = new CommandPS5Controller(OI.kOperatorPort);

  private boolean m_mainPaused = false;
  private int m_levelIndex = 0; // 0=stow, 1=L1, 2=L2, 3=L3, 4=L4
  private int m_prevMainPov = -1;
  private int m_prevHostPov = -1;

  public RobotContainer() {
    configureBindings();
  }

  private void configureBindings() {
    // 關主停止按鈕：切換暫停/復原主控制器（只能關主觸發）
    m_host.create().onTrue(Commands.runOnce(() -> m_mainPaused = !m_mainPaused));

    // 中央控制迴圈：統一仲裁關主/主控制器輸入，保證暫停與覆蓋規則
    m_drive.setDefaultCommand(
        Commands.run(this::controlLoop, m_drive, m_elevator, m_placer));
  }

  private boolean hasInput(CommandPS5Controller c) {
    return Math.abs(c.getLeftX()) > OI.kDeadband
        || Math.abs(c.getLeftY()) > OI.kDeadband
        || Math.abs(c.getRightX()) > OI.kDeadband
        || c.getL2Axis() > 0.3
        || c.getR2Axis() > 0.3
        || c.getHID().getPOV() != -1
        || c.L1().getAsBoolean()
        || c.square().getAsBoolean()
        || c.triangle().getAsBoolean()
        || c.circle().getAsBoolean();
  }

  private void controlLoop() {
    boolean hostActive = hasInput(m_host);
    boolean mainActive = !m_mainPaused && hasInput(m_main);

    CommandPS5Controller active = null;
    boolean isHost = false;
    if (hostActive) {
      active = m_host; // 關主覆蓋主控制器
      isHost = true;
    } else if (mainActive) {
      active = m_main;
    }

    // 方向鍵升/降一階（邊緣觸發；暫停時主控制器方向鍵無效）
    int hostPov = m_host.getHID().getPOV();
    int mainPov = m_main.getHID().getPOV();
    if (hostPov != m_prevHostPov) {
      stepLevel(hostPov);
    } else if (!m_mainPaused && mainPov != m_prevMainPov && !hostActive) {
      stepLevel(mainPov);
    }
    m_prevHostPov = hostPov;
    m_prevMainPov = mainPov;

    // 輔助鍵（邊緣觸發，跟著目前生效的控制器）
    if (active != null && active.triangle().getAsBoolean() && !m_prevTriangle) {
      m_drive.zeroHeading();
    }
    if (active != null && active.circle().getAsBoolean() && !m_prevCircle) {
      m_drive.toggleFieldRelative();
    }
    m_prevTriangle = active != null && active.triangle().getAsBoolean();
    m_prevCircle = active != null && active.circle().getAsBoolean();

    boolean aligning = active != null && active.getL2Axis() > 0.3;
    if (aligning) {
      // 左扳機：視覺對準珊瑚站取管，電梯降 stow、推送吸入
      m_levelIndex = 0;
      m_elevator.setGoal(OI.kLevelHeightsMeters[0]);
      m_placer.intake();
      m_align.step();
    } else if (active != null && active.square().getAsBoolean()) {
      m_drive.brakeStance();
      m_placer.stopPush();
    } else {
      // 左搖桿移動、右搖桿旋轉（L1 慢速）
      double slow =
          active != null && active.L1().getAsBoolean() ? OI.kSlowFactor : 1.0;
      double maxSpeed = Drive.kMaxSpeedMps * slow;
      double vx = 0.0;
      double vy = 0.0;
      double omega = 0.0;
      if (active != null) {
        vx = -square(MathUtil.applyDeadband(active.getLeftY(), OI.kDeadband)) * maxSpeed;
        vy = -square(MathUtil.applyDeadband(active.getLeftX(), OI.kDeadband)) * maxSpeed;
        omega =
            -square(MathUtil.applyDeadband(active.getRightX(), OI.kDeadband))
                * Drive.kMaxAngularRadPerSec
                * slow;
      }
      // 向量總量限制：斜推合速度不超過上限
      double speed = Math.hypot(vx, vy);
      if (speed > maxSpeed) {
        vx *= maxSpeed / speed;
        vy *= maxSpeed / speed;
      }
      m_drive.drive(vx, vy, omega);

      // 右扳機：放置管子；沒按就停推送
      if (active != null && active.getR2Axis() > 0.3) {
        m_placer.score();
      } else {
        m_placer.stopPush();
      }
    }

    // 電梯到目前階層高度；放管器角度依高度自動判定
    double goalHeight = OI.kLevelHeightsMeters[m_levelIndex];
    if (!aligning) {
      m_elevator.setGoal(goalHeight);
    }
    m_placer.setGoalDeg(OI.angleForHeight(goalHeight));

    SmartDashboard.putBoolean("Main/Paused", m_mainPaused);
    SmartDashboard.putNumber("Main/Level", m_levelIndex);
    SmartDashboard.putString(
        "Main/ActiveController", active == null ? "none" : (isHost ? "host" : "main"));
  }

  private boolean m_prevTriangle = false;
  private boolean m_prevCircle = false;

  private void stepLevel(int pov) {
    if (pov == 0) {
      m_levelIndex = Math.min(m_levelIndex + 1, OI.kLevelHeightsMeters.length - 1);
    } else if (pov == 180) {
      m_levelIndex = Math.max(m_levelIndex - 1, 0);
    }
  }

  private static double square(double value) {
    return Math.copySign(value * value, value);
  }

  public Command getAutonomousCommand() {
    return Autos.scoreL4AndBack(m_drive, m_elevator, m_placer);
  }

  /** disable 時停所有機構。 */
  public void stopAll() {
    m_drive.stop();
    m_elevator.stop();
    m_placer.stop();
  }
}
