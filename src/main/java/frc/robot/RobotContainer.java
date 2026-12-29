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
 * 按鍵表（單支 PS5，port 0；與民眾體驗版同一套操作）：
 * 左搖桿移動、右搖桿 X 旋轉、L2（按住）視覺對準珊瑚站取管
 * （電梯降 stow + 角度自動 + 推送吸入）、R2（按住）放置管子（推送推出）、
 * 方向鍵上/下電梯升/降一階（stow→L1→L2→L3→L4）、放管器角度依電梯高度自動判定。
 * 輔助：L1 慢速、△ 歸零 heading、○ 切換 field/robot-relative、□（按住）煞車姿態。
 * 關主權限控制器在 public-experience 分支（民眾 port0、關主 port1），main 沒有。
 */
public class RobotContainer {
  private final DriveSubsystem m_drive = new DriveSubsystem();
  private final ElevatorSubsystem m_elevator = new ElevatorSubsystem();
  private final PlacerSubsystem m_placer = new PlacerSubsystem();
  private final VisionSubsystem m_vision = new VisionSubsystem();
  private final AlignToCoralStation m_align = new AlignToCoralStation(m_drive, m_vision);

  private final CommandPS5Controller m_controller = new CommandPS5Controller(OI.kDriverPort);

  private int m_levelIndex = 0; // 0=stow, 1=L1, 2=L2, 3=L3, 4=L4
  private int m_prevPov = -1;

  public RobotContainer() {
    configureBindings();
  }

  private void configureBindings() {
    m_controller.triangle().onTrue(Commands.runOnce(m_drive::zeroHeading, m_drive));
    m_controller.circle().onTrue(Commands.runOnce(m_drive::toggleFieldRelative, m_drive));

    // 中央控制迴圈：駕駛、對準、取放管、電梯階梯、角度自動判定統一處理
    m_drive.setDefaultCommand(
        Commands.run(this::controlLoop, m_drive, m_elevator, m_placer));
  }

  private void controlLoop() {
    // 方向鍵升/降一階（邊緣觸發）
    int pov = m_controller.getHID().getPOV();
    if (pov != m_prevPov) {
      if (pov == 0) {
        m_levelIndex = Math.min(m_levelIndex + 1, OI.kLevelHeightsMeters.length - 1);
      } else if (pov == 180) {
        m_levelIndex = Math.max(m_levelIndex - 1, 0);
      }
    }
    m_prevPov = pov;

    boolean aligning = m_controller.getL2Axis() > 0.3;
    if (aligning) {
      // 左扳機：視覺對準珊瑚站取管，電梯降 stow、推送吸入
      m_levelIndex = 0;
      m_elevator.setGoal(OI.kLevelHeightsMeters[0]);
      m_placer.intake();
      m_align.step();
    } else if (m_controller.square().getAsBoolean()) {
      m_drive.brakeStance();
      m_placer.stopPush();
    } else {
      // 左搖桿移動、右搖桿旋轉（L1 慢速）
      double slow = m_controller.L1().getAsBoolean() ? OI.kSlowFactor : 1.0;
      double maxSpeed = Drive.kMaxSpeedMps * slow;
      double vx =
          -square(MathUtil.applyDeadband(m_controller.getLeftY(), OI.kDeadband)) * maxSpeed;
      double vy =
          -square(MathUtil.applyDeadband(m_controller.getLeftX(), OI.kDeadband)) * maxSpeed;
      double omega =
          -square(MathUtil.applyDeadband(m_controller.getRightX(), OI.kDeadband))
              * Drive.kMaxAngularRadPerSec
              * slow;
      // 向量總量限制：斜推合速度不超過上限
      double speed = Math.hypot(vx, vy);
      if (speed > maxSpeed) {
        vx *= maxSpeed / speed;
        vy *= maxSpeed / speed;
      }
      m_drive.drive(vx, vy, omega);

      // 右扳機：放置管子；沒按就停推送
      if (m_controller.getR2Axis() > 0.3) {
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

    SmartDashboard.putNumber("Main/Level", m_levelIndex);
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
