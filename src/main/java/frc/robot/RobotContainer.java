package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.Drive;
import frc.robot.Constants.Elevator;
import frc.robot.Constants.OI;
import frc.robot.Constants.Placer;
import frc.robot.commands.AlignToCoralStation;
import frc.robot.commands.Autos;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.PlacerSubsystem;
import frc.robot.subsystems.VisionSubsystem;

/**
 * 按鍵表
 * 駕駛 PS5(0)：左搖桿平移、右搖桿 X 旋轉、L1 慢速、L2（按住）視覺對準珊瑚站、△ 歸零 heading、
 *               ○ 切換 field/robot-relative、□（按住）煞車姿態
 * 操作員 PS5(1)：✕ 電梯 stow、○ L2、□ L3、△ L4、POV 上 L1、
 *               L2（按住）取管：電梯 stow + 角度取管 + 推送吸入、
 *               R2（按住）放置：角度放置 + 推送推出、
 *               R1/L1（按住）手動電梯升/降、POV 左/右（按住）手動角度降/升
 */
public class RobotContainer {
  private final DriveSubsystem m_drive = new DriveSubsystem();
  private final ElevatorSubsystem m_elevator = new ElevatorSubsystem();
  private final PlacerSubsystem m_placer = new PlacerSubsystem();
  private final VisionSubsystem m_vision = new VisionSubsystem();

  private final CommandPS5Controller m_driver = new CommandPS5Controller(OI.kDriverPort);
  private final CommandPS5Controller m_operator = new CommandPS5Controller(OI.kOperatorPort);

  public RobotContainer() {
    configureBindings();
  }

  private void configureBindings() {
    m_drive.setDefaultCommand(
        Commands.run(
            () -> {
              double slow = m_driver.L1().getAsBoolean() ? OI.kSlowFactor : 1.0;
              double vx =
                  -square(MathUtil.applyDeadband(m_driver.getLeftY(), OI.kDeadband))
                      * Drive.kMaxSpeedMps
                      * slow;
              double vy =
                  -square(MathUtil.applyDeadband(m_driver.getLeftX(), OI.kDeadband))
                      * Drive.kMaxSpeedMps
                      * slow;
              double omega =
                  -square(MathUtil.applyDeadband(m_driver.getRightX(), OI.kDeadband))
                      * Drive.kMaxAngularRadPerSec
                      * slow;
              m_drive.drive(vx, vy, omega);
            },
            m_drive));

    // L2 按住：視覺對準珊瑚站（覆蓋手動駕駛），放開回手動
    new Trigger(() -> m_driver.getL2Axis() > 0.3)
        .whileTrue(new AlignToCoralStation(m_drive, m_vision));

    m_driver.triangle().onTrue(Commands.runOnce(m_drive::zeroHeading, m_drive));
    m_driver.circle().onTrue(Commands.runOnce(m_drive::toggleFieldRelative, m_drive));
    m_driver
        .square()
        .whileTrue(Commands.runEnd(m_drive::brakeStance, m_drive::stop, m_drive));

    // 電梯預設高度
    m_operator.cross().onTrue(elevatorGoal(Elevator.kStowHeight));
    m_operator.circle().onTrue(elevatorGoal(Elevator.kL2Height));
    m_operator.square().onTrue(elevatorGoal(Elevator.kL3Height));
    m_operator.triangle().onTrue(elevatorGoal(Elevator.kL4Height));
    m_operator.povUp().onTrue(elevatorGoal(Elevator.kL1Height));

    // 取管：降電梯 + 角度到取管位 + 推送吸入，放開停推送
    new Trigger(() -> m_operator.getL2Axis() > 0.3)
        .whileTrue(
            Commands.runEnd(
                () -> {
                  m_elevator.setGoal(Elevator.kStowHeight);
                  m_placer.setGoalDeg(Placer.kIntakeAngleDeg);
                  m_placer.intake();
                },
                m_placer::stopPush,
                m_elevator,
                m_placer));

    // 放置：角度到放置位 + 推送推出，放開停推送
    new Trigger(() -> m_operator.getR2Axis() > 0.3)
        .whileTrue(
            Commands.runEnd(
                () -> {
                  m_placer.setGoalDeg(Placer.kScoreAngleDeg);
                  m_placer.score();
                },
                m_placer::stopPush,
                m_placer));

    // 手動電梯升/降，放開保持目前高度
    m_operator
        .R1()
        .whileTrue(
            Commands.runEnd(
                () -> m_elevator.setManual(Elevator.kManualOutput),
                m_elevator::holdCurrent,
                m_elevator));
    m_operator
        .L1()
        .whileTrue(
            Commands.runEnd(
                () -> m_elevator.setManual(-Elevator.kManualOutput),
                m_elevator::holdCurrent,
                m_elevator));

    // 手動角度升/降，放開保持目前角度
    m_operator
        .povRight()
        .whileTrue(
            Commands.runEnd(
                () -> m_placer.setPivotManual(Placer.kPivotManualOutput),
                m_placer::holdPivot,
                m_placer));
    m_operator
        .povLeft()
        .whileTrue(
            Commands.runEnd(
                () -> m_placer.setPivotManual(-Placer.kPivotManualOutput),
                m_placer::holdPivot,
                m_placer));
  }

  private Command elevatorGoal(double heightMeters) {
    return Commands.runOnce(() -> m_elevator.setGoal(heightMeters), m_elevator);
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
