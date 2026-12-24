package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.Drive;
import frc.robot.Constants.Elevator;
import frc.robot.Constants.OI;
import frc.robot.Constants.Placer;
import frc.robot.commands.Autos;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.PlacerSubsystem;

/**
 * 按鍵表
 * 駕駛 Xbox(0)：左搖桿平移、右搖桿 X 旋轉、LB 慢速、Y 歸零 heading、
 *               B 切換 field/robot-relative、X（按住）煞車姿態
 * 操作員 Xbox(1)：A 電梯 stow、B L2、X L3、Y L4、POV 上 L1、
 *               LT（按住）取管：電梯 stow + 角度取管 + 推送吸入、
 *               RT（按住）放置：角度放置 + 推送推出、
 *               RB/LB（按住）手動電梯升/降、POV 左/右（按住）手動角度降/升
 */
public class RobotContainer {
  private final DriveSubsystem m_drive = new DriveSubsystem();
  private final ElevatorSubsystem m_elevator = new ElevatorSubsystem();
  private final PlacerSubsystem m_placer = new PlacerSubsystem();

  private final CommandXboxController m_driver = new CommandXboxController(OI.kDriverPort);
  private final CommandXboxController m_operator = new CommandXboxController(OI.kOperatorPort);

  public RobotContainer() {
    configureBindings();
  }

  private void configureBindings() {
    m_drive.setDefaultCommand(
        Commands.run(
            () -> {
              double slow = m_driver.leftBumper().getAsBoolean() ? OI.kSlowFactor : 1.0;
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

    m_driver.y().onTrue(Commands.runOnce(m_drive::zeroHeading, m_drive));
    m_driver.b().onTrue(Commands.runOnce(m_drive::toggleFieldRelative, m_drive));
    m_driver
        .x()
        .whileTrue(Commands.runEnd(m_drive::brakeStance, m_drive::stop, m_drive));

    // 電梯預設高度
    m_operator.a().onTrue(elevatorGoal(Elevator.kStowHeight));
    m_operator.b().onTrue(elevatorGoal(Elevator.kL2Height));
    m_operator.x().onTrue(elevatorGoal(Elevator.kL3Height));
    m_operator.y().onTrue(elevatorGoal(Elevator.kL4Height));
    m_operator.povUp().onTrue(elevatorGoal(Elevator.kL1Height));

    // 取管：降電梯 + 角度到取管位 + 推送吸入，放開停推送
    m_operator
        .leftTrigger(0.3)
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
    m_operator
        .rightTrigger(0.3)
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
        .rightBumper()
        .whileTrue(
            Commands.runEnd(
                () -> m_elevator.setManual(Elevator.kManualOutput),
                m_elevator::holdCurrent,
                m_elevator));
    m_operator
        .leftBumper()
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
