package frc.robot.subsystems;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.Elevator;

/** 電梯：雙 NEO 鍊條驅動、反向跟隨；encoder 換算滑車高度（公尺），PID + 重力前饋。 */
public class ElevatorSubsystem extends SubsystemBase {
  private final SparkMax m_leader = new SparkMax(Elevator.kLeftCanId, MotorType.kBrushless);
  private final SparkMax m_follower = new SparkMax(Elevator.kRightCanId, MotorType.kBrushless);
  private final RelativeEncoder m_encoder = m_leader.getEncoder();
  private final PIDController m_pid =
      new PIDController(Elevator.kP, Elevator.kI, Elevator.kD);

  private double m_goalMeters = Elevator.kStowHeight;
  private boolean m_manual = false;

  public ElevatorSubsystem() {
    SparkMaxConfig leaderConfig = new SparkMaxConfig();
    leaderConfig
        .idleMode(IdleMode.kBrake)
        .inverted(Elevator.kLeaderInverted)
        .smartCurrentLimit(Elevator.kCurrentLimitAmps)
        .openLoopRampRate(0.1);
    leaderConfig.encoder
        .positionConversionFactor(Elevator.kPositionFactorMeters)
        .velocityConversionFactor(Elevator.kPositionFactorMeters / 60.0);
    m_leader.configure(leaderConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    SparkMaxConfig followerConfig = new SparkMaxConfig();
    followerConfig
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(Elevator.kCurrentLimitAmps)
        .follow(m_leader, true); // 反向：兩顆 NEO 對向安裝
    m_follower.configure(
        followerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    // 開機假設滑車在最低點；若不在，先手動降到底再重啟或呼叫 zeroEncoder()。
    m_encoder.setPosition(0);
    m_pid.setTolerance(Elevator.kToleranceMeters);
  }

  public double getHeightMeters() {
    return m_encoder.getPosition();
  }

  public double getGoalMeters() {
    return m_goalMeters;
  }

  public void setGoal(double heightMeters) {
    m_goalMeters = MathUtil.clamp(heightMeters, Elevator.kMinHeight, Elevator.kMaxHeight);
    m_manual = false;
  }

  /** 手動微調（duty cycle，正值上升），含軟限位。放開後呼叫 holdCurrent()。 */
  public void setManual(double output) {
    m_manual = true;
    double clamped = MathUtil.clamp(output, -Elevator.kManualOutput, Elevator.kManualOutput);
    m_leader.set(applySoftLimits(clamped));
  }

  public void holdCurrent() {
    setGoal(getHeightMeters());
  }

  public boolean atGoal() {
    return Math.abs(getHeightMeters() - m_goalMeters) <= Elevator.kToleranceMeters;
  }

  public void zeroEncoder() {
    m_encoder.setPosition(0);
    m_goalMeters = Elevator.kStowHeight;
  }

  public void stop() {
    m_leader.stopMotor();
  }

  private double applySoftLimits(double output) {
    double height = getHeightMeters();
    if ((height >= Elevator.kMaxHeight && output > 0)
        || (height <= Elevator.kMinHeight && output < 0)) {
      return 0;
    }
    return output;
  }

  @Override
  public void periodic() {
    if (!m_manual) {
      double output =
          MathUtil.clamp(
              m_pid.calculate(getHeightMeters(), m_goalMeters) + Elevator.kG,
              -Elevator.kMaxOutput,
              Elevator.kMaxOutput);
      // 目標在限位內時仍允許 PID 往目標方向出力；超出限位才截斷。
      if (getHeightMeters() > Elevator.kMaxHeight && output > 0) {
        output = 0;
      } else if (getHeightMeters() < Elevator.kMinHeight && output < 0) {
        output = 0;
      }
      m_leader.set(output);
    }
    SmartDashboard.putNumber("Elevator/HeightM", getHeightMeters());
    SmartDashboard.putNumber("Elevator/GoalM", m_goalMeters);
    SmartDashboard.putBoolean("Elevator/AtGoal", atGoal());
  }
}
