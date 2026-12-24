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
import frc.robot.Constants.Placer;

/** 放管器：推送 NEO（進/出管）+ 角度 NEO 鍊條（encoder 角度 PID + 重力前饋）。 */
public class PlacerSubsystem extends SubsystemBase {
  private final SparkMax m_pushMotor = new SparkMax(Placer.kPushCanId, MotorType.kBrushless);
  private final SparkMax m_pivotMotor = new SparkMax(Placer.kPivotCanId, MotorType.kBrushless);
  private final RelativeEncoder m_pivotEncoder = m_pivotMotor.getEncoder();
  private final PIDController m_pivotPid =
      new PIDController(Placer.kPivotP, Placer.kPivotI, Placer.kPivotD);

  private double m_goalDeg = Placer.kStowAngleDeg;
  private boolean m_pivotManual = false;

  public PlacerSubsystem() {
    SparkMaxConfig pushConfig = new SparkMaxConfig();
    pushConfig
        .idleMode(IdleMode.kBrake)
        .inverted(Placer.kPushInverted)
        .smartCurrentLimit(Placer.kCurrentLimitAmps)
        .openLoopRampRate(0.05);
    m_pushMotor.configure(pushConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    SparkMaxConfig pivotConfig = new SparkMaxConfig();
    pivotConfig
        .idleMode(IdleMode.kBrake)
        .inverted(Placer.kPivotInverted)
        .smartCurrentLimit(Placer.kCurrentLimitAmps)
        .openLoopRampRate(0.1);
    pivotConfig.encoder
        .positionConversionFactor(Placer.kPivotPositionFactorDeg)
        .velocityConversionFactor(Placer.kPivotPositionFactorDeg / 60.0);
    m_pivotMotor.configure(
        pivotConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    // 開機假設放管器在 stow 角度；若不在，先手動移到 stow 再重啟或呼叫 zeroPivotEncoder()。
    m_pivotEncoder.setPosition(Placer.kStowAngleDeg);
    m_pivotPid.setTolerance(Placer.kToleranceDeg);
  }

  // ---- 推送 ----
  public void setPush(double output) {
    m_pushMotor.set(MathUtil.clamp(output, -1.0, 1.0));
  }

  public void intake() {
    setPush(Placer.kPushIntakeOutput);
  }

  public void score() {
    setPush(Placer.kPushScoreOutput);
  }

  public void stopPush() {
    m_pushMotor.stopMotor();
  }

  // ---- 角度 ----
  public double getAngleDeg() {
    return m_pivotEncoder.getPosition();
  }

  public double getGoalDeg() {
    return m_goalDeg;
  }

  public void setGoalDeg(double angleDeg) {
    m_goalDeg = MathUtil.clamp(angleDeg, Placer.kMinAngleDeg, Placer.kMaxAngleDeg);
    m_pivotManual = false;
  }

  /** 手動微調角度（duty cycle，正值抬升），含軟限位。放開後呼叫 holdPivot()。 */
  public void setPivotManual(double output) {
    m_pivotManual = true;
    double clamped =
        MathUtil.clamp(output, -Placer.kPivotManualOutput, Placer.kPivotManualOutput);
    double angle = getAngleDeg();
    if ((angle >= Placer.kMaxAngleDeg && clamped > 0)
        || (angle <= Placer.kMinAngleDeg && clamped < 0)) {
      clamped = 0;
    }
    m_pivotMotor.set(clamped);
  }

  public void holdPivot() {
    setGoalDeg(getAngleDeg());
  }

  public boolean pivotAtGoal() {
    return Math.abs(getAngleDeg() - m_goalDeg) <= Placer.kToleranceDeg;
  }

  public void zeroPivotEncoder() {
    m_pivotEncoder.setPosition(Placer.kStowAngleDeg);
    m_goalDeg = Placer.kStowAngleDeg;
  }

  public void stop() {
    stopPush();
    m_pivotMotor.stopMotor();
  }

  @Override
  public void periodic() {
    if (!m_pivotManual) {
      double gravityFf = Placer.kPivotG * Math.cos(Math.toRadians(getAngleDeg()));
      double output =
          MathUtil.clamp(
              m_pivotPid.calculate(getAngleDeg(), m_goalDeg) + gravityFf,
              -Placer.kPivotMaxOutput,
              Placer.kPivotMaxOutput);
      if (getAngleDeg() > Placer.kMaxAngleDeg && output > 0) {
        output = 0;
      } else if (getAngleDeg() < Placer.kMinAngleDeg && output < 0) {
        output = 0;
      }
      m_pivotMotor.set(output);
    }
    SmartDashboard.putNumber("Placer/AngleDeg", getAngleDeg());
    SmartDashboard.putNumber("Placer/GoalDeg", m_goalDeg);
    SmartDashboard.putBoolean("Placer/AtGoal", pivotAtGoal());
  }
}
