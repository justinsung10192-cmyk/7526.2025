package frc.robot.subsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.Constants.Drive;

/** 單一 Swerve 模組：Falcon drive（速度閉迴路）+ Falcon steer（位置閉迴路）。 */
public class SwerveModule {
  private final String m_name;
  private final TalonFX m_driveMotor;
  private final TalonFX m_steerMotor;
  private final double m_offsetRot;
  private final VelocityVoltage m_driveRequest = new VelocityVoltage(0);
  private final PositionVoltage m_steerRequest = new PositionVoltage(0);

  public SwerveModule(
      String name,
      int driveCanId,
      int steerCanId,
      boolean driveInverted,
      boolean steerInverted,
      double offsetRot) {
    m_name = name;
    m_offsetRot = offsetRot;
    m_driveMotor = new TalonFX(driveCanId, CANBus.roboRIO());
    m_steerMotor = new TalonFX(steerCanId, CANBus.roboRIO());

    TalonFXConfiguration driveConfig = new TalonFXConfiguration();
    driveConfig.MotorOutput.Inverted =
        driveInverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    driveConfig.CurrentLimits.StatorCurrentLimit = Drive.kDriveStatorLimitAmps;
    driveConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    driveConfig.CurrentLimits.SupplyCurrentLimit = Drive.kDriveSupplyLimitAmps;
    driveConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    driveConfig.Feedback.SensorToMechanismRatio = Drive.kDriveGearRatio;
    driveConfig.Slot0.kP = Drive.kDriveKp;
    driveConfig.Slot0.kS = Drive.kDriveKs;
    driveConfig.Slot0.kV = Drive.kDriveKv;
    m_driveMotor.getConfigurator().apply(driveConfig);
    m_driveMotor.setPosition(0);

    TalonFXConfiguration steerConfig = new TalonFXConfiguration();
    steerConfig.MotorOutput.Inverted =
        steerInverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    steerConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    steerConfig.CurrentLimits.StatorCurrentLimit = Drive.kSteerStatorLimitAmps;
    steerConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    steerConfig.CurrentLimits.SupplyCurrentLimit = Drive.kSteerSupplyLimitAmps;
    steerConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    steerConfig.Feedback.SensorToMechanismRatio = Drive.kSteerGearRatio;
    steerConfig.ClosedLoopGeneral.ContinuousWrap = true;
    steerConfig.Slot0.kP = Drive.kSteerKp;
    steerConfig.Slot0.kD = Drive.kSteerKd;
    m_steerMotor.getConfigurator().apply(steerConfig);
    // 無絕對編碼器：開機假設輪子朝前，將 encoder 種子設為偏移值。
    m_steerMotor.setPosition(m_offsetRot);
  }

  public String getName() {
    return m_name;
  }

  private Rotation2d getAngle() {
    return Rotation2d.fromRotations(m_steerMotor.getPosition().getValueAsDouble() - m_offsetRot);
  }

  public SwerveModuleState getState() {
    double speedMps =
        m_driveMotor.getVelocity().getValueAsDouble()
            * Math.PI
            * Drive.kWheelDiameterMeters;
    return new SwerveModuleState(speedMps, getAngle());
  }

  public SwerveModulePosition getPosition() {
    double distanceMeters =
        m_driveMotor.getPosition().getValueAsDouble()
            * Math.PI
            * Drive.kWheelDiameterMeters;
    return new SwerveModulePosition(distanceMeters, getAngle());
  }

  public void setDesiredState(SwerveModuleState desiredState) {
    SwerveModuleState state =
        new SwerveModuleState(desiredState.speedMetersPerSecond, desiredState.angle);
    state.optimize(getAngle());
    state.cosineScale(getAngle());
    double wheelRotPerSec =
        state.speedMetersPerSecond / (Math.PI * Drive.kWheelDiameterMeters);
    m_driveMotor.setControl(m_driveRequest.withVelocity(wheelRotPerSec));
    m_steerMotor.setControl(
        m_steerRequest.withPosition(state.angle.getRotations() + m_offsetRot));
  }

  public void stop() {
    m_driveMotor.stopMotor();
    m_steerMotor.stopMotor();
  }
}
