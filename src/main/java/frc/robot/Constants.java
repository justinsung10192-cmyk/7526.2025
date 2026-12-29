package frc.robot;

/**
 * 全機參數集中處。標 TODO 校準者為規格未給的實機數值，上機前必須逐項確認/量測。
 * 規格（readme.md）：2025 主題、Swerve 底盤 8 顆 Falcon（4 組齒輪箱）；
 * 電梯雙 NEO 鍊條反向；放管器推送 NEO + 角度 NEO 鍊條；電梯與角度皆有 encoder。
 */
public final class Constants {
  private Constants() {}

  public static final class OI {
    public static final int kDriverPort = 0;
    public static final int kOperatorPort = 1;
    public static final double kDeadband = 0.08;
    public static final double kSlowFactor = 0.35; // LB 慢速倍率
  }

  public static final class Drive {
    // CAN ID：FL / FR / BL / BR 的 drive、steer（Falcon/TalonFX）TODO 校準：與實機 ID 對照
    public static final int[] kDriveCanIds = {1, 3, 5, 7};
    public static final int[] kSteerCanIds = {2, 4, 6, 8};
    // 馬達方向（依模組安裝方向）TODO 校準：逐顆確認正轉方向
    public static final boolean[] kDriveInverted = {false, false, false, false};
    public static final boolean[] kSteerInverted = {false, false, false, false};
    // 轉向零點偏移（圈）。無絕對編碼器規格：開機假設四輪朝前歸零；
    // 若日後加 CANcoder，改用絕對編碼器種子並在此填量測偏移。TODO 校準
    public static final double[] kSteerOffsetsRot = {0.0, 0.0, 0.0, 0.0};

    public static final double kTrackWidthMeters = 0.60; // TODO 校準：左右輪中心距
    public static final double kWheelBaseMeters = 0.60; // TODO 校準：前後輪中心距
    public static final double kWheelDiameterMeters = 0.1016; // 4 吋輪 TODO 校準
    public static final double kDriveGearRatio = 6.75; // TODO 校準：drive 齒比
    public static final double kSteerGearRatio = 12.8; // TODO 校準：steer 齒比

    public static final double kMaxSpeedMps = 4.5; // TODO 校準：依實測極速
    public static final double kMaxAngularRadPerSec = Math.PI * 2.0;

    // drive 速度閉迴路（VelocityVoltage，單位：輪圈/秒）TODO 校準 PID
    public static final double kDriveKp = 0.15;
    public static final double kDriveKs = 0.10;
    public static final double kDriveKv = 0.76; // 約 12V / (Falcon 自由轉速換算輪速)
    // steer 位置閉迴路（PositionVoltage，單位：模組圈）TODO 校準 PID
    public static final double kSteerKp = 20.0;
    public static final double kSteerKd = 0.5;

    public static final double kDriveStatorLimitAmps = 80.0;
    public static final double kDriveSupplyLimitAmps = 40.0;
    public static final double kSteerStatorLimitAmps = 40.0;
    public static final double kSteerSupplyLimitAmps = 30.0;
  }

  public static final class Elevator {
    public static final int kLeftCanId = 9; // NEO/SparkMax TODO 校準
    public static final int kRightCanId = 10; // NEO/SparkMax，反向跟隨 TODO 校準
    public static final boolean kLeaderInverted = false; // TODO 校準：正輸出須上升

    public static final double kGearRatio = 5.0; // TODO 校準：馬達:鏈輪齒比
    public static final double kSprocketPitchDiameterMeters = 0.0364; // TODO 校準：鏈輪節圓直徑
    public static final double kCascadeFactor = 1.0; // TODO 校準：級聯電梯填 2
    /** encoder 位置換算：公尺/馬達圈。 */
    public static final double kPositionFactorMeters =
        Math.PI * kSprocketPitchDiameterMeters / kGearRatio * kCascadeFactor;

    // 預設高度（滑車行程，公尺）TODO 校準：依 2025 REEFSCAPE L1~L4 實測放置高度調整
    public static final double kStowHeight = 0.0;
    public static final double kL1Height = 0.25;
    public static final double kL2Height = 0.55;
    public static final double kL3Height = 0.95;
    public static final double kL4Height = 1.45;

    public static final double kMinHeight = 0.0; // 軟限位 TODO 校準
    public static final double kMaxHeight = 1.55; // 軟限位 TODO 校準
    public static final double kToleranceMeters = 0.02;

    // WPILib PID（輸出為 duty cycle）+ 重力前饋 TODO 校準
    public static final double kP = 6.0;
    public static final double kI = 0.0;
    public static final double kD = 0.15;
    public static final double kG = 0.05; // 抵銷滑車重力
    public static final double kMaxOutput = 0.85;
    public static final double kManualOutput = 0.35;
    public static final int kCurrentLimitAmps = 40;
  }

  public static final class Placer {
    public static final int kPushCanId = 11; // 推送 NEO TODO 校準
    public static final int kPivotCanId = 12; // 角度 NEO TODO 校準
    public static final boolean kPushInverted = false; // TODO 校準：正輸出須推出管子
    public static final boolean kPivotInverted = false; // TODO 校準：正輸出須抬升角度

    public static final double kPushIntakeOutput = -0.55; // 吸入/收管 TODO 校準
    public static final double kPushScoreOutput = 0.70; // 推出放置 TODO 校準

    public static final double kPivotGearRatio = 25.0; // TODO 校準：馬達:角度軸齒比（含鍊條）
    /** encoder 位置換算：度/馬達圈。角度定義：0 度 = 水平朝前，正值朝上。 */
    public static final double kPivotPositionFactorDeg = 360.0 / kPivotGearRatio;

    // 預設角度（度）TODO 校準
    public static final double kStowAngleDeg = 70.0;
    public static final double kIntakeAngleDeg = 10.0;
    public static final double kScoreAngleDeg = 35.0;

    public static final double kMinAngleDeg = -10.0; // 軟限位 TODO 校準
    public static final double kMaxAngleDeg = 85.0; // 軟限位 TODO 校準
    public static final double kToleranceDeg = 2.0;

    // 角度 PID（輸出 duty cycle）+ 重力前饋（kG * cos(角度)）TODO 校準
    public static final double kPivotP = 0.02;
    public static final double kPivotI = 0.0;
    public static final double kPivotD = 0.001;
    public static final double kPivotG = 0.04;
    public static final double kPivotMaxOutput = 0.6;
    public static final double kPivotManualOutput = 0.25;
    public static final int kCurrentLimitAmps = 30;
  }

  public static final class Vision {
    public static final String kTableName = "limelight"; // TODO 校準：Limelight 名稱
    /** 2025 珊瑚站 AprilTag ID（官方手冊）：紅 1、2，藍 12、13。 */
    public static final int[] kCoralStationTagIds = {1, 2, 12, 13};

    // 相機安裝 TODO 校準：量測相機離地高度與俯角（朝上為正）
    public static final double kCameraHeightMeters = 0.60;
    public static final double kCameraPitchDeg = 20.0;
    // 珊瑚站標籤：面板底 1.35m，標籤中心約 1.485m（官方場地尺寸）
    public static final double kTagCenterHeightMeters = 1.485;

    // 對準目標與增益 TODO 校準
    public static final double kTargetDistanceMeters = 0.9; // 停在標籤前距離
    public static final double kDistanceToleranceMeters = 0.05;
    public static final double kTxToleranceDeg = 1.0;
    public static final double kYawToleranceDeg = 3.0;
    public static final double kTargetYawDeg = 0.0; // 正對標籤時的 targetpose yaw
    public static final double kDistanceKp = 1.2; // (m/s)/m
    public static final double kTxKp = 0.03; // (m/s)/deg
    public static final double kYawKp = 0.02; // (rad/s)/deg
    public static final double kAlignMaxSpeedMps = 1.2;
    public static final double kAlignMaxAngularRadPerSec = 1.5;
    // 方向正負號：實機若反向移動，改成 -1 TODO 校準
    public static final double kForwardSign = 1.0;
    public static final double kStrafeSign = -1.0;
    public static final double kRotateSign = -1.0;
  }

  /** 民眾體驗模式（public-experience 分支）參數。 */
  public static final class Public {
    public static final int kPublicPort = 0; // 民眾 PS5
    public static final int kHostPort = 1; // 關主 PS5
    // 速度上限（robot-relative）：民眾更慢 TODO 校準
    public static final double kPublicMaxSpeedMps = 1.0;
    public static final double kHostMaxSpeedMps = 1.8;
    public static final double kPublicMaxAngularRadPerSec = 1.2;
    public static final double kHostMaxAngularRadPerSec = 2.0;
    // 民眾速度總管理：SmartDashboard "Public/SpeedScale" 一個 -1~1 總倍率
    // 統一調整民眾所有最高速度（手動/對準/旋轉）；負值視為 0（停），預設 1.0
    public static final double kPublicSpeedScaleDefault = 1.0;
    public static final double kPublicAlignMaxSpeedMps = 0.7;
    public static final double kHostAlignMaxSpeedMps = 1.0;
    // L2 對準旋轉上限：民眾比手動更慢 TODO 校準
    public static final double kPublicAlignMaxAngularRadPerSec = 0.8;
    public static final double kHostAlignMaxAngularRadPerSec = 1.2;
    // 電梯升到此階（含）以上，民眾速度上限乘上此比例（重心高降速，關主不受限）
    public static final int kHighElevatorLevelIndex = 3; // L3
    public static final double kHighElevatorSpeedScale = 0.5;
    // 推送出力限幅 TODO 校準
    public static final double kPushIntakeOutput = -0.40;
    public static final double kPushScoreOutput = 0.50;
    // 電梯階梯：stow → L1 → L2 → L3 → L4
    public static final double[] kLevelHeightsMeters = {
      Elevator.kStowHeight, Elevator.kL1Height, Elevator.kL2Height,
      Elevator.kL3Height, Elevator.kL4Height
    };
    // 放管器角度依電梯高度自動判定：高度(m) → 角度(度) 對照表，線性插值 TODO 校準
    public static final double[] kAngleTableHeightsMeters = {0.0, 0.25, 0.55, 0.95, 1.45};
    public static final double[] kAngleTableDeg = {10.0, 20.0, 35.0, 45.0, 55.0};

    public static double angleForHeight(double heightMeters) {
      double[] h = kAngleTableHeightsMeters;
      double[] a = kAngleTableDeg;
      if (heightMeters <= h[0]) {
        return a[0];
      }
      for (int i = 1; i < h.length; i++) {
        if (heightMeters <= h[i]) {
          double t = (heightMeters - h[i - 1]) / (h[i] - h[i - 1]);
          return a[i - 1] + t * (a[i] - a[i - 1]);
        }
      }
      return a[a.length - 1];
    }
  }
}
