package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.Elevator;
import frc.robot.Constants.Placer;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.PlacerSubsystem;

/** 簡單自動：升 L4 → 推送放置 → 降下收納 → 後退離開。全部有逾時，不會卡死。 */
public final class Autos {
  private Autos() {}

  public static Command scoreL4AndBack(
      DriveSubsystem drive, ElevatorSubsystem elevator, PlacerSubsystem placer) {
    return Commands.sequence(
        Commands.runOnce(
            () -> {
              elevator.setGoal(Elevator.kL4Height);
              placer.setGoalDeg(Placer.kScoreAngleDeg);
            },
            elevator,
            placer),
        Commands.waitUntil(() -> elevator.atGoal() && placer.pivotAtGoal()).withTimeout(3.0),
        Commands.runEnd(placer::score, placer::stopPush, placer).withTimeout(0.8),
        Commands.runOnce(
            () -> {
              elevator.setGoal(Elevator.kStowHeight);
              placer.setGoalDeg(Placer.kStowAngleDeg);
            },
            elevator,
            placer),
        Commands.waitUntil(elevator::atGoal).withTimeout(2.0),
        // robot-relative 後退（drive() 依目前 field/robot 模式；自動開始前請確認模式）
        Commands.runEnd(() -> drive.drive(-1.0, 0, 0), drive::stop, drive).withTimeout(1.5));
  }
}
