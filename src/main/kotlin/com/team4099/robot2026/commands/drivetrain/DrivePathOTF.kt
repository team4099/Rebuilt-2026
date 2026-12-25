package com.team4099.robot2026.commands.drivetrain

import bline.commands.FollowPathV2
import bline.following.DriveType
import bline.path.Path
import com.team4099.robot2026.RobotContainer
import com.team4099.robot2026.config.ControlBoard
import com.team4099.robot2026.config.constants.Constants
import com.team4099.robot2026.config.constants.DrivetrainConstants
import com.team4099.robot2026.subsystems.drivetrain.Drive
import com.team4099.robot2026.util.AllianceFlipUtil
import java.util.function.Supplier
import kotlin.math.abs
import org.team4099.lib.controller.PIDController
import org.team4099.lib.geometry.Pose2d
import org.team4099.lib.kinematics.ChassisVelocities
import org.team4099.lib.smoothDeadband
import org.wpilib.command2.Command
import org.wpilib.command2.Commands
import org.wpilib.math.kinematics.ChassisVelocities as WPILIBChassisVelocities

class DrivePathOTF(private val drivetrain: Drive, private val poseSupplier: Supplier<Pose2d>) {
  private val DRIVE_ESCAPE_THRESHOLD = 0.4
  private val TURN_ESCAPE_THRESHOLD = 0.4

  private val otfBuilder: FollowPathV2.Builder =
      FollowPathV2.Builder(
              DriveType.SWERVE,
              drivetrain,
              { drivetrain.pose.pose2d },
              { startingPose -> drivetrain.pose = Pose2d(startingPose) },
              { drivetrain.chassisVelocities.chassisVelocitiesWPILIB },
              { velocities: WPILIBChassisVelocities ->
                drivetrain.runVelocities(ChassisVelocities(velocities), flipIfRed = false)
              },
              PIDController(
                      DrivetrainConstants.PID.AUTO_POS_KP,
                      DrivetrainConstants.PID.AUTO_POS_KI,
                      DrivetrainConstants.PID.AUTO_POS_KD)
                  .wpiPidController,
              PIDController(
                      DrivetrainConstants.PID.AUTO_THETA_PID_KP,
                      DrivetrainConstants.PID.AUTO_THETA_PID_KI,
                      DrivetrainConstants.PID.AUTO_THETA_PID_KD)
                  .wpiPidController,
              PIDController(
                      DrivetrainConstants.PID.AUTO_CROSSTRACK_KP,
                      DrivetrainConstants.PID.AUTO_CROSSTRACK_KI,
                      DrivetrainConstants.PID.AUTO_CROSSTRACK_KD)
                  .wpiPidController)
          .withDefaultShouldFlip()

  fun follow(poses: List<Supplier<Pose2d>>, name: String): Command {
    return Commands.defer(
        {
          otfBuilder
              .build(
                  Path(
                      buildList(capacity = poses.size + 1) {
                        add(Path.Waypoint(AllianceFlipUtil.apply(poseSupplier.get()).pose2d))
                        addAll(poses.map { Path.Waypoint(it.get().pose2d) })
                      }))
              .until {
                abs(ControlBoard.forward.smoothDeadband(Constants.Joysticks.THROTTLE_DEADBAND)) >=
                    DRIVE_ESCAPE_THRESHOLD ||
                    abs(
                        ControlBoard.strafe.smoothDeadband(
                            Constants.Joysticks.THROTTLE_DEADBAND)) >= DRIVE_ESCAPE_THRESHOLD ||
                    abs(ControlBoard.turn.smoothDeadband(Constants.Joysticks.TURN_DEADBAND)) >=
                        TURN_ESCAPE_THRESHOLD
              }
              .beforeStarting({ RobotContainer.isAligning = true })
              .finallyDo { _: Boolean -> RobotContainer.isAligning = false }
              .withName(name)
        },
        setOf(drivetrain))
  }

  fun allianceZoneToNeutralInLeftTrench(): Command {
    return follow(
        DrivetrainConstants.OTF_PATHS.LEFT_TO_NEUTRAL_1,
        "DrivePathOTFAllianceZoneToNeutralInLeftTrench")
  }

  fun allianceZoneToNeutralInRightTrench(): Command {
    return follow(
        DrivetrainConstants.OTF_PATHS.RIGHT_TO_NEUTRAL_1,
        "DrivePathOTFAllianceZoneToNeutralInRightTrench")
  }

  fun neutralZoneToAllianceInLeftTrench(): Command {
    return follow(
        DrivetrainConstants.OTF_PATHS.LEFT_TO_ALLIANCE_1,
        "DrivePathOTFNeutralZoneToAllianceInLeftTrench")
  }

  fun neutralZoneToAllianceInRightTrench(): Command {
    return follow(
        DrivetrainConstants.OTF_PATHS.RIGHT_TO_ALLIANCE_1,
        "DrivePathOTFNeutralZoneToAllianceInRightTrench")
  }

  fun alignClimbTop(): Command {
    return follow(
        listOf(DrivetrainConstants.OTF_PATHS.CLIMB_TOP.first), "DrivePathOTFAlignClimbTop")
  }

  fun alignClimbBottom(): Command {
    return follow(
        listOf(DrivetrainConstants.OTF_PATHS.CLIMB_BOTTOM.first), "DrivePathOTFAlignClimbBottom")
  }
}
