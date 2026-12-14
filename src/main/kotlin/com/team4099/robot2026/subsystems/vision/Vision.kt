package com.team4099.robot2026.subsystems.vision

import com.team4099.lib.hal.Clock
import com.team4099.lib.math.toPose3d
import com.team4099.lib.vision.TimestampedObjectVisionUpdate
import com.team4099.lib.vision.TimestampedTrigVisionUpdate
import com.team4099.robot2026.config.constants.FieldConstants
import com.team4099.robot2026.config.constants.VisionConstants
import java.util.function.Supplier
import kotlin.jvm.optionals.getOrElse
import org.team4099.lib.geometry.Pose2d
import org.team4099.lib.geometry.Pose3d
import org.team4099.lib.geometry.Rotation3d
import org.team4099.lib.geometry.Transform3d
import org.team4099.lib.geometry.Translation3d
import org.team4099.lib.kinematics.ChassisVelocities
import org.team4099.lib.units.base.meters
import org.team4099.lib.units.base.seconds
import org.team4099.lib.units.derived.degrees
import org.team4099.lib.units.derived.inRotation2ds
import org.team4099.lib.units.derived.radians
import org.team4099.lib.units.derived.sin
import org.team4099.lib.units.inRadiansPerSecond
import org.wpilib.command2.SubsystemBase
import org.wpilib.math.geometry.Pose2d as WPIPose2d
import org.wpilib.math.geometry.Pose3d as WPIPose3d
import org.wpilib.math.linalg.Matrix
import org.wpilib.math.numbers.N1
import org.wpilib.math.numbers.N3
import org.wpilib.units.Units.RadiansPerSecond
import yall.VisionCamera
import yall.VisionSystem
import yall.results.VisionTarget

class Vision(
    val poseMeasurementConsumer: (WPIPose2d, Double, Matrix<N3?, N1?>?) -> Unit,
    val drivetrainPoseSupplier: Supplier<Pose2d>,
    val drivetrainChassisSpeedsSupplier: Supplier<ChassisVelocities>,
    vararg cameras: VisionCamera
) : SubsystemBase() {
  val visionSystem: VisionSystem = VisionSystem(*cameras)

  var closestTag: VisionTarget? = null
  var lastVisionUpdate: TimestampedTrigVisionUpdate =
      TimestampedTrigVisionUpdate(0.seconds, 0, Transform3d())
  var lastObjectUpdate: MutableList<TimestampedObjectVisionUpdate> = mutableListOf()

  override fun periodic() {
    visionSystem.setRobotOrientation(
        drivetrainPoseSupplier.get().rotation.inRotation2ds,
        RadiansPerSecond.of(drivetrainChassisSpeedsSupplier.get().omega.inRadiansPerSecond))

    visionSystem.update()
    visionSystem.forEachEstimatedPose({ estimate ->
      poseMeasurementConsumer(estimate.pose2d(), estimate.timestampSeconds(), estimate.stdDevs())
    })

    val targets: List<VisionTarget> = visionSystem.cameras.map { it.targets }.flatten()

    closestTag =
        targets
            .filter { it.isAprilTag }
            .filter { it.ambiguity > VisionConstants.AMBIGUITY_THESHOLD }
            .sortedBy {
              FieldConstants.fieldLayout
                  .getTagPose(it.fiducialId)
                  .getOrElse { WPIPose3d() }
                  .translation
                  .toTranslation2d()
                  .getDistance(drivetrainPoseSupplier.get().translation.translation2d)
            }
            .firstOrNull()

    if (closestTag != null) {
      lastVisionUpdate =
          TimestampedTrigVisionUpdate(
              Clock.timestamp,
              closestTag!!.fiducialId,
              Transform3d(
                  FieldConstants.fieldLayout
                      .getTagPose(closestTag!!.fiducialId)
                      .getOrElse { WPIPose3d() }
                      .minus(Pose3d(drivetrainPoseSupplier.get()).pose3d)))
    }

    visionSystem.cameras.forEach {
      it.targets
          .asSequence()
          .filter { target -> target.isDetectedObject }
          .filter { target -> target.classId == VisionConstants.OBJECT_CLASS.FUEL.id }
          .filter { target -> target.confidence() > VisionConstants.CONFIDENCE_THRESHOLD }
          .map { target ->
            val rotation =
                Rotation3d(0.radians, -target.pitchDegrees.degrees, -target.yawDegrees.degrees)
            val cameraRotationToObject =
                Transform3d(it.robotToCamera)
                    .toPose3d()
                    .plus(Transform3d(Translation3d(), rotation))

            val xDistance = Transform3d(it.robotToCamera).z / cameraRotationToObject.rotation.y.sin

            val robotTObject =
                cameraRotationToObject.transformBy(
                    Transform3d(Translation3d(xDistance, 0.meters, 0.meters), Rotation3d()))

            lastObjectUpdate.add(
                TimestampedObjectVisionUpdate(
                    Clock.timestamp, VisionConstants.OBJECT_CLASS.FUEL, robotTObject.translation))
          }
    }
  }

  override fun simulationPeriodic() {
    visionSystem.updateSimulation(drivetrainPoseSupplier.get().pose2d)
  }
}
