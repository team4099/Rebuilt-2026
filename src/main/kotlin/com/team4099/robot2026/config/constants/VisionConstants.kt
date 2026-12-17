package com.team4099.robot2026.config.constants

import org.photonvision.PhotonCamera
import org.team4099.lib.geometry.Rotation3d
import org.team4099.lib.geometry.Transform3d
import org.team4099.lib.geometry.Translation3d
import org.team4099.lib.units.base.inches
import org.team4099.lib.units.base.meters
import org.team4099.lib.units.derived.degrees
import org.team4099.lib.units.inDegreesPerSecond
import org.team4099.lib.units.perSecond
import org.wpilib.math.linalg.Matrix
import org.wpilib.math.linalg.VecBuilder
import org.wpilib.math.numbers.N1
import org.wpilib.math.numbers.N3
import org.wpilib.units.Units.DegreesPerSecond
import yall.PoseEstimationMode
import yall.VisionCamera
import yall.VisionCameraConfig
import yall.cameras.PhotonVisionWrapper
import yall.filter.VisionPoseFilter
import yall.sim.CameraModel
import yall.telemetry.TelemetryVerbosity
import yall.telemetry.VisionTelemetryConfig

object VisionConstants {
  /** Helpful to turn to `false` when running on a low-spec machine */
  const val STREAM_VISION_SIMULATIONS = false

  val CONTROLLER_RUMBLE_DIST = 2.25.meters

  val BLUE_TARGET_TAGS = arrayOf<Int>()
  val RED_TARGET_TAGS = arrayOf<Int>()

  val AMBIGUITY_THESHOLD = .4
  val CONFIDENCE_THRESHOLD = 0.75
  val TAG_TRUST_THRESHOLD = 0.85
  val VERBOSITY_LEVEL = TelemetryVerbosity.MID

  val POSE_ACCEPTANCE_MAX_ANGULAR_SPEED = 225.degrees.perSecond

  // x, y, θ ([m], [m], [rad])
  val singleTagStdDevs: Matrix<N3?, N1?> = VecBuilder.fill(0.05, 0.05, 9_999.0)
  val multiTagStdDevs: Matrix<N3?, N1?> = VecBuilder.fill(0.01, 0.01, 0.1)
  val stdevDistanceDivisor: Double = 30.0 // note(nathan): taken from documentation

  val photonConfig =
      VisionCameraConfig()
          .withPoseEstimationMode(PoseEstimationMode.TAGS_ONLY)
          .withPoseFilter(
              VisionPoseFilter()
                  .withMaxAmbiguity(AMBIGUITY_THESHOLD)
                  .withStdDevs(singleTagStdDevs, multiTagStdDevs, stdevDistanceDivisor)
                  .withMaxYawRate(
                      DegreesPerSecond.of(POSE_ACCEPTANCE_MAX_ANGULAR_SPEED.inDegreesPerSecond)))
          .withField(FieldConstants.fieldLayout)
          .withTelemetry(VisionTelemetryConfig().withVerbosity(VERBOSITY_LEVEL))
          .withSimulatedVideoStreams(STREAM_VISION_SIMULATIONS)
          .withSimulatedWireframe(STREAM_VISION_SIMULATIONS)

  val CAMERAS: Array<VisionCamera>
    get() =
        when (Constants.Universal.whoami) {
          Constants.WHOAMI.COMPBOT,
          Constants.WHOAMI.ALPHABOT ->
              arrayOf(
                  PhotonVisionWrapper(
                      PhotonCamera("raven_1"),
                      photonConfig
                          .withCameraModel(CameraModel.THRIFTIEST_CAM)
                          .withRobotToCamera(
                              Transform3d(
                                      Translation3d(
                                          9.918309.inches, 10.498040.inches, 9.194894.inches),
                                      Rotation3d(0.degrees, -45.degrees, 30.degrees))
                                  .transform3d)),
                  PhotonVisionWrapper(
                      PhotonCamera("raven_2"),
                      photonConfig
                          .withCameraModel(CameraModel.THRIFTIEST_CAM)
                          .withRobotToCamera(
                              Transform3d(
                                      Translation3d(
                                          9.918309.inches, -10.498040.inches, 9.194894.inches),
                                      Rotation3d(0.degrees, -45.degrees, -30.degrees))
                                  .transform3d)),
                  PhotonVisionWrapper(
                      PhotonCamera("raven_3"),
                      photonConfig
                          .withCameraModel(CameraModel.ARDUCAM_OV9281)
                          .withRobotToCamera(
                              Transform3d(
                                      Translation3d(
                                          13.147531.inches, -3.75.inches, 14.507814.inches),
                                      Rotation3d(0.degrees, -40.degrees, 0.degrees))
                                  .transform3d)))
          Constants.WHOAMI.TESTBOT ->
              arrayOf(
                  //          PhotonVisionWrapper(
                  //            PhotonCamera("raven_1"),
                  //            photonConfig
                  //            .withCameraModel(CameraModel.ARDUCAM_OV9281)
                  //            .withRobotToCamera(
                  //              Transform3d(
                  //                Translation3d(10.3.inches, 11.255.inches, 8.397.inches),
                  //                Rotation3d(0.0.degrees, -20.degrees, -30.degrees)).transform3d
                  //            )
                  //          ),
                  PhotonVisionWrapper(
                      PhotonCamera("raven_2"),
                      photonConfig
                          .withCameraModel(CameraModel.ARDUCAM_OV9281)
                          .withRobotToCamera(
                              Transform3d(
                                      Translation3d(
                                          9.918309.inches, -10.498040.inches, 9.194894.inches),
                                      Rotation3d(0.degrees, -45.degrees, -30.degrees))
                                  .transform3d)))
        }

  enum class OBJECT_CLASS(val id: Int) {
    FUEL(0)
  }
}
