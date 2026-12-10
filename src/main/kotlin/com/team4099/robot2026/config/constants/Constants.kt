package com.team4099.robot2026.config.constants

import com.ctre.phoenix6.CANBus
import com.team4099.robot2026.util.ArgParser.argToBool
import com.team4099.robot2026.util.ArgParser.argToEnum
import org.team4099.lib.units.base.meters
import org.team4099.lib.units.base.pounds
import org.team4099.lib.units.base.seconds
import org.team4099.lib.units.derived.gramsMeterSquared
import org.team4099.lib.units.kilo
import org.team4099.lib.units.milli
import org.team4099.lib.units.perSecond

object Constants {
  object Universal {
    val gravity = 9.81.meters.perSecond.perSecond
    val SIM_MODE = Tuning.SimType.SIM
    const val REAL_FIELD = false

    const val CTRE_CONFIG_TIMEOUT = 0
    const val EPSILON = 1E-6

    val SLOW_STATUS_FRAME_TIME = 255.milli.seconds
    val LOG_FOLDER = "/media/sda1/logs/"

    val LOOP_PERIOD_TIME = 20.milli.seconds
    val POWER_DISTRIBUTION_HUB_ID = 1

    const val DISABLE_COLLISIONS = false

    val ROBOT_WEIGHT = 125.pounds
    val ROBOT_MOI = 6.3.kilo.gramsMeterSquared

    val whoami = argToEnum<WHOAMI>(System.getProperty("robot"))
  }

  object CANBuses {
    val SYSTEMCORE = CANBus()
    val CANIVORE = CANBus("FalconVore")
  }

  object MOTOR_CONSTANTS {
    // https://ctre.download/files/datasheet/Motor%20Performance%20Analysis%20Report.pdf
    const val KRAKENX60FOC_kT = 0.01981
  }

  enum class WHOAMI {
    COMPBOT,
    ALPHABOT,
    TESTBOT
  }

  object Tuning {
    val TUNING_MODE = argToBool(System.getProperty("tuning"))
    const val DEBUGING_MODE = false

    enum class SimType {
      SIM,
      REPLAY
    }
  }

  object Joysticks {
    const val DRIVER_PORT = 0
    const val SHOTGUN_PORT = 1
    const val TECHNICIAN_PORT = 2

    const val THROTTLE_DEADBAND = 0.05
    const val TURN_DEADBAND = 0.05
  }

  object Alert {
    val TABS = arrayOf("Pre-match", "In-match")
  }

  object Intake {
    const val INTAKE_PIVOT_MOTOR_ID = 41
    const val LEADER_ROLLERS_MOTOR_ID = 42
    const val FOLLOWER_ROLLERS_MOTOR_ID = 43
  }

  object Hopper {
    const val HOPPER_MOTOR_ID = 50
  }

  object Shooter {
    const val LEADER_MOTOR_ID = 51
    const val FOLLOWER_MOTOR_ID = 52
  }

  object Feeder {
    const val FEEDER_MOTOR_ID = 56
  }

  object Climb {
    const val CLIMB_MOTOR_ID = 61
  }

  object LEDS {
    const val CANDLE_ID = 1
  }

  object ClusterScore {
    val COMPACTNESS_WEIGHT = 1.0
    val DISTANCE_WEIGHT = 1.0
    val MIN_SCORE_CLUSTER_SIZE = 1.0
  }
}
