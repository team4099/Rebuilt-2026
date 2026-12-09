package com.team4099.robot2026.config.constants

import com.ctre.phoenix6.CANBus

/** Shared Phoenix networks; devices on the same network reuse the same bus. */
object CANBuses {
  val defaultBus = CANBus()
  val canivore = CANBus(Constants.Universal.CANIVORE_NAME)
}
