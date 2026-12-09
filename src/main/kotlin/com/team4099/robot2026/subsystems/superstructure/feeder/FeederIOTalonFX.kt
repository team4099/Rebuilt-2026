package com.team4099.robot2026.subsystems.superstructure.feeder

import com.ctre.phoenix6.BaseStatusSignal
import com.ctre.phoenix6.StatusSignal
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage
import com.ctre.phoenix6.controls.VoltageOut
import com.ctre.phoenix6.hardware.TalonFX
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.NeutralModeValue
import com.team4099.robot2026.config.constants.CANBuses
import com.team4099.robot2026.config.constants.Constants
import com.team4099.robot2026.config.constants.FeederConstants
import org.team4099.lib.units.AngularVelocity
import org.team4099.lib.units.base.amps
import org.team4099.lib.units.base.celsius
import org.team4099.lib.units.base.inAmperes
import org.team4099.lib.units.ctreAngularMechanismSensor
import org.team4099.lib.units.derived.ElectricalPotential
import org.team4099.lib.units.derived.inVolts
import org.team4099.lib.units.derived.inVoltsPerRadians
import org.team4099.lib.units.derived.inVoltsPerRadiansPerSecond
import org.team4099.lib.units.derived.inVoltsPerRadiansPerSecondPerSecond
import org.team4099.lib.units.derived.rotations
import org.team4099.lib.units.derived.volts
import org.team4099.lib.units.inRotationsPerSecond
import org.team4099.lib.units.perMinute
import org.team4099.lib.units.perSecond
import org.wpilib.units.measure.Angle as WPILibAngle
import org.wpilib.units.measure.AngularAcceleration as WPILibAngularAcceleration
import org.wpilib.units.measure.AngularVelocity as WPILibAngularVelocity
import org.wpilib.units.measure.Current as WPILibCurrent
import org.wpilib.units.measure.Temperature as WPILibTemperature
import org.wpilib.units.measure.Voltage as WPILibVoltage

object FeederIOTalonFX : FeederIO {

  private val feederTalon: TalonFX = TalonFX(Constants.Feeder.FEEDER_MOTOR_ID, CANBuses.defaultBus)
  private val feederConfiguration: TalonFXConfiguration = TalonFXConfiguration()

  private val feederSensor =
      ctreAngularMechanismSensor(
          feederTalon, FeederConstants.GEAR_RATIO, FeederConstants.VOLTAGE_COMPENSATION)

  var feederAppliedVoltageStatusSignal: StatusSignal<WPILibVoltage>
  var feederStatorCurrentStatusSignal: StatusSignal<WPILibCurrent>
  var feederSupplyCurrentStatusSignal: StatusSignal<WPILibCurrent>
  var feederTempStatusSignal: StatusSignal<WPILibTemperature>
  var feederVelocityStatusSignal: StatusSignal<WPILibAngularVelocity>
  var feederAccelerationStatusSignal: StatusSignal<WPILibAngularAcceleration>
  var feederPositionStatusSignal: StatusSignal<WPILibAngle>

  val voltageControl: VoltageOut = VoltageOut(0.volts.inVolts).withEnableFOC(true)
  val velocityControl: MotionMagicVelocityVoltage =
      MotionMagicVelocityVoltage(0.rotations.perSecond.inRotationsPerSecond)

  init {
    feederTalon.clearStickyFaults()

    // configurations
    feederConfiguration.CurrentLimits.StatorCurrentLimit =
        FeederConstants.STATOR_CURRENT_LIMIT.inAmperes
    feederConfiguration.CurrentLimits.SupplyCurrentLimit =
        FeederConstants.SUPPLY_CURRENT_LIMIT.inAmperes
    feederConfiguration.CurrentLimits.StatorCurrentLimitEnable = true
    feederConfiguration.CurrentLimits.SupplyCurrentLimitEnable = true
    feederConfiguration.MotorOutput.NeutralMode = NeutralModeValue.Coast
    feederConfiguration.MotorOutput.Inverted = InvertedValue.Clockwise_Positive

    feederConfiguration.Slot0.kP = FeederConstants.PID.REAL_KP.inVoltsPerRadiansPerSecond
    feederConfiguration.Slot0.kI = FeederConstants.PID.REAL_KI.inVoltsPerRadians
    feederConfiguration.Slot0.kD = FeederConstants.PID.REAL_KD.inVoltsPerRadiansPerSecondPerSecond
    feederConfiguration.Slot0.kS = FeederConstants.PID.REAL_KS.inVolts
    feederConfiguration.Slot0.kV = FeederConstants.PID.REAL_KV.inVoltsPerRadiansPerSecond
    feederConfiguration.Slot0.kA = FeederConstants.PID.REAL_KA.inVoltsPerRadiansPerSecondPerSecond

    feederConfiguration.MotionMagic.MotionMagicCruiseVelocity = 1000.0
    feederConfiguration.MotionMagic.MotionMagicAcceleration = 1000.0

    feederTalon.configurator.apply(feederConfiguration)

    // sensor data
    feederAppliedVoltageStatusSignal = feederTalon.motorVoltage
    feederStatorCurrentStatusSignal = feederTalon.statorCurrent
    feederSupplyCurrentStatusSignal = feederTalon.supplyCurrent
    feederTempStatusSignal = feederTalon.deviceTemp
    feederVelocityStatusSignal = feederTalon.velocity
    feederAccelerationStatusSignal = feederTalon.acceleration
    feederPositionStatusSignal = feederTalon.position
  }

  private fun refreshStatusSignals() {
    BaseStatusSignal.refreshAll(
        feederPositionStatusSignal,
        feederAppliedVoltageStatusSignal,
        feederStatorCurrentStatusSignal,
        feederSupplyCurrentStatusSignal,
        feederTempStatusSignal,
        feederVelocityStatusSignal,
        feederAccelerationStatusSignal)
  }

  override fun updateInputs(inputs: FeederIO.FeederIOInputs) {
    refreshStatusSignals()

    inputs.feederAppliedVoltage = feederAppliedVoltageStatusSignal.valueAsDouble.volts
    inputs.feederStatorCurrent = feederStatorCurrentStatusSignal.valueAsDouble.amps
    inputs.feederSupplyCurrent = feederSupplyCurrentStatusSignal.valueAsDouble.amps
    inputs.feederTemp = feederTempStatusSignal.valueAsDouble.celsius
    inputs.feederVelocity = feederSensor.velocity
    inputs.feederAcceleration =
        (feederAccelerationStatusSignal.valueAsDouble / FeederConstants.GEAR_RATIO)
            .rotations
            .perMinute
            .perMinute
  }

  override fun setVoltage(voltage: ElectricalPotential) {
    feederTalon.setControl(voltageControl.withOutput(voltage.inVolts))
  }

  override fun setVelocity(velocity: AngularVelocity) {
    feederTalon.setControl(
        velocityControl
            .withVelocity(feederSensor.velocityToRawUnits(velocity))
            .withAcceleration(1000.0))
  }

  override fun setBrakeMode(brake: Boolean) {
    if (brake) {
      feederConfiguration.MotorOutput.NeutralMode = NeutralModeValue.Brake
    } else {
      feederConfiguration.MotorOutput.NeutralMode = NeutralModeValue.Coast
    }

    feederTalon.configurator.apply(feederConfiguration)
  }
}
