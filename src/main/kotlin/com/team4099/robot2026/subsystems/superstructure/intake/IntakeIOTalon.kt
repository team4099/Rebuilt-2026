package com.team4099.robot2026.subsystems.superstructure.intake

import com.ctre.phoenix6.BaseStatusSignal
import com.ctre.phoenix6.StatusSignal
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.MotionMagicVoltage
import com.ctre.phoenix6.controls.VoltageOut
import com.ctre.phoenix6.hardware.TalonFX
import com.ctre.phoenix6.signals.GravityTypeValue
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.NeutralModeValue
import com.team4099.lib.math.clamp
import com.team4099.robot2026.config.constants.CANBuses
import com.team4099.robot2026.config.constants.Constants
import com.team4099.robot2026.config.constants.IntakeConstants
import org.team4099.lib.units.base.Current
import org.team4099.lib.units.base.amps
import org.team4099.lib.units.base.celsius
import org.team4099.lib.units.base.inAmperes
import org.team4099.lib.units.derived.AccelerationFeedforward
import org.team4099.lib.units.derived.Angle
import org.team4099.lib.units.derived.DerivativeGain
import org.team4099.lib.units.derived.ElectricalPotential
import org.team4099.lib.units.derived.IntegralGain
import org.team4099.lib.units.derived.ProportionalGain
import org.team4099.lib.units.derived.Radian
import org.team4099.lib.units.derived.StaticFeedforward
import org.team4099.lib.units.derived.VelocityFeedforward
import org.team4099.lib.units.derived.Volt
import org.team4099.lib.units.derived.degrees
import org.team4099.lib.units.derived.inDegrees
import org.team4099.lib.units.derived.inRotations
import org.team4099.lib.units.derived.inVolts
import org.team4099.lib.units.derived.inVoltsPerRadian
import org.team4099.lib.units.derived.inVoltsPerRadianPerSecond
import org.team4099.lib.units.derived.inVoltsPerRadianSeconds
import org.team4099.lib.units.derived.inVoltsPerRadiansPerSecond
import org.team4099.lib.units.derived.inVoltsPerRadiansPerSecondPerSecond
import org.team4099.lib.units.derived.rotations
import org.team4099.lib.units.derived.volts
import org.team4099.lib.units.inRotationsPerSecond
import org.team4099.lib.units.inRotationsPerSecondPerSecond
import org.team4099.lib.units.inRotationsPerSecondPerSecondPerSecond
import org.team4099.lib.units.perSecond
import org.wpilib.units.measure.Angle as WPILibAngle
import org.wpilib.units.measure.AngularAcceleration as WPILibAngularAcceleration
import org.wpilib.units.measure.AngularVelocity as WPILibAngularVelocity
import org.wpilib.units.measure.Current as WPILibCurrent
import org.wpilib.units.measure.Temperature as WPILibTemperature
import org.wpilib.units.measure.Voltage as WPILibVoltage

object IntakeIOTalon : IntakeIO {
  private val intakeTalon: TalonFX =
      TalonFX(Constants.Intake.INTAKE_PIVOT_MOTOR_ID, CANBuses.defaultBus)
  private val intakeConfiguration: TalonFXConfiguration = TalonFXConfiguration()
  private val voltageControl = VoltageOut(-1337.volts.inVolts).withEnableFOC(true)
  private val motionMagicVoltage = MotionMagicVoltage(-1337.degrees.inDegrees)

  private var temperatureSignal: StatusSignal<WPILibTemperature>
  private var voltageSignal: StatusSignal<WPILibVoltage>
  private var velocitySignal: StatusSignal<WPILibAngularVelocity>
  private var acelSignal: StatusSignal<WPILibAngularAcceleration>
  private var statorCurrentSignal: StatusSignal<WPILibCurrent>
  private var supplyCurrentSignal: StatusSignal<WPILibCurrent>
  private var positionSignal: StatusSignal<WPILibAngle>

  init {
    intakeTalon.clearStickyFaults()

    intakeConfiguration.CurrentLimits.StatorCurrentLimitEnable = true
    intakeConfiguration.CurrentLimits.StatorCurrentLimit =
        IntakeConstants.STATOR_CURRENT_LIMIT.inAmperes
    intakeConfiguration.CurrentLimits.SupplyCurrentLimitEnable = true
    intakeConfiguration.CurrentLimits.SupplyCurrentLimit =
        IntakeConstants.TELEOP_SUPPLY_CURRENT_LIMIT.inAmperes
    intakeConfiguration.Slot0.GravityType = GravityTypeValue.Arm_Cosine
    intakeConfiguration.MotionMagic.MotionMagicCruiseVelocity =
        IntakeConstants.MAX_VELOCITY.inRotationsPerSecond
    intakeConfiguration.MotionMagic.MotionMagicAcceleration =
        IntakeConstants.MAX_ACCELERATION.inRotationsPerSecondPerSecond
    intakeConfiguration.MotionMagic.MotionMagicJerk =
        IntakeConstants.MAX_JERK.inRotationsPerSecondPerSecondPerSecond

    intakeConfiguration.MotorOutput.NeutralMode = NeutralModeValue.Brake
    intakeConfiguration.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive
    intakeConfiguration.Feedback.SensorToMechanismRatio = 1.0 / IntakeConstants.GEAR_RATIO
    intakeTalon.configurator.apply(intakeConfiguration)

    temperatureSignal = intakeTalon.deviceTemp
    voltageSignal = intakeTalon.motorVoltage
    velocitySignal = intakeTalon.velocity
    statorCurrentSignal = intakeTalon.statorCurrent
    supplyCurrentSignal = intakeTalon.supplyCurrent
    acelSignal = intakeTalon.acceleration
    positionSignal = intakeTalon.position
  }

  override fun setBrakeMode(brake: Boolean) {
    intakeTalon.configNeutralMode(if (brake) NeutralModeValue.Brake else NeutralModeValue.Coast)
  }

  override fun setVoltage(voltage: ElectricalPotential) {
    val clampedVoltage =
        clamp(voltage, -IntakeConstants.VOLTAGE_COMPENSATION, IntakeConstants.VOLTAGE_COMPENSATION)
    intakeTalon.setControl(voltageControl.withOutput(clampedVoltage.inVolts))
  }

  override fun setPosition(position: Angle) {
    intakeTalon.setControl(motionMagicVoltage.withPosition(position.inRotations).withSlot(0))
  }

  private fun updateSignals() {
    BaseStatusSignal.refreshAll(
        statorCurrentSignal,
        supplyCurrentSignal,
        temperatureSignal,
        voltageSignal,
        velocitySignal,
        positionSignal,
        acelSignal)
  }

  override fun configPID(
      kP: ProportionalGain<Radian, Volt>,
      kI: IntegralGain<Radian, Volt>,
      kD: DerivativeGain<Radian, Volt>,
  ) {
    intakeConfiguration.Slot0.kP = kP.inVoltsPerRadian
    intakeConfiguration.Slot0.kI = kI.inVoltsPerRadianSeconds
    intakeConfiguration.Slot0.kD = kD.inVoltsPerRadianPerSecond

    intakeTalon.configurator.apply(intakeConfiguration)
  }

  override fun configFF(
      kG: ElectricalPotential,
      kS: StaticFeedforward<Volt>,
      kV: VelocityFeedforward<Radian, Volt>,
      kA: AccelerationFeedforward<Radian, Volt>
  ) {
    intakeConfiguration.Slot0.kG = kG.inVolts
    intakeConfiguration.Slot0.kS = kS.inVolts
    intakeConfiguration.Slot0.kA = kA.inVoltsPerRadiansPerSecondPerSecond
    intakeConfiguration.Slot0.kV = kV.inVoltsPerRadiansPerSecond

    intakeTalon.configurator.apply(intakeConfiguration)
  }

  override fun updateInputs(inputs: IntakeIO.IntakeIOInputs) {
    updateSignals()
    inputs.velocity = intakeTalon.velocity.valueAsDouble.rotations.perSecond
    inputs.intakeAppliedVoltage = voltageSignal.valueAsDouble.volts
    inputs.intakeStatorCurrent = statorCurrentSignal.valueAsDouble.amps
    inputs.intakeSupplyCurrent = supplyCurrentSignal.valueAsDouble.amps
    inputs.intakeTemperature = temperatureSignal.valueAsDouble.celsius
    inputs.position = positionSignal.valueAsDouble.rotations
  }

  override fun zeroPivot(zeroPosition: Angle) {
    intakeTalon.setPosition(zeroPosition.inRotations)
  }

  override fun setSupplyCurrentLimit(current: Current) {
    intakeConfiguration.CurrentLimits.SupplyCurrentLimit = current.inAmperes
    intakeTalon.configurator.apply(intakeConfiguration)
  }
}
