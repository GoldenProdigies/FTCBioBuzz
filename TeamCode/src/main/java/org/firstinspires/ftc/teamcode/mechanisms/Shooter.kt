package org.firstinspires.ftc.teamcode.mechanisms

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.ivy.Command
import dev.nextftc.control.feedback.PIDCoefficients
import dev.nextftc.control.feedback.PIDController
import dev.nextftc.control.feedforward.SimpleFFCoefficients
import dev.nextftc.control.feedforward.SimpleFeedforward
import dev.nextftc.hardware.actuators.NextMotor
import dev.nextftc.robot.Mechanism
import org.firstinspires.ftc.teamcode.core.RobotHardware
import kotlin.math.abs

/*
 * Tune from Panels > Configurables with the robot secured and the flywheel clear.
 * targetVelocity uses the same units as shooterMotor.encoderVelocity.magnitude.
 *
 * 1. Start with kI, kD, kS, and kA at 0. Choose a safe targetVelocity.
 * 2. Tune kV first with kP at 0. Increase kV until steady speed is near target;
 *    kV = 0.0008 gives 0.8 power at targetVelocity = 1000.
 * 3. Increase kP gradually to recover from speed drops. Reduce it if speed oscillates.
 * 4. Add kI only if speed consistently settles below target; use small changes and
 *    watch for overshoot. Keep kD at 0 initially because velocity noise can amplify it.
 * 5. Leave kS and kA at 0 unless testing shows they are needed.
 * 6. velocityTolerance only affects isAtTarget, not motor control. If output stays
 *    clamped at 1.0, reduce gains or target so the controller can respond smoothly.
 */
@Configurable
class Shooter : Mechanism {
    companion object {
        @JvmField
        var targetVelocity = 1060.0

        @JvmField
        var velocityTolerance = 20.0 //25.0

        @JvmField
        var kS = 0.0

        @JvmField
        var kV = 0.000359 // 0.000395

        @JvmField
        var kA = 0.0

        @JvmField
        var kP = 0.0166 // 0.0077

        @JvmField
        var kI = 0.0

        @JvmField
        var kD = 0.0
    }

    val shooterMotor = NextMotor(RobotHardware.M_SHOOTER.deviceName)
    private val velocityController = PIDController(PIDCoefficients(kP, kI, kD))
    private val velocityFeedforward = SimpleFeedforward(SimpleFFCoefficients(kS, kV, kA))

    val isRunning: Boolean
        get() = abs(shooterMotor.throttle) > 0.1

    val isAtTarget: Boolean
        get() = abs(shooterMotor.encoderVelocity.magnitude - targetVelocity) <= velocityTolerance

    init {
        shooterMotor.direction = NextMotor.Direction.REVERSE
        shooterMotor.zeroPowerBehavior = NextMotor.ZeroPowerBehavior.BRAKE
    }

    fun shoot(): Command = Command.build()
        .setStart { velocityController.reset() }
        .setExecute {
            velocityController.coefficients.kP = kP
            velocityController.coefficients.kI = kI
            velocityController.coefficients.kD = kD
            velocityFeedforward.coefficients.kS = kS
            velocityFeedforward.coefficients.kV = kV
            velocityFeedforward.coefficients.kA = kA

            val target = targetVelocity
            val measured = shooterMotor.encoderVelocity.magnitude
            val feedback = velocityController.calculate(error = target - measured)
            val feedforward = velocityFeedforward.calculate(velocity = target)
            shooterMotor.throttle = (feedforward + feedback).coerceIn(0.0, 1.0)
        }
        .setEnd { shooterMotor.throttle = 0.0 }
        .requiring(this)

    fun stop(): Command = instant { shooterMotor.throttle = 0.0 }
}
