package org.firstinspires.ftc.teamcode.mechanisms

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.ivy.Command
import com.qualcomm.hardware.limelightvision.Limelight3A
import dev.nextftc.hardware.RobotController
import dev.nextftc.hardware.actuators.NextMotor
import dev.nextftc.robot.Mechanism
import org.firstinspires.ftc.teamcode.core.RobotHardware
import org.firstinspires.ftc.teamcode.hiveTags.AprilTagConfig
import org.firstinspires.ftc.teamcode.hiveTags.AprilTagTargeting
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection
import org.firstinspires.ftc.teamcode.hiveTags.LimelightBridge
import kotlin.math.abs
import kotlin.math.sign

@Configurable
class Turret : Mechanism {
    companion object {
        @JvmField
        var limelightPipelineIndex = 0

        @JvmField
        var bearingKp = 0.015

        @JvmField
        var bearingDeadbandDeg = 1.5

        @JvmField
        var minTurnPower = 0.08

        @JvmField
        var maxTurnPower = 0.75

        @JvmField
        var targetAlliance = "BLUE" //BLUE | RED
    }

    val turretMotor = NextMotor(RobotHardware.M_TURRET.deviceName)
    private val limelight = RobotController.hardwareMap.get(
        Limelight3A::class.java,
        RobotHardware.L_LIMELIGHT.deviceName
    )
    private val hiveTagConfig = AprilTagConfig().apply {
        cameraMode = AprilTagConfig.MODE_LIMELIGHT
        tagNames = "{\"30\":\"R_HIVE\",\"31\":\"R_HIVE\",\"32\":\"R_HIVE\",\"33\":\"R_HIVE\",\"34\":\"R_HIVE\",\"35\":\"R_HIVE\",\"36\":\"R_HIVE\",\"37\":\"R_HIVE\",\"38\":\"B_HIVE\",\"39\":\"B_HIVE\",\"40\":\"B_HIVE\",\"41\":\"B_HIVE\",\"42\":\"B_HIVE\",\"43\":\"B_HIVE\",\"44\":\"B_HIVE\",\"45\":\"B_HIVE\"}"
    }

    var targetBearingDeg: Double? = null
        private set

    var targetTagId: Int? = null
        private set

    var visibleTagCount: Int = 0
        private set

    var limelightStatus: String = "Not started"
        private set

    init {
        turretMotor.direction = NextMotor.Direction.FORWARD
        turretMotor.zeroPowerBehavior = NextMotor.ZeroPowerBehavior.BRAKE
        limelight.setPollRateHz(100)
    }

    fun turnRight(): Command = Command.build()
        .setStart { turretMotor.throttle = -0.25 }
        .setEnd { turretMotor.throttle = 0.0 }
        .requiring(this)

    fun turnLeft(): Command = Command.build()
        .setStart { turretMotor.throttle = 0.25 }
        .setEnd { turretMotor.throttle = 0.0 }
        .requiring(this)

    fun autoTrackHiveTags(): Command = Command.build()
        .setStart {
            targetBearingDeg = null
            targetTagId = null
            visibleTagCount = 0
            limelight.start()
            limelightStatus = if (limelight.pipelineSwitch(limelightPipelineIndex)) {
                "Starting pipeline $limelightPipelineIndex"
            } else {
                "Pipeline switch to $limelightPipelineIndex failed"
            }
        }
        .setExecute {
            val target = findHiveTagTarget()
            targetBearingDeg = target?.ftcPose?.bearing
            targetTagId = (target as? AprilTagSingleDetection)?.id
            turretMotor.throttle = targetBearingDeg?.let(::turnPowerForBearing) ?: 0.0
        }
        .setEnd {
            targetBearingDeg = null
            targetTagId = null
            visibleTagCount = 0
            turretMotor.throttle = 0.0
            limelight.stop()
            limelightStatus = "Stopped"
        }
        .requiring(this)

    private fun findHiveTagTarget() = run {
        if (!limelight.isConnected) {
            visibleTagCount = 0
            limelightStatus = "Limelight disconnected"
            return@run null
        }

        val result = limelight.latestResult
        hiveTagConfig.alliance = targetAlliance.uppercase()
        val detections = LimelightBridge.toDetections(result, hiveTagConfig)
        visibleTagCount = detections.size
        val target = AprilTagTargeting.bestTarget(detections, hiveTagConfig)
        limelightStatus = if (target != null) {
            "Tracking HiveTag ID ${(target as? AprilTagSingleDetection)?.id ?: "?"}"
        } else if (detections.isEmpty()) {
            "No fiducial detections (valid=${result.isValid}, pipeline=${result.pipelineIndex})"
        } else {
            "No scorable HiveTag: ${AprilTagTargeting.noTargetReason(detections, hiveTagConfig)}"
        }
        target
    }

    private fun turnPowerForBearing(bearingDeg: Double): Double {
        if (abs(bearingDeg) <= bearingDeadbandDeg) return 0.0

        val requestedPower = (bearingDeg * bearingKp).coerceIn(-maxTurnPower, maxTurnPower)
        return if (abs(requestedPower) < minTurnPower) {
            sign(requestedPower) * minTurnPower
        } else {
            requestedPower
        }
    }
}
