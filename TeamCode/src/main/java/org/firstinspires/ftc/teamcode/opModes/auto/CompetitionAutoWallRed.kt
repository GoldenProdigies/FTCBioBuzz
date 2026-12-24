package org.firstinspires.ftc.teamcode.opModes.auto


import com.pedropathing.api.Paths
import com.pedropathing.api.PoseFactory
import com.pedropathing.follower.Follower
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.Scheduler.schedule
import com.pedropathing.ivy.commands.Commands.waitMs
import com.pedropathing.ivy.commands.Commands.waitUntil
import com.pedropathing.ivy.groups.Groups.race
import com.pedropathing.ivy.groups.Groups.sequential
import com.pedropathing.ivy.pedro.PedroCommands.follow
import com.pedropathing.paths.Path
import dev.nextftc.robot.opmode.NextAutonomous
import dev.nextftc.robot.opmode.NextOpMode
import org.firstinspires.ftc.teamcode.RedneckRobot
import org.firstinspires.ftc.teamcode.pedro.Constants

@NextAutonomous("Competition Red Wall Auto", group = "Competition")
class CompetitionAutoWallRed(private val redneckRobot: RedneckRobot) : NextOpMode(redneckRobot) {
    private lateinit var follower: Follower

    private val poseFactory = PoseFactory.degrees().mirrorX(70.75)

    private val start = poseFactory.of(78.75, 131.75, 270.0)
    private val path1 = poseFactory.of(84.75, 114.75, 270.0)
    private val path2 = poseFactory.of(118.75, 107.75, 270.0)
    private val path3 = poseFactory.of(115.75, 39.75, 180.0)

    fun autoRountine(): Command = sequential(
        follow(follower, path1()),

        race(
            redneckRobot.shooter.shoot(),
            sequential(
                waitUntil { redneckRobot.shooter.isAtTarget },
                race(
                    redneckRobot.intake.intake(),
                    redneckRobot.kicker.intake(),
                    waitMs(1000.0)
                )
            )
        ),

        follow(follower, path2()),
        follow(follower, path3())
    )


    override fun disabledPeriodic() {
        Scheduler.reset()
        follower = Constants.create(hardwareMap)
        follower.setPose(start)
        follower.update()

    }

    override fun start() {
        schedule(autoRountine())
    }

    override fun periodic() {
        follower.update()
        Scheduler.execute()

        telemetry.addData("x", follower.pose().x())
        telemetry.addData("y", follower.pose().y())
        telemetry.addData("heading", follower.pose().heading())

        if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint())
            telemetry.addData("Path number", follower.pathIndex())
        }

        telemetry.update()
    }

    fun path1(): Path = Paths.line(start, path1).constant(path1)

    fun path2(): Path = Paths.line(path1, path2).constant(path2)
    fun path3(): Path = Paths.line(path2, path3).linear(path2, path3)
}