package org.firstinspires.ftc.teamcode.auton.pathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.curves.bezier.BezierCurve;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
public static class PedroRedUp {
    public PathChain MainChain;

    public PedroRedUp(Follower follower) {
        MainChain = follower.pathBuilder()
                .addPath(
                        new BezierLine(
                                new Pose(56.079, 10.597),
                                new Pose(56.079, 10.597)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(180))
                .addPath(
                        new BezierLine(
                                new Pose(56.079, 10.597),
                                new Pose(9.593, 8.675)
                        )
                )
                .setTangentHeadingInterpolation()
                .addPath(
                        new BezierCurve(
                                new Pose(9.593, 8.675),
                                new Pose(22.331, 83.637),
                                new Pose(60.400, 129.947)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(270))
                .addPath(
                        new BezierCurve(
                                new Pose(60.400, 129.947),
                                new Pose(29.888, 97.547),
                                new Pose(5.295, 115.024)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(270), Math.toRadians(270))
                .addPath(
                        new BezierLine(
                                new Pose(55.858, 10.376),
                                new Pose(56.079, 10.597)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(90))
                .build();
    }
}