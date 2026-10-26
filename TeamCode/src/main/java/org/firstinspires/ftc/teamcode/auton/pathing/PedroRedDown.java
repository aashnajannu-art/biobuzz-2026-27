import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.curves.bezier.BezierCurve;

public static class PedroRedDown {
    public PathChain MainChain;

    public PedroRedDown(Follower follower) {
        MainChain = follower.pathBuilder()
                .addPath(
                        new BezierLine(
                                new Pose(58.944, 131.158),
                                new Pose(58.853, 130.893)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(270), Math.toRadians(270))
                .addPath(
                        new BezierCurve(
                                new Pose(58.853, 130.893),
                                new Pose(19.159, 80.715),
                                new Pose(11.407, 9.818)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(260), Math.toRadians(260))
                .addPath(
                        new BezierLine(
                                new Pose(11.407, 9.818),
                                new Pose(57.526, 16.971)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(260), Math.toRadians(90))
                .addPath(
                        new BezierLine(
                                new Pose(57.526, 16.971),
                                new Pose(57.296, 10.437)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(90))
                .addPath(
                        new BezierCurve(
                                new Pose(57.296, 10.437),
                                new Pose(11.351, 41.580),
                                new Pose(8.573, 93.645)
                        )
                )
                .setTangentHeadingInterpolation()
                .build();
    }
}
