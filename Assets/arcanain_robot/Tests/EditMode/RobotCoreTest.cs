using System;
using Arcanain.Robot;
using NUnit.Framework;

public class RobotCoreTest
{
    private const double RADIUS = 0.1062;
    private const double DIAMETER = 0.215;
    private const double TREAD = 0.42;
    private const double PERIOD = 0.05;
    private const double TOLERANCE = 1e-6;

    [TestCase(0.0, 0.0, 0.0, 0.0)]                      // boundary: stop
    [TestCase(1.062, 0.0, 10.0, 10.0)]                  // straight
    [TestCase(-1.062, 0.0, -10.0, -10.0)]               // backwards
    [TestCase(0.0, 1.0, -0.21 / RADIUS, 0.21 / RADIUS)] // turn left on the spot
    [TestCase(0.0, -1.0, 0.21 / RADIUS, -0.21 / RADIUS)]
    [TestCase(0.21, 1.0, 0.0, 0.42 / RADIUS)]           // pivot around the left wheel
    public void WheelSpeeds(double linear, double angular, double left, double right)
    {
        double actualLeft, actualRight;
        DiffDriveKinematics.ToWheelSpeeds(
            linear, angular, RADIUS, TREAD, out actualLeft, out actualRight);
        Assert.AreEqual(left, actualLeft, TOLERANCE);
        Assert.AreEqual(right, actualRight, TOLERANCE);
    }

    [TestCase(0.0)]
    [TestCase(-0.1)]
    public void InvalidDimensionsAreRejected(double value)
    {
        double left, right;
        Assert.Throws<ArgumentOutOfRangeException>(
            () => DiffDriveKinematics.ToWheelSpeeds(1.0, 0.0, value, TREAD, out left, out right));
        Assert.Throws<ArgumentOutOfRangeException>(() => new WheelOdometry(value, TREAD, 5));
        Assert.Throws<ArgumentOutOfRangeException>(() => new WheelOdometry(DIAMETER, value, 5));
    }

    [TestCase(0.5, 0.49, true)]
    [TestCase(0.5, 0.5, false)]  // boundary
    [TestCase(0.5, 10.0, false)]
    [TestCase(0.0, 10.0, true)]  // zero disables the timeout
    public void WatchdogStopsStaleCommands(double timeout, double age, bool expected)
    {
        CommandWatchdog watchdog = new CommandWatchdog(timeout);
        watchdog.Set(0.3, 0.1, 100.0);
        double linear, angular;
        Assert.AreEqual(expected, watchdog.TryGet(100.0 + age, out linear, out angular));
        Assert.AreEqual(expected ? 0.3 : 0.0, linear);
        Assert.AreEqual(expected ? 0.1 : 0.0, angular);
    }

    [Test]
    public void WatchdogStartsStopped()
    {
        double linear, angular;
        Assert.IsFalse(new CommandWatchdog(0.0).TryGet(0.0, out linear, out angular));
        Assert.AreEqual(0.0, linear);
    }

    [TestCase(1.0, 0.0, 2.0)]    // P 1.0 + I 10 * 1 * 0.1
    [TestCase(-1.0, 0.0, -2.0)]
    [TestCase(1.0, 1.0, 0.0)]    // boundary: already at the target
    [TestCase(100.0, 0.0, 12.0)] // limited
    public void WheelTorque(double target, double speed, double expected)
    {
        WheelSpeedController controller = new WheelSpeedController(1.0, 10.0, 12.0);
        Assert.AreEqual(expected, controller.Update(target, speed, 0.1), TOLERANCE);
    }

    [Test]
    public void WheelTorqueRecoversAfterBeingBlocked()
    {
        WheelSpeedController controller = new WheelSpeedController(1.0, 10.0, 12.0);
        for (int i = 0; i < 1000; i++)
            controller.Update(5.0, 0.0, 0.02);
        // Without the limit the integral would be 1000 N m by now.
        Assert.AreEqual(12.0 - 10.0 * 5.0 * 0.02 - 5.0, controller.Update(0.0, 5.0, 0.02), TOLERANCE);
    }

    [Test]
    public void OdometryDrivesStraight()
    {
        WheelOdometry odometry = new WheelOdometry(DIAMETER, TREAD, 5);
        for (int i = 0; i < 20; i++)
            odometry.Update(0.5, 0.5, i * PERIOD);
        Assert.AreEqual(20 * 0.5 * DIAMETER / 2.0, odometry.X, TOLERANCE);
        Assert.AreEqual(0.0, odometry.Y, TOLERANCE);
        Assert.AreEqual(0.0, odometry.Yaw, TOLERANCE);
        Assert.AreEqual(0.5 * DIAMETER / 2.0 / PERIOD, odometry.Linear, TOLERANCE);
    }

    [TestCase(1.0, Math.PI / 2.0)]
    [TestCase(-1.0, 3.0 * Math.PI / 2.0)] // wrapped to [0, 2 pi) like the real node
    public void OdometryTurnsOnTheSpot(double direction, double expectedYaw)
    {
        WheelOdometry odometry = new WheelOdometry(DIAMETER, TREAD, 5);
        double angle = direction * Math.PI / 2.0 * (TREAD / 2.0) / (DIAMETER / 2.0) / 100.0;
        for (int i = 0; i < 100; i++)
            odometry.Update(-angle, angle, i * PERIOD);
        Assert.AreEqual(expectedYaw, odometry.Yaw, TOLERANCE);
        Assert.AreEqual(0.0, odometry.X, TOLERANCE);
    }

    [Test]
    public void OdometryVelocityReturnsToZero()
    {
        WheelOdometry odometry = new WheelOdometry(DIAMETER, TREAD, 5);
        odometry.Update(0.5, 0.5, 0.0);
        Assert.AreEqual(0.0, odometry.Linear); // one sample has no duration
        for (int i = 1; i <= 10; i++)
            odometry.Update(0.0, 0.0, i * PERIOD);
        Assert.AreEqual(0.0, odometry.Linear, TOLERANCE);
    }
}
