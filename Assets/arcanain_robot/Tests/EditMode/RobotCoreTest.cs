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

    [TestCase(0.0, 0.0, true)]
    [TestCase(0.14, 0.13, false)]
    [TestCase(0.14, 0.14, true)]  // boundary
    [TestCase(-1.0, 0.0, true)]   // no negative delay
    public void CommandsWaitForTheDelay(double seconds, double age, bool expected)
    {
        CommandDelay delay = new CommandDelay(seconds);
        delay.Add(0.3, 0.1, 0.0);
        double linear, angular;
        Assert.AreEqual(expected, delay.TryTake(age, out linear, out angular));
        Assert.AreEqual(expected ? 0.3 : 0.0, linear);
        Assert.AreEqual(expected ? 0.1 : 0.0, angular);
        if (expected)
            Assert.IsFalse(delay.TryTake(age, out linear, out angular)); // handed over once
    }

    [Test]
    public void DelayKeepsTheOrderAndSkipsToTheLatestDueCommand()
    {
        CommandDelay delay = new CommandDelay(0.1);
        delay.Add(1.0, 0.0, 0.0);
        delay.Add(2.0, 0.0, 0.05);
        delay.Add(3.0, 0.0, 0.2);
        double linear, angular;
        Assert.IsTrue(delay.TryTake(0.16, out linear, out angular));
        Assert.AreEqual(2.0, linear);
        Assert.IsTrue(delay.TryTake(0.31, out linear, out angular));
        Assert.AreEqual(3.0, linear);
    }

    [TestCase(0.0)]
    [TestCase(0.02)]
    public void GaussianNoiseHasTheGivenSigma(double sigma)
    {
        GaussianNoise noise = new GaussianNoise(1);
        double sum = 0.0, squares = 0.0;
        const int COUNT = 20000;
        for (int i = 0; i < COUNT; i++)
        {
            double value = noise.Next(sigma);
            sum += value;
            squares += value * value;
        }
        Assert.AreEqual(0.0, sum / COUNT, 0.03 * sigma);
        Assert.AreEqual(sigma, Math.Sqrt(squares / COUNT), 0.03 * sigma);
    }

    [TestCase(0.0, 0)]
    [TestCase(1.0, 1000)]
    public void ChanceAtItsLimits(double probability, int expected)
    {
        GaussianNoise noise = new GaussianNoise(1);
        int count = 0;
        for (int i = 0; i < 1000; i++)
            count += noise.Chance(probability) ? 1 : 0;
        Assert.AreEqual(expected, count);
    }

    [Test]
    public void SlowErrorWandersSlowlyWithTheGivenSigma()
    {
        SlowError error = new SlowError(new GaussianNoise(1), 60.0);
        double squares = 0.0, steps = 0.0, last = error.Update(0.04, 0.2);
        const int COUNT = 1000000;
        for (int i = 0; i < COUNT; i++)
        {
            double value = error.Update(0.04, 0.2);
            squares += value * value;
            steps += (value - last) * (value - last);
            last = value;
        }
        Assert.AreEqual(0.04, Math.Sqrt(squares / COUNT), 0.004);
        // sigma * sqrt(2 * period / time constant)
        Assert.AreEqual(0.04 * Math.Sqrt(2.0 * 0.2 / 60.0), Math.Sqrt(steps / COUNT), 1e-4);
    }

    [TestCase(0.0)]
    [TestCase(-1.0)]
    public void SlowErrorNeedsATimeConstant(double value)
    {
        Assert.Throws<ArgumentOutOfRangeException>(() => new SlowError(new GaussianNoise(1), value));
    }

    [Test]
    public void TurnErrorChangesOnlyTheTurn()
    {
        WheelOdometry odometry = new WheelOdometry(DIAMETER, TREAD, 5);
        odometry.Update(0.0, 0.0, 0.0);
        odometry.Update(-0.1, 0.1, PERIOD, 0.01);
        double turn = 0.2 * DIAMETER / 2.0 / TREAD;
        Assert.AreEqual(1.01 * turn, odometry.Yaw, TOLERANCE);
        Assert.AreEqual(1.01 * turn / PERIOD, odometry.Angular, TOLERANCE);

        odometry = new WheelOdometry(DIAMETER, TREAD, 5);
        odometry.Update(0.5, 0.5, 0.0, 0.01);
        Assert.AreEqual(0.0, odometry.Yaw, TOLERANCE);
        Assert.AreEqual(0.5 * DIAMETER / 2.0, odometry.X, TOLERANCE);
    }

    [TestCase(0.0, 1.0, 2.0, 1.0, 2.0)]        // +z north, +x east
    [TestCase(90.0, 1.0, 2.0, 2.0, -1.0)]      // +z east, +x south
    [TestCase(180.0, 1.0, 2.0, -1.0, -2.0)]    // +z south, +x west
    [TestCase(270.0, 1.0, 2.0, -2.0, 1.0)]     // +z west, +x north
    [TestCase(360.0, 1.0, 2.0, 1.0, 2.0)]      // boundary: full circle
    [TestCase(181.54, 0.0, 0.0, 0.0, 0.0)]     // boundary: the origin
    public void SceneAxesTurnWithTheBearing(
        double bearing, double right, double forward, double east, double north)
    {
        double actualEast, actualNorth;
        new LocalTangentPlane(36.0, 140.0, bearing)
            .ToEastNorth(right, forward, out actualEast, out actualNorth);
        Assert.AreEqual(east, actualEast, TOLERANCE);
        Assert.AreEqual(north, actualNorth, TOLERANCE);
    }

    // Expected values: east and north put through ECEF on the WGS84 ellipsoid.
    [TestCase(0.0, 0.0, 36.000000000, 140.000000000)]        // boundary: the origin
    [TestCase(0.0, 100.0, 36.000901234, 140.000000000)]
    [TestCase(100.0, 0.0, 35.999999995, 140.001109094)]
    [TestCase(0.0, -100.0, 35.999098766, 140.000000000)]
    [TestCase(-100.0, 0.0, 35.999999995, 139.998890906)]
    public void LatitudeAndLongitude(double east, double north, double latitude, double longitude)
    {
        const double ONE_CENTIMETER = 1e-7;  // [deg]
        double actualLatitude, actualLongitude;
        new LocalTangentPlane(36.0, 140.0, 0.0)
            .ToLatitudeLongitude(east, north, out actualLatitude, out actualLongitude);
        Assert.AreEqual(latitude, actualLatitude, ONE_CENTIMETER);
        Assert.AreEqual(longitude, actualLongitude, ONE_CENTIMETER);
    }

    [TestCase(90.0)]
    [TestCase(-90.0)]
    [TestCase(double.NaN)]
    public void OriginNearThePolesIsRejected(double latitude)
    {
        Assert.Throws<ArgumentOutOfRangeException>(
            () => new LocalTangentPlane(latitude, 140.0, 0.0));
    }
}
