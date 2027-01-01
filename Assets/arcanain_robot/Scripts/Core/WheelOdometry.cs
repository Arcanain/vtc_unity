using System;
using System.Collections.Generic;

namespace Arcanain.Robot
{
    /// <summary>
    /// Dead reckoning with the same formulas as calcodom() in
    /// odrive_ros2_control/python_programs/odrive_odom_pub.py, so that the
    /// simulated /odrive_odom carries the same systematic errors.
    /// </summary>
    public class WheelOdometry
    {
        private struct Sample
        {
            public double Time;
            public double Distance;
            public double Turn;
        }

        private readonly double wheelRadius;
        private readonly double tread;
        private readonly int velocityWindow;
        private readonly Queue<Sample> samples = new Queue<Sample>();

        public double X { get; private set; }
        public double Y { get; private set; }
        public double Yaw { get; private set; }
        public double Linear { get; private set; }
        public double Angular { get; private set; }

        public WheelOdometry(double wheelDiameter, double tread, int velocityWindow)
        {
            if (wheelDiameter <= 0.0)
                throw new ArgumentOutOfRangeException("wheelDiameter");
            if (tread <= 0.0)
                throw new ArgumentOutOfRangeException("tread");

            wheelRadius = 0.5 * wheelDiameter;
            this.tread = tread;
            this.velocityWindow = Math.Max(1, velocityWindow);
        }

        /// <param name="leftAngle">Left wheel rotation since the last call [rad].</param>
        /// <param name="rightAngle">Right wheel rotation since the last call [rad].</param>
        /// <param name="now">Time of this sample [s].</param>
        /// <param name="turnError">Share by which the turn is overestimated, e.g. 0.007.</param>
        public void Update(double leftAngle, double rightAngle, double now, double turnError = 0.0)
        {
            double left = leftAngle * wheelRadius;
            double right = rightAngle * wheelRadius;
            double distance = 0.5 * (right + left);
            double turn = (right - left) / tread * (1.0 + turnError);

            // The real node adds the step along (yaw - turn). Kept on purpose.
            double heading = Yaw - turn;
            X += Math.Cos(heading) * distance;
            Y += Math.Sin(heading) * distance;
            Yaw = WrapToTwoPi(Yaw + turn);

            UpdateVelocity(distance, turn, now);
        }

        private void UpdateVelocity(double distance, double turn, double now)
        {
            samples.Enqueue(new Sample { Time = now, Distance = distance, Turn = turn });
            while (samples.Count > velocityWindow + 1)
                samples.Dequeue();

            Linear = 0.0;
            Angular = 0.0;
            double elapsed = now - samples.Peek().Time;
            if (elapsed <= 0.0)
                return;

            // The oldest sample only marks the start of the window.
            bool isFirst = true;
            foreach (Sample sample in samples)
            {
                if (!isFirst)
                {
                    Linear += sample.Distance / elapsed;
                    Angular += sample.Turn / elapsed;
                }
                isFirst = false;
            }
        }

        private static double WrapToTwoPi(double angle)
        {
            double wrapped = angle % (2.0 * Math.PI);
            return wrapped < 0.0 ? wrapped + 2.0 * Math.PI : wrapped;
        }
    }
}
