using System;

namespace Arcanain.Robot
{
    /// <summary>Body velocity to wheel speed, without any ROS or Unity types.</summary>
    public static class DiffDriveKinematics
    {
        /// <param name="linear">Forward speed [m/s].</param>
        /// <param name="angular">Yaw rate [rad/s], counterclockwise positive (ROS).</param>
        /// <param name="left">Left wheel speed [rad/s], forward positive.</param>
        /// <param name="right">Right wheel speed [rad/s], forward positive.</param>
        public static void ToWheelSpeeds(
            double linear, double angular, double wheelRadius, double tread,
            out double left, out double right)
        {
            if (wheelRadius <= 0.0)
                throw new ArgumentOutOfRangeException("wheelRadius");

            left = (linear - 0.5 * tread * angular) / wheelRadius;
            right = (linear + 0.5 * tread * angular) / wheelRadius;
        }
    }
}
