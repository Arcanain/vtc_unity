using System;

namespace Arcanain.Robot
{
    /// <summary>
    /// PI speed control of one wheel, like the velocity mode of the ODrive.
    /// The integral part lets the robot hold its position on a slope.
    /// </summary>
    public class WheelSpeedController
    {
        private readonly double proportionalGain;
        private readonly double integralGain;
        private readonly double maxTorque;
        private double integral;

        /// <param name="proportionalGain">[N m / (rad/s)]</param>
        /// <param name="integralGain">[N m / rad]</param>
        /// <param name="maxTorque">[N m]</param>
        public WheelSpeedController(double proportionalGain, double integralGain, double maxTorque)
        {
            this.proportionalGain = proportionalGain;
            this.integralGain = integralGain;
            this.maxTorque = Math.Abs(maxTorque);
        }

        /// <returns>Torque to apply to the wheel [N m].</returns>
        public double Update(double targetSpeed, double speed, double period)
        {
            double error = targetSpeed - speed;
            // Limiting the integral keeps a blocked wheel from winding up.
            integral = Limit(integral + integralGain * error * period);
            return Limit(proportionalGain * error + integral);
        }

        private double Limit(double torque)
        {
            return Math.Max(-maxTorque, Math.Min(maxTorque, torque));
        }
    }
}
