using System;

namespace Arcanain.Robot
{
    /// <summary>Gaussian random numbers without any ROS or Unity types.</summary>
    public class GaussianNoise
    {
        private readonly Random random;

        public GaussianNoise()
        {
            random = new Random(Guid.NewGuid().GetHashCode());
        }

        public GaussianNoise(int seed)
        {
            random = new Random(seed);
        }

        public double Next(double sigma)
        {
            double radius = Math.Sqrt(-2.0 * Math.Log(1.0 - random.NextDouble()));
            return sigma * radius * Math.Cos(2.0 * Math.PI * random.NextDouble());
        }

        /// <returns>True with the given probability.</returns>
        public bool Chance(double probability)
        {
            return random.NextDouble() < probability;
        }
    }

    /// <summary>
    /// An error that wanders slowly around zero (first order Gauss-Markov),
    /// like an RTK position near buildings while the robot stands still.
    /// </summary>
    public class SlowError
    {
        private readonly GaussianNoise noise;
        private readonly double timeConstant;
        private double unit;

        /// <param name="timeConstant">Seconds until the error has mostly changed.</param>
        public SlowError(GaussianNoise noise, double timeConstant)
        {
            if (timeConstant <= 0.0)
                throw new ArgumentOutOfRangeException("timeConstant");

            this.noise = noise;
            this.timeConstant = timeConstant;
            unit = noise.Next(1.0);
        }

        /// <param name="sigma">Standard deviation over a long time.</param>
        /// <param name="period">Time since the last call [s].</param>
        public double Update(double sigma, double period)
        {
            double keep = Math.Exp(-period / timeConstant);
            unit = keep * unit + noise.Next(Math.Sqrt(1.0 - keep * keep));
            return sigma * unit;
        }
    }
}
