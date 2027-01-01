using System;
using System.Collections.Generic;

namespace Arcanain.Robot
{
    /// <summary>Hands over velocity commands a fixed time after they arrive.</summary>
    public class CommandDelay
    {
        private struct Command
        {
            public double Linear;
            public double Angular;
            public double ReleaseAt;
        }

        private readonly double delay;
        private readonly Queue<Command> commands = new Queue<Command>();

        /// <param name="delay">Seconds. Zero hands commands over at once.</param>
        public CommandDelay(double delay)
        {
            this.delay = Math.Max(0.0, delay);
        }

        public void Add(double linear, double angular, double now)
        {
            commands.Enqueue(new Command { Linear = linear, Angular = angular, ReleaseAt = now + delay });
        }

        /// <returns>False when no command has become due since the last call.</returns>
        public bool TryTake(double now, out double linear, out double angular)
        {
            linear = 0.0;
            angular = 0.0;
            bool isDue = false;
            while (commands.Count > 0 && commands.Peek().ReleaseAt <= now)
            {
                Command command = commands.Dequeue();
                linear = command.Linear;
                angular = command.Angular;
                isDue = true;
            }
            return isDue;
        }
    }
}
