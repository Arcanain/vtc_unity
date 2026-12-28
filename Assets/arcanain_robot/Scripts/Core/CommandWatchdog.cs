namespace Arcanain.Robot
{
    /// <summary>
    /// Replaces a stale velocity command with zero, like cmd_vel_timeout in
    /// odrive_ros2_control/python_programs/odrive_node_base.py.
    /// </summary>
    public class CommandWatchdog
    {
        private readonly double timeout;
        private double receivedAt;
        private double linear;
        private double angular;
        private bool hasCommand;

        /// <param name="timeout">Seconds. Zero or less disables the watchdog.</param>
        public CommandWatchdog(double timeout)
        {
            this.timeout = timeout;
        }

        public void Set(double linear, double angular, double now)
        {
            this.linear = linear;
            this.angular = angular;
            receivedAt = now;
            hasCommand = true;
        }

        /// <returns>False when stopped because no fresh command exists.</returns>
        public bool TryGet(double now, out double linear, out double angular)
        {
            bool fresh = hasCommand && (timeout <= 0.0 || now - receivedAt < timeout);
            linear = fresh ? this.linear : 0.0;
            angular = fresh ? this.angular : 0.0;
            return fresh;
        }
    }
}
