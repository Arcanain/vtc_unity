using Arcanain.Robot;
using UnityEngine;

namespace RosSharp.RosBridgeClient
{
    /// <summary>
    /// Drives both wheels from geometry_msgs/Twist and stops when the command
    /// goes stale, like the ODrive node on the real robot.
    /// </summary>
    public class DiffDriveController : UnitySubscriber<MessageTypes.Geometry.Twist>
    {
        public HingeJoint LeftWheel;
        public HingeJoint RightWheel;

        [Tooltip("Rolling radius of the simulated wheel [m].")]
        public float WheelRadius = 0.1062f;
        [Tooltip("Distance between the wheel centers [m].")]
        public float Tread = 0.42f;
        [Tooltip("Extra time until a command acts [s]. Added to the lag of the simulated motors.")]
        public float CommandDelaySeconds = 0.0f;
        [Tooltip("Stop after this long without a command [s]. 0 disables it.")]
        public float CommandTimeout = 0.5f;
        [Tooltip("Largest torque per wheel [N m]. Provisional.")]
        public float MaxTorque = 12.0f;
        [Tooltip("Wheel speed P gain [N m / (rad/s)]. Provisional.")]
        public float ProportionalGain = 1.0f;
        [Tooltip("Wheel speed I gain [N m / rad]. Provisional.")]
        public float IntegralGain = 10.0f;

        // Unity caps rotation at 7 rad/s by default, only 0.74 m/s for this wheel.
        private const float MAX_WHEEL_SPEED = 50.0f;
        // The defaults (6 and 1) let the wheel joints give way on slopes.
        private const int SOLVER_ITERATIONS = 20;

        private readonly object commandLock = new object();
        private CommandDelay delay;
        private CommandWatchdog watchdog;
        private WheelSpeedController leftController;
        private WheelSpeedController rightController;
        private Rigidbody body;
        private Rigidbody leftBody;
        private Rigidbody rightBody;
        private double receivedLinear;
        private double receivedAngular;
        private bool isMessageReceived;

        protected override void Start()
        {
            delay = new CommandDelay(CommandDelaySeconds);
            watchdog = new CommandWatchdog(CommandTimeout);
            leftController = new WheelSpeedController(ProportionalGain, IntegralGain, MaxTorque);
            rightController = new WheelSpeedController(ProportionalGain, IntegralGain, MaxTorque);

            body = GetComponent<Rigidbody>();
            leftBody = LeftWheel.GetComponent<Rigidbody>();
            rightBody = RightWheel.GetComponent<Rigidbody>();
            ConfigureBody(body);
            ConfigureBody(leftBody);
            ConfigureBody(rightBody);
            base.Start();
        }

        private static void ConfigureBody(Rigidbody body)
        {
            body.maxAngularVelocity = MAX_WHEEL_SPEED;
            body.solverIterations = SOLVER_ITERATIONS;
            body.solverVelocityIterations = SOLVER_ITERATIONS;
        }

        // Runs on the websocket thread.
        protected override void ReceiveMessage(MessageTypes.Geometry.Twist message)
        {
            lock (commandLock)
            {
                receivedLinear = message.linear.x;
                receivedAngular = message.angular.z;
                isMessageReceived = true;
            }
        }

        private void FixedUpdate()
        {
            lock (commandLock)
            {
                if (isMessageReceived)
                    delay.Add(receivedLinear, receivedAngular, Time.fixedTimeAsDouble);
                isMessageReceived = false;
            }

            double linear, angular, left, right;
            if (delay.TryTake(Time.fixedTimeAsDouble, out linear, out angular))
                watchdog.Set(linear, angular, Time.fixedTimeAsDouble);
            watchdog.TryGet(Time.fixedTimeAsDouble, out linear, out angular);
            DiffDriveKinematics.ToWheelSpeeds(
                linear, angular, WheelRadius, Tread, out left, out right);
            DriveWheel(leftBody, leftController, left);
            DriveWheel(rightBody, rightController, right);
        }

        private void DriveWheel(Rigidbody wheel, WheelSpeedController controller, double target)
        {
            Vector3 axle = transform.right;
            float speed = Vector3.Dot(wheel.angularVelocity - body.angularVelocity, axle);
            Vector3 torque = (float)controller.Update(target, speed, Time.fixedDeltaTime) * axle;
            wheel.AddTorque(torque);
            // The motor is mounted on the body, which takes the reaction.
            body.AddTorque(-torque);
        }
    }
}
