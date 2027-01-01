using Arcanain.Robot;
using UnityEngine;

namespace RosSharp.RosBridgeClient
{
    /// <summary>
    /// Publishes /odrive_odom from the wheel rotation only, so that slip and a
    /// wrong wheel diameter show up as they do on the real robot.
    /// </summary>
    public class WheelOdometryPublisher : UnityPublisher<MessageTypes.Nav.Odometry>
    {
        public Transform LeftWheel;
        public Transform RightWheel;

        public string FrameId = "odom";
        public string ChildFrameId = "base_link";

        [Tooltip("tire_diameter in odrive_odom_pub.py [m]. Differs from the true 0.2124 on purpose.")]
        public float AssumedWheelDiameter = 0.215f;
        [Tooltip("tire_tread in odrive_odom_pub.py [m].")]
        public float AssumedTread = 0.42f;
        [Tooltip("vel_filter_window in odrive_node_base.py.")]
        public int VelocityWindow = 5;
        public float PublishRateHz = 20.0f;

        [Header("Turn error, on top of the wrong diameter")]
        [Tooltip("Share by which turns are overestimated, e.g. by tyre scrub.")]
        public float TurnErrorMean = 0.0f;
        [Tooltip("Standard deviation of that share.")]
        public float TurnErrorSigma = 0.0f;
        [Tooltip("How long one error lasts [s], about one turn.")]
        public float TurnErrorSeconds = 5.0f;

        private MessageTypes.Nav.Odometry message;
        private WheelOdometry odometry;
        private SlowError turnError;
        private float period;
        private float elapsed;
        private float lastLeft;
        private float lastRight;
        private double sumLeft;
        private double sumRight;

        protected override void Start()
        {
            base.Start();
            odometry = new WheelOdometry(AssumedWheelDiameter, AssumedTread, VelocityWindow);
            turnError = new SlowError(new GaussianNoise(), TurnErrorSeconds);
            period = 1.0f / Mathf.Max(PublishRateHz, 0.0001f);
            lastLeft = GetWheelAngle(LeftWheel);
            lastRight = GetWheelAngle(RightWheel);

            message = new MessageTypes.Nav.Odometry();
            message.header.frame_id = FrameId;
            message.child_frame_id = ChildFrameId;
        }

        private void FixedUpdate()
        {
            sumLeft += TakeRotation(LeftWheel, ref lastLeft);
            sumRight += TakeRotation(RightWheel, ref lastRight);

            elapsed += Time.fixedDeltaTime;
            // Half a tick of slack keeps float rounding from delaying a full tick.
            if (elapsed < period - 0.5f * Time.fixedDeltaTime)
                return;
            elapsed -= period;

            double error = TurnErrorMean + turnError.Update(TurnErrorSigma, period);
            odometry.Update(sumLeft, sumRight, Time.fixedTimeAsDouble, error);
            sumLeft = 0.0;
            sumRight = 0.0;

            message.pose.pose.position.x = odometry.X;
            message.pose.pose.position.y = odometry.Y;
            message.pose.pose.orientation.z = System.Math.Sin(0.5 * odometry.Yaw);
            message.pose.pose.orientation.w = System.Math.Cos(0.5 * odometry.Yaw);
            message.twist.twist.linear.x = odometry.Linear;
            message.twist.twist.angular.z = odometry.Angular;
            message.header.Update();
            Publish(message);
        }

        private float TakeRotation(Transform wheel, ref float last)
        {
            float angle = GetWheelAngle(wheel);
            float delta = Mathf.DeltaAngle(last, angle) * Mathf.Deg2Rad;
            last = angle;
            return delta;
        }

        /// <summary>Rotation about the axle [deg], forward positive.</summary>
        private float GetWheelAngle(Transform wheel)
        {
            Vector3 spoke = transform.InverseTransformDirection(wheel.forward);
            return Mathf.Atan2(-spoke.y, spoke.z) * Mathf.Rad2Deg;
        }
    }
}
