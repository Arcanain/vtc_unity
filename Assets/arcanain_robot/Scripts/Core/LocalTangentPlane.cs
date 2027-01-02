using System;

namespace Arcanain.Robot
{
    /// <summary>
    /// Converts flat scene coordinates to latitude and longitude on the WGS84
    /// ellipsoid. Good to a few centimeters within 500 m of the origin.
    /// </summary>
    public class LocalTangentPlane
    {
        private const double SEMI_MAJOR_AXIS = 6378137.0;
        private const double ECCENTRICITY_SQUARED = 0.00669437999014;
        private const double DEG_TO_RAD = Math.PI / 180.0;
        private const double MAX_LATITUDE = 89.0;

        private readonly double originLatitude;
        private readonly double originLongitude;
        private readonly double sinBearing;
        private readonly double cosBearing;
        private readonly double metersPerDegreeNorth;
        private readonly double metersPerDegreeEast;

        /// <param name="forwardBearing">
        /// Compass bearing of the scene's forward axis (Unity +z) [deg], clockwise from north.
        /// </param>
        public LocalTangentPlane(double originLatitude, double originLongitude, double forwardBearing)
        {
            if (!(Math.Abs(originLatitude) <= MAX_LATITUDE))
                throw new ArgumentOutOfRangeException("originLatitude");

            this.originLatitude = originLatitude;
            this.originLongitude = originLongitude;
            sinBearing = Math.Sin(forwardBearing * DEG_TO_RAD);
            cosBearing = Math.Cos(forwardBearing * DEG_TO_RAD);

            double sinLatitude = Math.Sin(originLatitude * DEG_TO_RAD);
            double w = Math.Sqrt(1.0 - ECCENTRICITY_SQUARED * sinLatitude * sinLatitude);
            double primeVerticalRadius = SEMI_MAJOR_AXIS / w;
            double meridianRadius = SEMI_MAJOR_AXIS * (1.0 - ECCENTRICITY_SQUARED) / (w * w * w);
            metersPerDegreeNorth = meridianRadius * DEG_TO_RAD;
            metersPerDegreeEast =
                primeVerticalRadius * Math.Cos(originLatitude * DEG_TO_RAD) * DEG_TO_RAD;
        }

        /// <param name="right">Unity x [m].</param>
        /// <param name="forward">Unity z [m].</param>
        public void ToEastNorth(double right, double forward, out double east, out double north)
        {
            east = right * cosBearing + forward * sinBearing;
            north = forward * cosBearing - right * sinBearing;
        }

        public void ToLatitudeLongitude(
            double east, double north, out double latitude, out double longitude)
        {
            latitude = originLatitude + north / metersPerDegreeNorth;
            longitude = originLongitude + east / metersPerDegreeEast;
        }
    }
}
