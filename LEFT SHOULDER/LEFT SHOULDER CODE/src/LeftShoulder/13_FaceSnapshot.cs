using System;
using System.Collections.Generic;
using System.Numerics;
using Microsoft.Kinect;
using Microsoft.Kinect.Face;

namespace robotics_control
{
    /// <summary>
    /// Face landmarks and head orientation from the Kinect Face API, in camera
    /// space. This is stage 1's optional second output: it is display data plus
    /// the head-roll input for the neck solve, and it never gates body tracking.
    ///
    /// A missing face leaves every flag false, so the position cards show "--"
    /// and the neck falls back to the shoulder-line roll.
    /// </summary>
    public sealed class FaceSnapshot
    {
        public Vector3 Nose;
        public Vector3 EyeMid;
        public Vector3 EyeL;
        public Vector3 EyeR;
        public bool NoseValid;
        public bool EyeMidValid;
        public bool EyeLValid;
        public bool EyeRValid;
        public float FaceConfidence;
        public float HeadRollDeg;
        public bool HeadRollValid;

        /// <summary>
        /// Head orientation as the Face API reports it, in camera space, normalised.
        /// The neck reads it to build the neutral-relative rotation; the roll above
        /// is the same rotation reduced to one angle for the display and the
        /// shoulder-line blend.
        /// </summary>
        public System.Numerics.Vector4 Quaternion;
        public bool OrientationValid;

        /// <summary>An empty face: everything invalid, confidence zero.</summary>
        public static FaceSnapshot Empty()
        {
            return new FaceSnapshot();
        }

        /// <summary>
        /// Blends the landmark positions between frames. Confidence and head roll
        /// follow the newest sample, so a lost face stops contributing at once.
        /// </summary>
        public static FaceSnapshot Lerp(FaceSnapshot from, FaceSnapshot to, float t)
        {
            if (to == null)
                return from;
            if (from == null)
                return to;

            FaceSnapshot s = new FaceSnapshot();
            s.Nose = Blend(from.Nose, from.NoseValid, to.Nose, to.NoseValid, t);
            s.EyeMid = Blend(from.EyeMid, from.EyeMidValid, to.EyeMid, to.EyeMidValid, t);
            s.EyeL = Blend(from.EyeL, from.EyeLValid, to.EyeL, to.EyeLValid, t);
            s.EyeR = Blend(from.EyeR, from.EyeRValid, to.EyeR, to.EyeRValid, t);

            s.NoseValid = to.NoseValid;
            s.EyeMidValid = to.EyeMidValid;
            s.EyeLValid = to.EyeLValid;
            s.EyeRValid = to.EyeRValid;
            s.HeadRollValid = to.HeadRollValid;
            s.FaceConfidence = to.HeadRollValid ? to.FaceConfidence : 0f;
            s.HeadRollDeg = to.HeadRollDeg;

            // The orientation follows the newest sample: blending a quaternion
            // component-wise would not stay a rotation, and a stale one would let
            // the neck drift after the face is lost.
            s.OrientationValid = to.OrientationValid;
            s.Quaternion = to.Quaternion;
            return s;
        }

        private static Vector3 Blend(Vector3 from, bool fromValid, Vector3 to, bool toValid, float t)
        {
            if (!toValid)
                return from;
            if (!fromValid)
                return to;
            return Vector3.Lerp(from, to, t);
        }
    }

    /// <summary>
    /// Optional Kinect Face API bridge. It supplies the eye and nose landmarks
    /// plus the head orientation quaternion for the Joint Tracking position
    /// cards and the neck roll fusion. The face pipeline is computed in
    /// infrared and mapped to color space, so it works without room lighting.
    ///
    /// This source is defensive by design: any failure disables the pipeline
    /// and the rest of the app keeps running with the body-only neck roll.
    /// </summary>
    internal sealed class FaceTrackSource : IDisposable
    {
        // The landmarks are asked for in infrared space, because that is where
        // the API computes them: color is only a mapping of the same result, is
        // limited to the infrared field of view, and depends on the color
        // stream's exposure. Properties are requested too - without the flag the
        // API returns none, so the LookingAway weight below never had a value.
        private const FaceFrameFeatures Features =
            FaceFrameFeatures.PointsInInfraredSpace |
            FaceFrameFeatures.BoundingBoxInInfraredSpace |
            FaceFrameFeatures.RotationOrientation |
            FaceFrameFeatures.LookingAway |
            FaceFrameFeatures.Glasses;

        private readonly object _lock = new object();
        private readonly KinectSensor _sensor;
        private FaceFrameSource _source;
        private FaceFrameReader _reader;
        private ulong _trackingId;
        private int _failures;
        private Sample _latest = new Sample();

        public FaceTrackSource(KinectSensor sensor)
        {
            if (sensor == null)
                throw new ArgumentNullException("sensor");
            _sensor = sensor;
        }

        /// <summary>Infrared frame size the face landmark pixels live in.</summary>
        public const int IrWidth = 512;
        public const int IrHeight = 424;

        /// <summary>One face frame reduced to what the app needs.</summary>
        public sealed class Sample
        {
            public int Tick;
            public bool HasPoints;
            public bool HasEyes;
            public bool HasNose;

            /// <summary>Eye and nose landmarks in infrared pixels (512 x 424).</summary>
            public float EyeLeftU;
            public float EyeLeftV;
            public float EyeRightU;
            public float EyeRightV;
            public float NoseU;
            public float NoseV;

            /// <summary>Face box in the same grid, for the shape sanity check.</summary>
            public bool HasBox;
            public float BoxWidth;
            public float BoxHeight;

            public bool HasRotation;
            public float RollDeg;
            public float QX;
            public float QY;
            public float QZ;
            public float QW;

            /// <summary>Score from the face's own properties and shape, 0..1.</summary>
            public float Confidence;
            public ulong TrackingId;
        }

        public Sample Latest
        {
            get
            {
                lock (_lock)
                    return _latest;
            }
        }

        public bool IsActive
        {
            get { return _source != null; }
        }

        public void Start()
        {
            if (_source != null)
                return;

            FaceFrameSource source = new FaceFrameSource(_sensor, 0, Features);
            FaceFrameReader reader = source.OpenReader();
            reader.FrameArrived += Reader_FrameArrived;

            _source = source;
            _reader = reader;
        }

        /// <summary>
        /// Follows the body that the app currently tracks. Passing 0 drops the
        /// association without closing the face pipeline.
        /// </summary>
        public void SetTrackingId(ulong trackingId)
        {
            if (trackingId == _trackingId)
                return;
            _trackingId = trackingId;

            FaceFrameSource source = _source;
            if (source == null)
                return;

            try
            {
                source.TrackingId = trackingId;
            }
            catch (Exception)
            {
                // A tracking id that was lost between frames is not fatal.
            }

            if (trackingId == 0)
            {
                lock (_lock)
                {
                    _latest = new Sample();
                }
            }
        }

        private void Reader_FrameArrived(object sender, FaceFrameArrivedEventArgs e)
        {
            FaceFrame frame = null;
            try
            {
                FaceFrameReference reference = e.FrameReference;
                if (reference == null)
                    return;

                frame = reference.AcquireFrame();
                if (frame == null)
                    return;

                Sample sample = BuildSample(frame.FaceFrameResult);
                lock (_lock)
                {
                    _latest = sample;
                }
                _failures = 0;
            }
            catch (Exception ex)
            {
                _failures++;
                if (_failures == 1)
                    Program.LogCrash("Face frame callback", ex);
                if (_failures >= 30)
                    Disable("face frames failed repeatedly", true);
            }
            finally
            {
                if (frame != null)
                {
                    try { frame.Dispose(); }
                    catch (Exception) { }
                }
            }
        }

        private static bool TryGetPoint(
            IReadOnlyDictionary<FacePointType, PointF> points,
            FacePointType type, out PointF point)
        {
            point = default(PointF);
            if (points == null || !points.ContainsKey(type))
                return false;

            point = points[type];
            return InIrBounds(point.X, point.Y);
        }

        private Sample BuildSample(FaceFrameResult result)
        {
            Sample sample = new Sample();
            sample.Tick = Environment.TickCount;
            if (result == null)
                return sample;

            sample.TrackingId = result.TrackingId;
            Microsoft.Kinect.Vector4 quaternion = result.FaceRotationQuaternion;
            sample.HasRotation = NormalizeQuaternion(quaternion,
                                                      out sample.QX, out sample.QY,
                                                      out sample.QZ, out sample.QW);
            if (sample.HasRotation)
                sample.RollDeg = RollFromQuaternion(quaternion);

            IReadOnlyDictionary<FacePointType, PointF> points =
                result.FacePointsInInfraredSpace;
            if (points != null)
            {
                PointF eyeLeft;
                PointF eyeRight;
                PointF nose;

                // The API keeps the keys even when it has not computed a point
                // yet, and reports those as (0,0). Treat them as missing so a
                // face frame that is still warming up cannot place the eyes
                // outside the image.
                bool hasEyeLeft = TryGetPoint(points, FacePointType.EyeLeft, out eyeLeft);
                bool hasEyeRight = TryGetPoint(points, FacePointType.EyeRight, out eyeRight);
                bool hasNose = TryGetPoint(points, FacePointType.Nose, out nose);
                sample.HasEyes = hasEyeLeft && hasEyeRight;
                sample.HasNose = hasNose;

                if (sample.HasEyes)
                {
                    sample.EyeLeftU = eyeLeft.X;
                    sample.EyeLeftV = eyeLeft.Y;
                    sample.EyeRightU = eyeRight.X;
                    sample.EyeRightV = eyeRight.Y;
                }

                if (sample.HasNose)
                {
                    sample.NoseU = nose.X;
                    sample.NoseV = nose.Y;
                }

                sample.HasPoints = sample.HasEyes || sample.HasNose;
            }

            // RectI carries edges, not a size: the apparent face width and height
            // are the differences, and the ratio between them is the shape check.
            RectI box = result.FaceBoundingBoxInInfraredSpace;
            int boxWidth = box.Right - box.Left;
            int boxHeight = box.Bottom - box.Top;
            if (boxWidth > 0 && boxHeight > 0)
            {
                sample.HasBox = true;
                sample.BoxWidth = boxWidth;
                sample.BoxHeight = boxHeight;
            }

            if (sample.HasPoints)
                sample.Confidence = ScoreConfidence(result, sample);

            // A confidence below the floor means the face is not being read: the
            // landmarks would be stale, and the rotation is not worth keeping.
            if (sample.Confidence < 0.05f)
                sample.HasRotation = false;
            return sample;
        }

        /// <summary>
        /// How much the face frame looks like a face, before distance is known.
        /// The infrared grid is 512 x 424 and the depth camera's focal length is
        /// about 365 px, so an adult's eye separation spans roughly 6 px at the
        /// 3.5 m face limit and 46 px at half a metre; anything outside that span
        /// is not two eyes. The bounding box is checked for face proportions,
        /// which rejects the box the API draws when it has locked onto a hand or a
        /// garment instead.
        /// </summary>
        private static float ScoreConfidence(FaceFrameResult result, Sample sample)
        {
            float confidence = 1f;

            float du = sample.EyeRightU - sample.EyeLeftU;
            float dv = sample.EyeRightV - sample.EyeLeftV;
            float separation = (float)Math.Sqrt(du * du + dv * dv);
            if (separation < MinEyeSeparationPixels || separation > MaxEyeSeparationPixels)
                return 0f;

            if (sample.HasBox && sample.BoxWidth > 0f)
            {
                float aspect = sample.BoxHeight / sample.BoxWidth;
                if (aspect < 0.45f || aspect > 1.80f)
                    return 0f;
            }

            IReadOnlyDictionary<FaceProperty, DetectionResult> properties =
                result.FaceProperties;
            if (properties != null)
            {
                DetectionResult lookingAway;
                if (properties.TryGetValue(FaceProperty.LookingAway, out lookingAway))
                {
                    if (lookingAway == DetectionResult.Yes)
                        confidence *= 0.25f;
                    else if (lookingAway == DetectionResult.Maybe)
                        confidence *= 0.70f;
                }

                // Glasses add specular infrared returns and sit on the very
                // landmarks the API reports, so their positions get noisier
                // rather than absent. The score says so; the neck blend weighs it.
                DetectionResult glasses;
                if (properties.TryGetValue(FaceProperty.WearingGlasses, out glasses) &&
                    glasses == DetectionResult.Yes)
                    confidence *= 0.85f;
            }

            return confidence;
        }

        /// <summary>Smallest eye separation that can be two eyes, in infrared pixels.</summary>
        private const float MinEyeSeparationPixels = 6f;

        /// <summary>Largest eye separation that can be two eyes, in infrared pixels.</summary>
        private const float MaxEyeSeparationPixels = 120f;

        private static bool InIrBounds(float u, float v)
        {
            return u > 0f && u < IrWidth && v > 0f && v < IrHeight;
        }

        /// <summary>
        /// Normalises the API quaternion and rejects the zero/garbage values the
        /// face tracker emits before it has locked on. A non-unit quaternion would
        /// make every angle derived from it wrong, so a bad one is reported as
        /// "no orientation" rather than being passed on.
        /// </summary>
        private static bool NormalizeQuaternion(Microsoft.Kinect.Vector4 q,
                                                out float x, out float y, out float z, out float w)
        {
            x = y = z = 0f;
            w = 1f;
            double length = Math.Sqrt((double)q.X * q.X + (double)q.Y * q.Y +
                                      (double)q.Z * q.Z + (double)q.W * q.W);
            if (length < 0.5)
                return false;
            x = (float)(q.X / length);
            y = (float)(q.Y / length);
            z = (float)(q.Z / length);
            w = (float)(q.W / length);
            return true;
        }

        /// <summary>
        /// Visible head roll from the face quaternion. The world up vector is
        /// rotated into the face frame and its image-plane tilt is the roll.
        /// </summary>
        public static float RollFromQuaternion(Microsoft.Kinect.Vector4 q)
        {
            Vector3 up = Rotate(q, new Vector3(0f, 1f, 0f));
            if (up.LengthSquared() < 1e-6f)
                return 0f;
            return (float)(Math.Atan2(up.X, up.Y) * 180.0 / Math.PI);
        }

        private static Vector3 Rotate(Microsoft.Kinect.Vector4 q, Vector3 v)
        {
            Vector3 u = new Vector3(q.X, q.Y, q.Z);
            float w = q.W;
            Vector3 t = 2f * Vector3.Cross(u, v);
            return v + w * t + Vector3.Cross(u, t);
        }

        private void Disable(string reason, bool log)
        {
            if (log)
                Program.LogCrash("Face tracking disabled: " + reason, null);
            FaceFrameReader reader = _reader;
            FaceFrameSource source = _source;
            _reader = null;
            _source = null;

            if (reader != null)
            {
                try { reader.FrameArrived -= Reader_FrameArrived; }
                catch (Exception) { }
                try { reader.Dispose(); }
                catch (Exception) { }
            }
            if (source != null)
            {
                try { source.Dispose(); }
                catch (Exception) { }
            }

            lock (_lock)
            {
                _latest = new Sample();
            }
        }

        public void Dispose()
        {
            Disable("face source closed", false);
        }
    }
}
