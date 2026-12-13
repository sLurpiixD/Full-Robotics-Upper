// System: S4 Kinect Sensing & Body Model - head frame for the diagnosis helper.
using System.Numerics;

namespace robotics_control
{
    /// <summary>
    /// The head's three axes, the same Gram-Schmidt frame the neck module builds.
    /// This build solves only the right shoulder, so the frame exists for the
    /// synthetic-body diagnosis helper, which measures a pose against the head
    /// direction a zero neck angle means.
    /// </summary>
    internal struct NeckFrame
    {
        public Vector3 Right;
        public Vector3 Up;
        public Vector3 Front;
    }
}
