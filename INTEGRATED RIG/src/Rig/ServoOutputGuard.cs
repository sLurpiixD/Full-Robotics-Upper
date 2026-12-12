using System;

namespace robotics_control
{
    // The body callback reports distinct solves. The independent serial timer
    // drives the clock even if Kinect stops delivering callbacks altogether.
    internal sealed class ServoOutputGuard
    {
        private readonly object _gate = new object();
        private int _cleanFrames, _lastSample, _lastTrusted, _lastSend;
        private bool _everTrusted, _started;
        private float _command;

        internal void Observe(bool solved, int now, int freshnessMs)
        {
            lock (_gate)
            {
                if (!solved || unchecked((uint)(now - _lastSample)) > freshnessMs)
                    _cleanFrames = 0;
                _lastSample = now;
                if (solved)
                    _cleanFrames = Math.Min(3, _cleanFrames + 1);
                if (_cleanFrames == 3)
                {
                    _everTrusted = true;
                    _lastTrusted = now;
                }
            }
        }

        internal void Reset()
        {
            lock (_gate)
            {
                _started = _everTrusted = false;
                _cleanFrames = 0;
            }
        }

        internal float Step(int now, int freshnessMs, int holdMs, float neutral,
                            bool frozen, bool requestPark, float target)
        {
            lock (_gate)
            {
                if (!_started)
                {
                    _command = neutral;
                    _lastSend = now;
                    _started = true;
                }
                // A delayed timer never gets to spend a backlog of movement.
                float dt = Math.Min(50u, unchecked((uint)(now - _lastSend))) / 1000f;
                _lastSend = now;
                bool live = _cleanFrames == 3 &&
                    unchecked((uint)(now - _lastTrusted)) <= freshnessMs &&
                    Finite(target) && !requestPark;
                bool park = requestPark || !_everTrusted || unchecked((uint)(now - _lastTrusted)) >= holdMs;
                if (!frozen && (live || park))
                {
                    float step = dt * (live ? 45f : 15f);
                    _command = Approach(_command, live ? target : neutral, step);
                }
                return _command;
            }
        }

        internal static bool Finite(float v) { return !float.IsNaN(v) && !float.IsInfinity(v); }

        private static float Approach(float current, float target, float step)
        {
            return current + Math.Max(-step, Math.Min(step, target - current));
        }
    }
}
