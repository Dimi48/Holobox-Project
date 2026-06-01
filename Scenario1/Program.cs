using System;
using System.Linq;
using System.Net;
using Microsoft.Kinect;
using Rug.Osc;

namespace KinectGestureToOSC
{
    internal class Program
    {
        // =========================
        // KINECT + OSC
        // =========================
        static KinectSensor _sensor;
        static BodyFrameReader _bodyReader;
        static Body[] _bodies;

        static readonly OscSender _osc = new OscSender(IPAddress.Loopback, 0, 8000);

        // =========================
        // STATES
        // =========================
        enum GestureState
        {
            AvatarSelection,
            HeadGazeTracking,
            AwaitWave,
            DoorPointing,
            AwaitChestOpen,
            Reset
        }

        static GestureState _state = GestureState.AvatarSelection;

        // =========================
        // USER LOCKING VARIABLES
        // =========================
        static ulong _lockedTrackingId = 0;
        static DateTime _lockReleaseTime = DateTime.MinValue;
        const int LOCK_COOLDOWN_MS = 5000;

        // =========================
        // SAFETY & TIMERS
        // =========================
        static DateTime _lastValidActionTime = DateTime.MinValue;
        const int RESET_ACTION_LOCKOUT_MS = 2000;

        // Wave Variables
        static DateTime _lastWaveTime = DateTime.MinValue;
        const int GESTURE_COOLDOWN_AFTER_WAVE_MS = 5000;
        static float _waveAnchorX = 0;
        static int _waveSegmentCount = 0;
        static DateTime _lastWaveMotionTime = DateTime.Now;
        const float WAVE_SEGMENT_THRESHOLD = 0.03f;
        const int WAVE_TIMEOUT_MS = 3000;
        const int REQUIRED_WAVE_SEGMENTS = 3;
        const float WAVE_PROXIMITY_Y = 0.55f;
        static DateTime _lastAvatarSelectTime = DateTime.MinValue;
        const int WAVE_LOCKOUT_MS = 5000;

        // Pointing Variables
        const int TIME_TO_EXPLAIN_DOORS_MS = 5000;
        static bool _isDoorChosen = false;
        static string _chosenDoor = "";
        const int POINT_STABLE_FRAMES = 8;
        static int _pointLeftCount = 0;
        static int _pointRightCount = 0;
        const float SIDE_EXTENSION = 0.20f;
        const float SHOULDER_HEIGHT_TOLERANCE = 0.20f;
        static DateTime _lastPointTime = DateTime.MinValue;
        const int POINT_COOLDOWN_MS = 1500;

        // Chest Variables
        static int _bothHandsUpCount = 0;
        static DateTime _lastChestOpenTime = DateTime.MinValue;
        const int CHEST_OPEN_COOLDOWN_MS = 2000;
        const int BOTH_HANDS_UP_STABLE_FRAMES = 10;

        // Reset Variables
        const float HEAD_MARGIN_M = 0.05f;
        const int STABLE_FRAMES = 15;
        const int RESET_STABLE_FRAMES = 10;
        static int _rightUpCount = 0;
        static int _leftUpCount = 0;
        static int _legLiftCount = 0;
        static DateTime _lastResetTime = DateTime.MinValue;

        // =========================
        // GAZE TRACKING VARIABLES
        // =========================
        static double _lastPitch = 0;
        static double _lastYaw = 0;
        static bool _isGazeInitialized = false;

        // 3-SECOND HOLD LOGIC
        static string _currentLookingCandidate = "";
        static DateTime _gazeHoldStartTime = DateTime.MinValue;
        const int GAZE_HOLD_REQUIRED_MS = 3000; // 3 Seconds
        static bool _hasSentGazeOsc = false;

        // Thresholds
        const double GAZE_THRESHOLD_DEGREES = 2.0;
        const float MIN_DEPTH_M = 0.8f;
        const float MAX_DEPTH_M = 3.0f;


        static void Main(string[] args)
        {
            Console.WriteLine("Kinect v2 → OSC (Simplified OSC Version)");
            Console.WriteLine("States: DETECT -> Avatar -> GAZE -> Wave -> Point -> Chest");
            Console.WriteLine("Note: OSC will only send /looking/left, /looking/right, or /looking/center");

            _sensor = KinectSensor.GetDefault();
            if (_sensor == null)
            {
                Console.WriteLine("❌ No Kinect detected.");
                Console.ReadLine();
                return;
            }

            _bodies = new Body[_sensor.BodyFrameSource.BodyCount];
            _bodyReader = _sensor.BodyFrameSource.OpenReader();
            _bodyReader.FrameArrived += OnBodyFrame;

            _sensor.Open();
            _osc.Connect();

            Console.WriteLine("✅ System ready. Waiting for user...\n");
            Console.ReadLine();

            _bodyReader.Dispose();
            _sensor.Close();
            _osc.Close();
        }

        static void OnBodyFrame(object sender, BodyFrameArrivedEventArgs e)
        {
            var frame = e.FrameReference.AcquireFrame();
            if (frame == null) return;

            using (frame)
            {
                frame.GetAndRefreshBodyData(_bodies);

                // 1. COOLDOWN CHECK
                if ((DateTime.Now - _lockReleaseTime).TotalMilliseconds < LOCK_COOLDOWN_MS)
                {
                    int remaining = LOCK_COOLDOWN_MS - (int)(DateTime.Now - _lockReleaseTime).TotalMilliseconds;
                    Console.Write($"\r🚫 System Locked (Reset Cooldown): {remaining}ms    ");
                    return;
                }

                Body activeBody = null;

                // 2. USER SELECTION LOGIC
                if (_lockedTrackingId != 0)
                {
                    activeBody = _bodies.FirstOrDefault(b => b.TrackingId == _lockedTrackingId);
                    if (activeBody == null || !activeBody.IsTracked)
                    {
                        Console.WriteLine("\n👋 User Left Frame. Releasing Lock.");
                        ReleaseLock();
                        return;
                    }
                }
                else
                {
                    var candidates = _bodies.Where(b =>
                        b.IsTracked &&
                        b.Joints[JointType.SpineBase].Position.Z >= MIN_DEPTH_M &&
                        b.Joints[JointType.SpineBase].Position.Z <= MAX_DEPTH_M
                    ).ToList();

                    if (candidates.Count > 0)
                    {
                        activeBody = candidates.OrderBy(b => b.Joints[JointType.SpineBase].Position.Z).First();
                        _lockedTrackingId = activeBody.TrackingId;

                        Console.WriteLine($"\n🔐 NEW USER LOCKED! (ID: {_lockedTrackingId})");
                        SendOSC("/user/detected");
                        TriggerReset(false);
                    }
                    else
                    {
                        Console.Write($"\r🔎 Searching for user...                    ");
                        return;
                    }
                }

                ProcessGestures(activeBody);
            }
        }

        static void ProcessGestures(Body body)
        {
            float depth = body.Joints[JointType.SpineBase].Position.Z;

            // Don't spam console if in Gaze mode
            if (_state != GestureState.HeadGazeTracking)
            {
                Console.Write($"\r[{_lockedTrackingId}] State: {_state.ToString().PadRight(18)} | Dist: {depth:F2}m ");
            }

            if (depth > MAX_DEPTH_M || depth < MIN_DEPTH_M)
            {
                Console.WriteLine("\nUser walked out of range. Releasing.");
                ReleaseLock();
                return;
            }

            // General Hands logic
            var joints = body.Joints;
            var headY = joints[JointType.Head].Position.Y;
            var lHand = joints[JointType.HandLeft].Position;
            var rHand = joints[JointType.HandRight].Position;

            bool leftUp = lHand.Y > headY + HEAD_MARGIN_M;
            bool rightUp = rHand.Y > headY + HEAD_MARGIN_M;

            _leftUpCount = leftUp ? _leftUpCount + 1 : 0;
            _rightUpCount = rightUp ? _rightUpCount + 1 : 0;

            bool bothHandsUp = leftUp && rightUp;
            if (bothHandsUp) _bothHandsUpCount++; else _bothHandsUpCount = 0;

            // STATE MACHINE
            switch (_state)
            {
                case GestureState.AvatarSelection:
                    if (bothHandsUp) { _leftUpCount = 0; _rightUpCount = 0; }
                    else HandleAvatarSelection(leftUp, rightUp);
                    break;

                case GestureState.HeadGazeTracking:
                    HandleHeadGaze(body);
                    break;

                case GestureState.AwaitWave:
                    HandleWave(body);
                    break;

                case GestureState.DoorPointing:
                    HandlePointing(body);
                    break;

                case GestureState.AwaitChestOpen:
                    if (_bothHandsUpCount >= BOTH_HANDS_UP_STABLE_FRAMES)
                    {
                        if ((DateTime.Now - _lastChestOpenTime).TotalMilliseconds > CHEST_OPEN_COOLDOWN_MS)
                        {
                            SendOSC("/gesture/select/openlid");
                            _lastChestOpenTime = DateTime.Now;
                            _lastValidActionTime = DateTime.Now;
                            Console.WriteLine("\n🎁 Chest Open Detected! (End of Demo)");
                        }
                        _bothHandsUpCount = 0;
                    }
                    break;
            }

            DetectReset(body);
        }

        static void ReleaseLock()
        {
            _lockedTrackingId = 0;
            _lockReleaseTime = DateTime.Now;
            TriggerReset(false);
        }

        // =========================
        // GAZE LOGIC (SIMPLIFIED OSC)
        // =========================
        static void HandleHeadGaze(Body body)
        {
            // 1. Math Calculation (Position-Based Fallback)
            Vector4 q = body.JointOrientations[JointType.Head].Orientation;
            double sqw = q.W * q.W; double sqx = q.X * q.X; double sqy = q.Y * q.Y; double sqz = q.Z * q.Z;
            double pitch = Math.Atan2(2.0 * (q.Y * q.Z + q.W * q.X), sqw - sqx - sqy + sqz);
            double yaw = Math.Asin(-2.0 * (q.X * q.Z - q.W * q.Y));
            double pitchDeg = -pitch * (180.0 / Math.PI);
            double yawDeg = yaw * (180.0 / Math.PI);

            // Fallback if sensor is close
            if (Math.Abs(yawDeg) < 1.0 && Math.Abs(pitchDeg) < 1.0)
            {
                float diffX = body.Joints[JointType.Head].Position.X - body.Joints[JointType.SpineShoulder].Position.X;
                float diffY = body.Joints[JointType.Head].Position.Y - body.Joints[JointType.Neck].Position.Y;
                yawDeg = diffX * 1000.0f;
                pitchDeg = (diffY - 0.15f) * 800.0f;
            }

            // 2. Determine Current "Looking At" State
            string instantState = "CENTER";
            if (yawDeg < -5) instantState = "LEFT";
            if (yawDeg > 5) instantState = "RIGHT";
            if (pitchDeg > 7) instantState += " UP";
            if (pitchDeg < -7) instantState += " DOWN";

            if (instantState.StartsWith("CENTER") && instantState.Length > 6)
                instantState = instantState.Replace("CENTER ", "");

            // 3. HOLD LOGIC (The 3-Second Rule)

            // If the state changed since last frame, reset the timer
            if (instantState != _currentLookingCandidate)
            {
                _currentLookingCandidate = instantState;
                _gazeHoldStartTime = DateTime.Now; // Start counting now
                _hasSentGazeOsc = false; // Reset "Sent" flag
            }

            // Calculate how long we've been holding this exact state
            double holdTimeMs = (DateTime.Now - _gazeHoldStartTime).TotalMilliseconds;
            double remainingSeconds = (GAZE_HOLD_REQUIRED_MS - holdTimeMs) / 1000.0;

            // 4. Console Output & OSC
            if (!_hasSentGazeOsc)
            {
                if (remainingSeconds > 0)
                {
                    Console.Write($"\r👀 Holding: {instantState.PadRight(10)} | Lock in: {remainingSeconds:F1}s | Yaw:{yawDeg:F0} Pitch:{pitchDeg:F0}   ");
                }
                else
                {
                    // 5. SUCCESS! 3 Seconds Reached
                    Console.WriteLine($"\n\n✅ GAZE LOCKED: {instantState} (3s Hold Complete)");

                    // =========================================================
                    // SIMPLIFIED OSC LOGIC (Ignore UP/DOWN)
                    // =========================================================
                    string simpleState = "center";
                    if (instantState.Contains("LEFT")) simpleState = "left";
                    else if (instantState.Contains("RIGHT")) simpleState = "right";

                    string oscAddress = $"/looking/{simpleState}";
                    SendOSC(oscAddress);

                    _hasSentGazeOsc = true;

                    // 6. AUTO-ADVANCE: Move to next state (Wave)
                    Console.WriteLine("➡️ Moving to next state: AwaitWave...");
                    _state = GestureState.AwaitWave;
                    _lastValidActionTime = DateTime.Now;
                }
            }
        }

        // =========================
        // GESTURE HANDLERS
        // =========================
        static void HandleAvatarSelection(bool leftUp, bool rightUp)
        {
            if (_rightUpCount >= STABLE_FRAMES)
            {
                SendOSC("/avatar/select/male");
                _lastAvatarSelectTime = DateTime.Now;
                _lastValidActionTime = DateTime.Now;

                // Move to Gaze Tracking immediately
                _state = GestureState.HeadGazeTracking;
                ResetGazeLogic();

                _rightUpCount = 0;
                Console.WriteLine("\n👤 Male Avatar Selected. -> Start Gaze Tracking");
            }
            else if (_leftUpCount >= STABLE_FRAMES)
            {
                SendOSC("/avatar/select/female");
                _lastAvatarSelectTime = DateTime.Now;
                _lastValidActionTime = DateTime.Now;

                // Move to Gaze Tracking immediately
                _state = GestureState.HeadGazeTracking;
                ResetGazeLogic();

                _leftUpCount = 0;
                Console.WriteLine("\n👤 Female Avatar Selected. -> Start Gaze Tracking");
            }
        }

        static void HandleWave(Body body)
        {
            if ((DateTime.Now - _lastValidActionTime).TotalMilliseconds < 1000) return;
            if ((DateTime.Now - _lastAvatarSelectTime).TotalMilliseconds < WAVE_LOCKOUT_MS) return;

            var rh = body.Joints[JointType.HandRight].Position;
            var rShoulder = body.Joints[JointType.ShoulderRight].Position;

            bool validHeight = Math.Abs(rh.Y - rShoulder.Y) < WAVE_PROXIMITY_Y;
            bool validDepth = rh.Z < rShoulder.Z + 0.50f;

            if (!validHeight || !validDepth) { _waveSegmentCount = 0; _waveAnchorX = 0; return; }

            if (_waveAnchorX == 0) { _waveAnchorX = rh.X; _lastWaveMotionTime = DateTime.Now; return; }

            if ((DateTime.Now - _lastWaveMotionTime).TotalMilliseconds > WAVE_TIMEOUT_MS)
            {
                _waveSegmentCount = 0; _waveAnchorX = rh.X; _lastWaveMotionTime = DateTime.Now;
            }

            if (Math.Abs(rh.X - _waveAnchorX) > WAVE_SEGMENT_THRESHOLD)
            {
                _waveSegmentCount++;
                _lastWaveMotionTime = DateTime.Now;
                _waveAnchorX = rh.X;
            }

            if (_waveSegmentCount >= REQUIRED_WAVE_SEGMENTS)
            {
                SendOSC("/gesture/wave");
                _state = GestureState.DoorPointing;
                _waveSegmentCount = 0;
                _waveAnchorX = 0;
                _lastValidActionTime = DateTime.Now;
                _lastWaveTime = DateTime.Now;
                Console.WriteLine("\n🌊 WAVE CONFIRMED! Cooldown 5s started.");
            }
        }

        static void HandlePointing(Body body)
        {
            if ((DateTime.Now - _lastWaveTime).TotalMilliseconds < TIME_TO_EXPLAIN_DOORS_MS) return;
            if ((DateTime.Now - _lastPointTime).TotalMilliseconds < POINT_COOLDOWN_MS) return;
            if (_isDoorChosen) return;

            var lHand = body.Joints[JointType.HandLeft].Position;
            var rHand = body.Joints[JointType.HandRight].Position;
            var lShoulder = body.Joints[JointType.ShoulderLeft].Position;
            var rShoulder = body.Joints[JointType.ShoulderRight].Position;

            bool pointingLeft = (lHand.X < lShoulder.X - SIDE_EXTENSION) && Math.Abs(lHand.Y - lShoulder.Y) < SHOULDER_HEIGHT_TOLERANCE;
            bool pointingRight = (rHand.X > rShoulder.X + SIDE_EXTENSION) && Math.Abs(rHand.Y - rShoulder.Y) < SHOULDER_HEIGHT_TOLERANCE;

            _pointLeftCount = pointingLeft ? _pointLeftCount + 1 : 0;
            _pointRightCount = pointingRight ? _pointRightCount + 1 : 0;

            if (_pointLeftCount >= POINT_STABLE_FRAMES)
            {
                SendOSC("/gesture/pointLeft");
                _isDoorChosen = true; _chosenDoor = "Left";
                _state = GestureState.AwaitChestOpen;
                _pointLeftCount = 0; _lastPointTime = DateTime.Now;
                _lastValidActionTime = DateTime.Now;
                Console.WriteLine("\n👈 Point Left detected.");
            }
            else if (_pointRightCount >= POINT_STABLE_FRAMES)
            {
                SendOSC("/gesture/pointRight");
                _isDoorChosen = true; _chosenDoor = "Right";
                _state = GestureState.AwaitChestOpen;
                _pointRightCount = 0; _lastPointTime = DateTime.Now;
                _lastValidActionTime = DateTime.Now;
                Console.WriteLine("\n👉 Point Right detected.");
            }
        }

        static void DetectReset(Body body)
        {
            if ((DateTime.Now - _lastValidActionTime).TotalMilliseconds < RESET_ACTION_LOCKOUT_MS)
            {
                _legLiftCount = 0;
                return;
            }

            if (IsLegLift(body)) { _legLiftCount++; Console.Write(" [LEG LIFT] "); }
            else { _legLiftCount = 0; }

            if (_legLiftCount >= RESET_STABLE_FRAMES)
            {
                Console.WriteLine("\n🔄 RESET TRIGGERED.");
                TriggerReset(true);
                ReleaseLock();
            }
        }

        static bool IsLegLift(Body body)
        {
            if (body.Joints[JointType.AnkleLeft].TrackingState == TrackingState.NotTracked) return false;
            float diff = Math.Abs(body.Joints[JointType.AnkleLeft].Position.Y - body.Joints[JointType.AnkleRight].Position.Y);
            return diff > 0.40f;
        }

        static void TriggerReset(bool sendOsc)
        {
            if (sendOsc)
            {
                SendOSC("/avatar/reset");
                _lastResetTime = DateTime.Now;
            }

            _state = GestureState.AvatarSelection;
            _isDoorChosen = false; _chosenDoor = "";
            _rightUpCount = 0; _leftUpCount = 0; _bothHandsUpCount = 0;
            _pointLeftCount = 0; _pointRightCount = 0; _legLiftCount = 0;
            _waveSegmentCount = 0; _waveAnchorX = 0;

            ResetGazeLogic();
        }

        static void ResetGazeLogic()
        {
            _currentLookingCandidate = "";
            _gazeHoldStartTime = DateTime.Now;
            _hasSentGazeOsc = false;
        }

        static void SendOSC(string address)
        {
            try { _osc.Send(new OscMessage(address)); Console.WriteLine("\n[OSC] " + address); }
            catch (Exception ex) { Console.WriteLine("OSC Send Error: " + ex.Message); }
        }
    }
}