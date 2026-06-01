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
			AwaitWave,
			DoorPointing
		}

		static GestureState _state = GestureState.AvatarSelection;

		// =========================
		// NEW CUSTOM VARIABLES
		// =========================
		// 1. Cooldown for ALL gestures after a wave is performed (10 seconds)
		static DateTime _lastWaveTime = DateTime.MinValue;
		const int GESTURE_COOLDOWN_AFTER_WAVE_MS = 10000; // 10 seconds

		// 2. Choice Lockout for Pointing
		static bool _isDoorChosen = false; // TRUE if either left or right door has been chosen and locked
		static string _chosenDoor = ""; // Tracks which door was selected ("Left" or "Right")

		// 3. Chest Open/Both Hands Up Gesture Tracking
		static int _bothHandsUpCount = 0;

		// 4. Debounce for the Chest Open gesture (NEW)
		static DateTime _lastChestOpenTime = DateTime.MinValue;
		const int CHEST_OPEN_COOLDOWN_MS = 6000; // 2 seconds debounce

		// =========================
		// THRESHOLDS
		// =========================
		const float HEAD_MARGIN_M = 0.05f;
		const int STABLE_FRAMES = 15;
		const int RESET_STABLE_FRAMES = 10;
		const int RESET_COOLDOWN_MS = 3000;

		const float MIN_DEPTH_M = 0.8f;
		const float MAX_DEPTH_M = 3.0f;

		// hand raise detection
		static int _rightUpCount = 0;
		static int _leftUpCount = 0;

		// reset detection
		static int _xPoseCount = 0;

		// ===== WAVE DETECTION =====
		static float _prevRightX = 0;
		static int _waveHorizontalCount = 0;
		const float WAVE_PROXIMITY_Y = 0.20f;
		const float WAVE_MOVEMENT_THRESHOLD = 0.05f;

		// lockout after avatar selection
		static DateTime _lastAvatarSelectTime = DateTime.MinValue;
		const int WAVE_LOCKOUT_MS = 5000; // 5 seconds lockout

		// ===== POINTING =====
		const int POINT_STABLE_FRAMES = 8;
		static int _pointLeftCount = 0;
		static int _pointRightCount = 0;

		const float SIDE_EXTENSION = 0.20f;
		const float SHOULDER_HEIGHT_TOLERANCE = 0.20f;

		static DateTime _lastPointTime = DateTime.MinValue;
		const int POINT_COOLDOWN_MS = 1500;

		// ===== BOTH HANDS UP DETECTION =====
		const int BOTH_HANDS_UP_STABLE_FRAMES = 10;

		static DateTime _lastResetTime = DateTime.MinValue;

		// =========================
		// PROGRAM START
		// =========================
		static void Main(string[] args)
		{
			Console.WriteLine("Kinect v2 → OSC (Gesture System)");
			Console.WriteLine("States: AvatarSelection → AwaitWave → DoorPointing → Reset\n");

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

			Console.WriteLine("✅ System ready.\n");
			Console.ReadLine();

			_bodyReader.Dispose();
			_sensor.Close();
			_osc.Close();
		}

		// =========================
		// MAIN FRAME LOOP
		// =========================
		static void OnBodyFrame(object sender, BodyFrameArrivedEventArgs e)
		{
			var frame = e.FrameReference.AcquireFrame();
			if (frame == null) return;

			using (frame)
			{
				frame.GetAndRefreshBodyData(_bodies);
				var body = _bodies.FirstOrDefault(b => b != null && b.IsTracked);
				if (body == null)
				{
					// If tracking is lost, ensure we revert to a safe state
					TriggerReset(false); // Do not send OSC reset, just internal state reset
					_state = GestureState.AvatarSelection;
					return;
				}

				// *** MODIFICATION: 10-Second Cooldown Check (Applies to ALL gestures below) ***
				if ((DateTime.Now - _lastWaveTime).TotalMilliseconds < GESTURE_COOLDOWN_AFTER_WAVE_MS)
				{
					Console.Write($"\rState: {_state.ToString().PadRight(15)} | 🌊 Wave Cooldown... {GESTURE_COOLDOWN_AFTER_WAVE_MS - (int)(DateTime.Now - _lastWaveTime).TotalMilliseconds}ms left ");
					return; // Skip all gesture processing
				}
				// *** END MODIFICATION ***

				float depth = body.Joints[JointType.SpineBase].Position.Z;
				Console.Write($"\rState: {_state.ToString().PadRight(15)} | User distance: {depth:F2} m    ");

				if (depth < MIN_DEPTH_M || depth > MAX_DEPTH_M)
					return;

				var joints = body.Joints;
				var headY = joints[JointType.Head].Position.Y;
				var lHand = joints[JointType.HandLeft].Position;
				var rHand = joints[JointType.HandRight].Position;

				bool leftUp = lHand.Y > headY + HEAD_MARGIN_M;
				bool rightUp = rHand.Y > headY + HEAD_MARGIN_M;

				_leftUpCount = leftUp ? _leftUpCount + 1 : 0;
				_rightUpCount = rightUp ? _rightUpCount + 1 : 0;

				// --- BOTH HANDS UP DETECTION ---
				// This checks if BOTH hands are up and if it's held long enough.
				bool bothHandsUp = leftUp && rightUp;

				if (bothHandsUp)
					_bothHandsUpCount++;
				else
					_bothHandsUpCount = 0;

				// The Chest Open gesture is detected if both hands are up for the stable frame count,
				// AND we are NOT currently in the Avatar Selection phase.
				if (_state != GestureState.AvatarSelection && _bothHandsUpCount >= BOTH_HANDS_UP_STABLE_FRAMES)
				{
					// *** NEW DEBOUNCE CHECK ***
					if ((DateTime.Now - _lastChestOpenTime).TotalMilliseconds > CHEST_OPEN_COOLDOWN_MS)
					{
						SendOSC("/gesture/openChest");
						_lastChestOpenTime = DateTime.Now; // Reset the cooldown timer
						Console.WriteLine("\n🎁 Chest Open Detected! (Both Hands Up) - Debounce Active.");
					}
					else
					{
						// Display status while blocked by debounce
						Console.Write($"\rState: {_state.ToString().PadRight(15)} | Chest Open Debouncing... ");
					}

					// Reset counter regardless of whether the message was sent or blocked by debounce
					_bothHandsUpCount = 0;
					return;
				}
				// --- END BOTH HANDS UP DETECTION ---


				// STATE MACHINE
				switch (_state)
				{
					case GestureState.AvatarSelection:
						// Avatar Selection: Check if only ONE hand is up for selection.
						if (bothHandsUp)
						{
							// If both hands are up, reset single counts to prevent accidental selection
							_leftUpCount = 0;
							_rightUpCount = 0;
						}
						else
						{
							HandleAvatarSelection(leftUp, rightUp);
						}
						break;

					case GestureState.AwaitWave:
						HandleWave(body);
						break;

					case GestureState.DoorPointing:
						HandlePointing(body);
						break;
				}

				DetectReset(body);
			}
		}

		// =========================
		// AVATAR SELECTION
		// =========================
		static void HandleAvatarSelection(bool leftUp, bool rightUp)
		{
			// Avatar selection only uses the single-hand count
			if (_rightUpCount >= STABLE_FRAMES)
			{
				SendOSC("/avatar/select/male");
				_lastAvatarSelectTime = DateTime.Now;
				_state = GestureState.AwaitWave;
				_rightUpCount = 0;
				_leftUpCount = 0;
				Console.WriteLine("\n👤 Male Avatar Selected.");
				return;
			}
			if (_leftUpCount >= STABLE_FRAMES)
			{
				SendOSC("/avatar/select/female");
				_lastAvatarSelectTime = DateTime.Now;
				_state = GestureState.AwaitWave;
				_rightUpCount = 0;
				_leftUpCount = 0;
				Console.WriteLine("\n👤 Female Avatar Selected.");
				return;
			}
		}

		// =========================
		// WAVE DETECTION (FIXED for Horizontal Movement)
		// =========================
		static void HandleWave(Body body)
		{
			// DO NOT ALLOW WAVE TOO SOON AFTER AVATAR SELECTION
			if ((DateTime.Now - _lastAvatarSelectTime).TotalMilliseconds < WAVE_LOCKOUT_MS)
				return;

			var rh = body.Joints[JointType.HandRight].Position;
			var rShoulder = body.Joints[JointType.ShoulderRight].Position;

			// Check 1: Is the hand at a reasonable waving height (near shoulder)?
			bool nearShoulderY = Math.Abs(rh.Y - rShoulder.Y) < WAVE_PROXIMITY_Y;

			// Check 2: Is the hand forward enough to be seen (not resting behind the body)?
			bool handInFront = rh.Z < rShoulder.Z + 0.10f;

			if (!nearShoulderY || !handInFront)
			{
				// Reset tracking variables if the user is not in the correct zone
				_waveHorizontalCount = 0;
				_prevRightX = rh.X;
				return;
			}

			// --- Horizontal Movement Tracking ---
			if (_prevRightX == 0)
			{
				// Initialize the previous position on first entry to the zone
				_prevRightX = rh.X;
				return;
			}

			float deltaX = Math.Abs(rh.X - _prevRightX);

			if (deltaX > WAVE_MOVEMENT_THRESHOLD)
			{
				// We detected a significant horizontal move.
				_waveHorizontalCount++;
			}
			else
			{
				// Decay the count if the movement stops.
				_waveHorizontalCount = Math.Max(0, _waveHorizontalCount - 1);
			}

			// Update the previous position for the next frame's comparison
			_prevRightX = rh.X;

			// 5 significant horizontal swings/moves should be enough to detect a wave
			if (_waveHorizontalCount >= 5)
			{
				SendOSC("/gesture/wave");
				_state = GestureState.DoorPointing;
				_waveHorizontalCount = 0;

				// Set 10-Second Cooldown
				_lastWaveTime = DateTime.Now;

				Console.WriteLine("\n👋 Wave detected! Transitioning to DoorPointing. (10s Cooldown for all gestures started)");
			}
		}

		// =========================
		// POINT LEFT / RIGHT (Corrected Logic for Mutual Exclusion)
		// =========================
		static void HandlePointing(Body body)
		{
			var lHand = body.Joints[JointType.HandLeft].Position;
			var rHand = body.Joints[JointType.HandRight].Position;
			var lShoulder = body.Joints[JointType.ShoulderLeft].Position;
			var rShoulder = body.Joints[JointType.ShoulderRight].Position;

			if ((DateTime.Now - _lastPointTime).TotalMilliseconds < POINT_COOLDOWN_MS)
				return;

			// Prevent ANY choice if a choice is already made
			if (_isDoorChosen)
			{
				Console.Write($"\rState: {_state.ToString().PadRight(15)} | Door locked to: {_chosenDoor}. Use RESET gesture.");
				return;
			}

			bool pointingLeft =
				(lHand.X < lShoulder.X - SIDE_EXTENSION) &&
				Math.Abs(lHand.Y - lShoulder.Y) < SHOULDER_HEIGHT_TOLERANCE;

			bool pointingRight =
				(rHand.X > rShoulder.X + SIDE_EXTENSION) &&
				Math.Abs(rHand.Y - rShoulder.Y) < SHOULDER_HEIGHT_TOLERANCE;

			_pointLeftCount = pointingLeft ? _pointLeftCount + 1 : 0;
			_pointRightCount = pointingRight ? _pointRightCount + 1 : 0;

			// 1. Point Left
			if (_pointLeftCount >= POINT_STABLE_FRAMES)
			{
				SendOSC("/gesture/pointLeft");
				_isDoorChosen = true; // LOCK: A door is now chosen
				_chosenDoor = "Left";
				_pointLeftCount = 0;
				_lastPointTime = DateTime.Now;
				Console.WriteLine("\n👈 Point Left detected. Door choice is now **locked**.");
			}

			// 2. Point Right
			if (_pointRightCount >= POINT_STABLE_FRAMES)
			{
				SendOSC("/gesture/pointRight");
				_isDoorChosen = true; // LOCK: A door is now chosen
				_chosenDoor = "Right";
				_pointRightCount = 0;
				_lastPointTime = DateTime.Now;
				Console.WriteLine("\n👉 Point Right detected. Door choice is now **locked**.");
			}
		}

		// =========================
		// RESET (X Gesture)
		// =========================
		static void DetectReset(Body body)
		{
			if (IsArmsCrossed(body))
				_xPoseCount++;
			else
				_xPoseCount = 0;

			if (_xPoseCount >= RESET_STABLE_FRAMES)
			{
				TriggerReset(true); // True to send OSC
				_state = GestureState.AvatarSelection;
				_xPoseCount = 0; // Reset counter
			}
		}

		static bool IsArmsCrossed(Body body)
		{
			var joints = body.Joints;

			var leftHand = joints[JointType.HandLeft].Position;
			var rightHand = joints[JointType.HandRight].Position;
			var leftShoulder = joints[JointType.ShoulderLeft].Position;
			var rightShoulder = joints[JointType.ShoulderRight].Position;
			var spineMid = joints[JointType.SpineMid].Position;

			// Simplified X-pose check: hands are near each other, roughly centered, and in front
			bool sameHeight = Math.Abs(leftHand.Y - rightHand.Y) < 0.15f;
			bool closeHorizontally = Math.Abs(leftHand.X - rightHand.X) < 0.25f;

			// Check if hands are crossed/in the middle of the body
			bool centeredX = (Math.Min(leftHand.X, rightHand.X) > leftShoulder.X - 0.20f) &&
							 (Math.Max(leftHand.X, rightHand.X) < rightShoulder.X + 0.20f);

			bool inFront = (leftHand.Z < spineMid.Z - 0.05f) && (rightHand.Z < spineMid.Z - 0.05f);
			bool atChestLevel = (leftHand.Y < leftShoulder.Y - 0.10f) && (rightHand.Y < rightShoulder.Y - 0.10f); // A little below shoulder

			return sameHeight && closeHorizontally && centeredX && inFront && atChestLevel;
		}

		// =========================
		// OSC HELPERS
		// =========================
		static void SendOSC(string address)
		{
			try
			{
				_osc.Send(new OscMessage(address));
				Console.WriteLine("\n[OSC] " + address);
			}
			catch (Exception ex)
			{
				Console.WriteLine("OSC Send Error: " + ex.Message);
			}
		}

		static void TriggerReset(bool sendOsc)
		{
			// Only enforce cooldown if we are sending the OSC signal
			if (sendOsc && (DateTime.Now - _lastResetTime).TotalMilliseconds < RESET_COOLDOWN_MS)
				return;

			if (sendOsc)
			{
				SendOSC("/avatar/reset");
				_lastResetTime = DateTime.Now;

				// RESET CHOICE LOCKOUTS
				_isDoorChosen = false;
				_chosenDoor = ""; // Clear the chosen door tracker

				Console.WriteLine("\n🔄 RESET triggered. Pointing choice **unlocked**.");
			}

			// Also reset all pending gesture counts internally, regardless of OSC
			_rightUpCount = 0;
			_leftUpCount = 0;
			_bothHandsUpCount = 0;
			_waveHorizontalCount = 0;
			_pointLeftCount = 0;
			_pointRightCount = 0;
			_xPoseCount = 0;
		}
	}
}