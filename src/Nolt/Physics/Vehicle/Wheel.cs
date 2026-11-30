// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// class VehicleConstraint;

/// <summary>
/// Base class for wheel settings, each VehicleController can implement a derived class of this
/// </summary>
public class WheelSettings : SerializableObject
{
	/// <summary>
	/// Saves the contents in binary form to inStream.
	/// </summary>
	public virtual void SaveBinaryState(StreamOut stream)
	{
		stream.Write(SuspensionForcePoint);
		stream.Write(Position);
		stream.Write(SuspensionDirection);
		stream.Write(SteeringAxis);
		stream.Write(WheelForward);
		stream.Write(WheelUp);
		stream.Write(SuspensionMinLength);
		stream.Write(SuspensionMaxLength);
		stream.Write(SuspensionPreloadLength);
		SuspensionSpring.SaveBinaryState(stream);
		stream.Write(Radius);
		stream.Write(Width);
		stream.Write(EnableSuspensionForcePoint);
	}

	/// <summary>
	/// Restores the contents in binary form to inStream.
	/// </summary>
	public virtual void RestoreBinaryState(StreamIn stream)
	{
		stream.Read(ref SuspensionForcePoint);
		stream.Read(ref Position);
		stream.Read(ref SuspensionDirection);
		stream.Read(ref SteeringAxis);
		stream.Read(ref WheelForward);
		stream.Read(ref WheelUp);
		stream.Read(ref SuspensionMinLength);
		stream.Read(ref SuspensionMaxLength);
		stream.Read(ref SuspensionPreloadLength);
		SuspensionSpring.RestoreBinaryState(stream);
		stream.Read(ref Radius);
		stream.Read(ref Width);
		stream.Read(ref EnableSuspensionForcePoint);
	}

	/// <summary>
	/// Attachment point of wheel suspension in local space of the body
	/// </summary>
	[Serialize(1, "mPosition")]
	public Vec3 Position = new(0, 0, 0);

	/// <summary>
	/// Where tire forces (suspension and traction) are applied, in local space of the body. A good default is the center of the wheel in its neutral pose. See mEnableSuspensionForcePoint.
	/// </summary>
	[Serialize(0, "mSuspensionForcePoint")]
	public Vec3 SuspensionForcePoint = new(0, 0, 0);

	/// <summary>
	/// Direction of the suspension in local space of the body, should point down
	/// </summary>
	[Serialize(2, "mSuspensionDirection")]
	public Vec3 SuspensionDirection = new(0, -1, 0);

	/// <summary>
	/// Direction of the steering axis in local space of the body, should point up (e.g. for a bike would be -mSuspensionDirection)
	/// </summary>
	[Serialize(3, "mSteeringAxis")]
	public Vec3 SteeringAxis = new(0, 1, 0);

	/// <summary>
	/// Up direction when the wheel is in the neutral steering position (usually VehicleConstraintSettings::mUp but can be used to give the wheel camber or for a bike would be -mSuspensionDirection)
	/// </summary>
	[Serialize(5, "mWheelUp")]
	public Vec3 WheelUp = new(0, 1, 0);

	/// <summary>
	/// Forward direction when the wheel is in the neutral steering position (usually VehicleConstraintSettings::mForward but can be used to give the wheel toe, does not need to be perpendicular to mWheelUp)
	/// </summary>
	[Serialize(4, "mWheelForward")]
	public Vec3 WheelForward = new(0, 0, 1);

	/// <summary>
	/// How long the suspension is in max raised position relative to the attachment point (m)
	/// </summary>
	[Serialize(6, "mSuspensionMinLength")]
	public float SuspensionMinLength = 0.3f;

	/// <summary>
	/// How long the suspension is in max droop position relative to the attachment point (m)
	/// </summary>
	[Serialize(7, "mSuspensionMaxLength")]
	public float SuspensionMaxLength = 0.5f;

	/// <summary>
	/// The natural length (m) of the suspension spring is defined as mSuspensionMaxLength + mSuspensionPreloadLength. Can be used to preload the suspension as the spring is compressed by mSuspensionPreloadLength when the suspension is in max droop position. Note that this means when the vehicle touches the ground there is a discontinuity so it will also make the vehicle more bouncy as we're updating with discrete time steps.
	/// </summary>
	[Serialize(8, "mSuspensionPreloadLength")]
	public float SuspensionPreloadLength = 0.0f;

	/// <summary>
	/// Settings for the suspension spring
	/// </summary>
	// Renaming attributes to stay compatible with old versions of the library (source lines 25 and 26)
	[SerializeMember(9, nameof(SpringSettings.Mode), "mSuspensionSpringMode"), SerializeMember(10, nameof(SpringSettings.Frequency), "mSuspensionFrequency"), SerializeMember(11, nameof(SpringSettings.Damping), "mSuspensionDamping")]
	public SpringSettings SuspensionSpring = new(SpringMode.FrequencyAndDamping, 1.5f, 0.5f);

	/// <summary>
	/// Radius of the wheel (m)
	/// </summary>
	[Serialize(12, "mRadius")]
	public float Radius = 0.3f;

	/// <summary>
	/// Width of the wheel (m)
	/// </summary>
	[Serialize(13, "mWidth")]
	public float Width = 0.1f;

	/// <summary>
	/// Enables mSuspensionForcePoint, if disabled, the forces are applied at the collision contact point. This leads to a more accurate simulation when interacting with dynamic objects but makes the vehicle less stable. When setting this to true, all forces will be applied to a fixed point on the vehicle body.
	/// </summary>
	[Serialize(14, "mEnableSuspensionForcePoint")]
	public bool EnableSuspensionForcePoint = false;
}

/// <summary>
/// Base class for runtime data for a wheel, each VehicleController can implement a derived class of this
/// </summary>
public class Wheel
{
	/// <summary>
	/// Constructor / destructor
	/// </summary>
	public Wheel(WheelSettings settings)
	{
		_settings = settings;
		_suspensionLength = settings.SuspensionMaxLength;

		JPH.Assert(settings.SuspensionDirection.IsNormalized());
		JPH.Assert(settings.SteeringAxis.IsNormalized());
		JPH.Assert(settings.WheelForward.IsNormalized());
		JPH.Assert(settings.WheelUp.IsNormalized());
		JPH.Assert(settings.SuspensionMinLength >= 0.0f);
		JPH.Assert(settings.SuspensionMaxLength >= settings.SuspensionMinLength);
		JPH.Assert(settings.SuspensionPreloadLength >= 0.0f);
		JPH.Assert(settings.SuspensionSpring.Frequency > 0.0f);
		JPH.Assert(settings.SuspensionSpring.Damping >= 0.0f);
		JPH.Assert(settings.Radius > 0.0f);
		JPH.Assert(settings.Width >= 0.0f);
	}

	/// <summary>
	/// Get settings for the wheel
	/// </summary>
	public WheelSettings GetSettings() => _settings;

	/// <summary>
	/// Get the angular velocity (rad/s) for this wheel, note that positive means the wheel is rotating such that the car moves forward
	/// </summary>
	public float GetAngularVelocity() => _angularVelocity;

	/// <summary>
	/// Update the angular velocity (rad/s)
	/// </summary>
	public void SetAngularVelocity(float vel) => _angularVelocity = vel;

	/// <summary>
	/// Get the current rotation angle of the wheel in radians [0, 2 pi]
	/// </summary>
	public float GetRotationAngle() => _angle;

	/// <summary>
	/// Set the current rotation angle of the wheel in radians [0, 2 pi]
	/// </summary>
	public void SetRotationAngle(float angle) => _angle = angle;

	/// <summary>
	/// Get the current steer angle of the wheel in radians [-pi, pi], positive is to the left
	/// </summary>
	public float GetSteerAngle() => _steerAngle;

	/// <summary>
	/// Set the current steer angle of the wheel in radians [-pi, pi]
	/// </summary>
	public void SetSteerAngle(float angle) => _steerAngle = angle;

	/// <summary>
	/// Returns true if the wheel is touching an object
	/// </summary>
	public bool HasContact() => !_contactBodyID.IsInvalid();

	/// <summary>
	/// Returns the body ID of the body that this wheel is touching
	/// </summary>
	public BodyID GetContactBodyID() => _contactBodyID;

	/// <summary>
	/// Returns the sub shape ID where we're contacting the body
	/// </summary>
	public SubShapeID GetContactSubShapeID() => _contactSubShapeID;

	/// <summary>
	/// Returns the current contact position in world space (note by the time you call this the vehicle has moved)
	/// </summary>
	public RVec3 GetContactPosition()
	{
		JPH.Assert(HasContact());
		return _contactPosition;
	}

	/// <summary>
	/// Velocity of the contact point (m / s, not relative to the wheel but in world space)
	/// </summary>
	public Vec3 GetContactPointVelocity()
	{
		JPH.Assert(HasContact());
		return _contactPointVelocity;
	}

	/// <summary>
	/// Returns the current contact normal in world space (note by the time you call this the vehicle has moved)
	/// </summary>
	public Vec3 GetContactNormal()
	{
		JPH.Assert(HasContact());
		return _contactNormal;
	}

	/// <summary>
	/// Returns longitudinal direction (direction along the wheel relative to floor) in world space (note by the time you call this the vehicle has moved)
	/// </summary>
	public Vec3 GetContactLongitudinal()
	{
		JPH.Assert(HasContact());
		return _contactLongitudinal;
	}

	/// <summary>
	/// Returns lateral direction (sideways direction) in world space (note by the time you call this the vehicle has moved)
	/// </summary>
	public Vec3 GetContactLateral()
	{
		JPH.Assert(HasContact());
		return _contactLateral;
	}

	/// <summary>
	/// Get the length of the suspension for a wheel (m) relative to the suspension attachment point (hard point)
	/// </summary>
	public float GetSuspensionLength() => _suspensionLength;

	/// <summary>
	/// Check if the suspension hit its upper limit
	/// </summary>
	public bool HasHitHardPoint() => _suspensionMaxUpPart.IsActive();

	/// <summary>
	/// Get the total impulse (N s) that was applied by the suspension
	/// </summary>
	public float GetSuspensionLambda() => _suspensionPart.GetTotalLambda() + _suspensionMaxUpPart.GetTotalLambda();

	/// <summary>
	/// Get total impulse (N s) applied along the forward direction of the wheel
	/// </summary>
	public float GetLongitudinalLambda() => _longitudinalPart.GetTotalLambda();

	/// <summary>
	/// Get total impulse (N s) applied along the sideways direction of the wheel
	/// </summary>
	public float GetLateralLambda() => _lateralPart.GetTotalLambda();

	/// <summary>
	/// Internal function that should only be called by the controller. Used to apply impulses in the forward direction of the vehicle.
	/// </summary>
	public bool SolveLongitudinalConstraintPart(VehicleConstraint constraint, float minImpulse, float maxImpulse) => _longitudinalPart.SolveVelocityConstraint(constraint.GetVehicleBody(), _contactBody, -_contactLongitudinal, minImpulse, maxImpulse);

	/// <summary>
	/// Internal function that should only be called by the controller. Used to apply impulses in the sideways direction of the vehicle.
	/// </summary>
	public bool SolveLateralConstraintPart(VehicleConstraint constraint, float minImpulse, float maxImpulse) => _lateralPart.SolveVelocityConstraint(constraint.GetVehicleBody(), _contactBody, -_contactLateral, minImpulse, maxImpulse);

	/// <summary>
	/// Configuration settings for this wheel
	/// </summary>
	internal WheelSettings _settings;

	/// <summary>
	/// ID of body for ground
	/// </summary>
	internal BodyID _contactBodyID = new();

	/// <summary>
	/// Sub shape ID for ground
	/// </summary>
	internal SubShapeID _contactSubShapeID;

	/// <summary>
	/// Body for ground
	/// </summary>
	internal Body? _contactBody = null;

	/// <summary>
	/// Current length of the suspension
	/// </summary>
	internal float _suspensionLength;

	/// <summary>
	/// Position of the contact point between wheel and ground
	/// </summary>
	internal RVec3 _contactPosition;

	/// <summary>
	/// Velocity of the contact point (m / s, not relative to the wheel but in world space)
	/// </summary>
	internal Vec3 _contactPointVelocity;

	/// <summary>
	/// Normal of the contact point between wheel and ground
	/// </summary>
	internal Vec3 _contactNormal;

	/// <summary>
	/// Vector perpendicular to normal in the forward direction
	/// </summary>
	internal Vec3 _contactLongitudinal;

	/// <summary>
	/// Vector perpendicular to normal and longitudinal direction in the right direction
	/// </summary>
	internal Vec3 _contactLateral;

	/// <summary>
	/// Constant for the contact plane of the axle, defined as ContactNormal . (WorldSpaceSuspensionPoint + SuspensionLength * WorldSpaceSuspensionDirection)
	/// </summary>
	internal Real _axlePlaneConstant;

	/// <summary>
	/// Amount of impulse applied to the suspension from the anti-rollbars
	/// </summary>
	internal float _antiRollBarImpulse = 0.0f;

	/// <summary>
	/// Rotation around the suspension direction, positive is to the left
	/// </summary>
	internal float _steerAngle = 0.0f;

	/// <summary>
	/// Rotation speed of wheel, positive when the wheels cause the vehicle to move forwards (rad/s)
	/// </summary>
	internal float _angularVelocity = 0.0f;

	/// <summary>
	/// Current rotation of the wheel (rad, [0, 2 pi])
	/// </summary>
	internal float _angle = 0.0f;

	/// <summary>
	/// Controls movement up/down along the contact normal
	/// </summary>
	internal AxisConstraintPart _suspensionPart;

	/// <summary>
	/// Adds a hard limit when reaching the minimal suspension length
	/// </summary>
	internal AxisConstraintPart _suspensionMaxUpPart;

	/// <summary>
	/// Controls movement forward/backward
	/// </summary>
	internal AxisConstraintPart _longitudinalPart;

	/// <summary>
	/// Controls movement sideways (slip)
	/// </summary>
	internal AxisConstraintPart _lateralPart;
}

// using Wheels = Array<Wheel *>;
