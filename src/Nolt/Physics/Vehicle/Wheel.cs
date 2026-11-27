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
	public virtual void SaveBinaryState(StreamOut inStream)
	{
		inStream.Write(mSuspensionForcePoint);
		inStream.Write(mPosition);
		inStream.Write(mSuspensionDirection);
		inStream.Write(mSteeringAxis);
		inStream.Write(mWheelForward);
		inStream.Write(mWheelUp);
		inStream.Write(mSuspensionMinLength);
		inStream.Write(mSuspensionMaxLength);
		inStream.Write(mSuspensionPreloadLength);
		mSuspensionSpring.SaveBinaryState(inStream);
		inStream.Write(mRadius);
		inStream.Write(mWidth);
		inStream.Write(mEnableSuspensionForcePoint);
	}

	/// <summary>
	/// Restores the contents in binary form to inStream.
	/// </summary>
	public virtual void RestoreBinaryState(StreamIn inStream)
	{
		inStream.Read(ref mSuspensionForcePoint);
		inStream.Read(ref mPosition);
		inStream.Read(ref mSuspensionDirection);
		inStream.Read(ref mSteeringAxis);
		inStream.Read(ref mWheelForward);
		inStream.Read(ref mWheelUp);
		inStream.Read(ref mSuspensionMinLength);
		inStream.Read(ref mSuspensionMaxLength);
		inStream.Read(ref mSuspensionPreloadLength);
		mSuspensionSpring.RestoreBinaryState(inStream);
		inStream.Read(ref mRadius);
		inStream.Read(ref mWidth);
		inStream.Read(ref mEnableSuspensionForcePoint);
	}

	/// <summary>
	/// Attachment point of wheel suspension in local space of the body
	/// </summary>
	[Serialize(1)]
	public Vec3 mPosition = new Vec3(0, 0, 0);

	/// <summary>
	/// Where tire forces (suspension and traction) are applied, in local space of the body. A good default is the center of the wheel in its neutral pose. See mEnableSuspensionForcePoint.
	/// </summary>
	[Serialize(0)]
	public Vec3 mSuspensionForcePoint = new Vec3(0, 0, 0);

	/// <summary>
	/// Direction of the suspension in local space of the body, should point down
	/// </summary>
	[Serialize(2)]
	public Vec3 mSuspensionDirection = new Vec3(0, -1, 0);

	/// <summary>
	/// Direction of the steering axis in local space of the body, should point up (e.g. for a bike would be -mSuspensionDirection)
	/// </summary>
	[Serialize(3)]
	public Vec3 mSteeringAxis = new Vec3(0, 1, 0);

	/// <summary>
	/// Up direction when the wheel is in the neutral steering position (usually VehicleConstraintSettings::mUp but can be used to give the wheel camber or for a bike would be -mSuspensionDirection)
	/// </summary>
	[Serialize(5)]
	public Vec3 mWheelUp = new Vec3(0, 1, 0);

	/// <summary>
	/// Forward direction when the wheel is in the neutral steering position (usually VehicleConstraintSettings::mForward but can be used to give the wheel toe, does not need to be perpendicular to mWheelUp)
	/// </summary>
	[Serialize(4)]
	public Vec3 mWheelForward = new Vec3(0, 0, 1);

	/// <summary>
	/// How long the suspension is in max raised position relative to the attachment point (m)
	/// </summary>
	[Serialize(6)]
	public float mSuspensionMinLength = 0.3f;

	/// <summary>
	/// How long the suspension is in max droop position relative to the attachment point (m)
	/// </summary>
	[Serialize(7)]
	public float mSuspensionMaxLength = 0.5f;

	/// <summary>
	/// The natural length (m) of the suspension spring is defined as mSuspensionMaxLength + mSuspensionPreloadLength. Can be used to preload the suspension as the spring is compressed by mSuspensionPreloadLength when the suspension is in max droop position. Note that this means when the vehicle touches the ground there is a discontinuity so it will also make the vehicle more bouncy as we're updating with discrete time steps.
	/// </summary>
	[Serialize(8)]
	public float mSuspensionPreloadLength = 0.0f;

	/// <summary>
	/// Settings for the suspension spring
	/// </summary>
	// Renaming attributes to stay compatible with old versions of the library (source lines 25 and 26)
	[SerializeMember(9, nameof(SpringSettings.mMode), "mSuspensionSpringMode"), SerializeMember(10, nameof(SpringSettings.mFrequency), "mSuspensionFrequency"), SerializeMember(11, nameof(SpringSettings.mDamping), "mSuspensionDamping")]
	public SpringSettings mSuspensionSpring = new SpringSettings(ESpringMode.FrequencyAndDamping, 1.5f, 0.5f);

	/// <summary>
	/// Radius of the wheel (m)
	/// </summary>
	[Serialize(12)]
	public float mRadius = 0.3f;

	/// <summary>
	/// Width of the wheel (m)
	/// </summary>
	[Serialize(13)]
	public float mWidth = 0.1f;

	/// <summary>
	/// Enables mSuspensionForcePoint, if disabled, the forces are applied at the collision contact point. This leads to a more accurate simulation when interacting with dynamic objects but makes the vehicle less stable. When setting this to true, all forces will be applied to a fixed point on the vehicle body.
	/// </summary>
	[Serialize(14)]
	public bool mEnableSuspensionForcePoint = false;
}

/// <summary>
/// Base class for runtime data for a wheel, each VehicleController can implement a derived class of this
/// </summary>
public class Wheel
{
	/// <summary>
	/// Constructor / destructor
	/// </summary>
	public Wheel(WheelSettings inSettings)
	{
		mSettings = inSettings;
		mSuspensionLength = inSettings.mSuspensionMaxLength;

		JPH.Assert(inSettings.mSuspensionDirection.IsNormalized());
		JPH.Assert(inSettings.mSteeringAxis.IsNormalized());
		JPH.Assert(inSettings.mWheelForward.IsNormalized());
		JPH.Assert(inSettings.mWheelUp.IsNormalized());
		JPH.Assert(inSettings.mSuspensionMinLength >= 0.0f);
		JPH.Assert(inSettings.mSuspensionMaxLength >= inSettings.mSuspensionMinLength);
		JPH.Assert(inSettings.mSuspensionPreloadLength >= 0.0f);
		JPH.Assert(inSettings.mSuspensionSpring.mFrequency > 0.0f);
		JPH.Assert(inSettings.mSuspensionSpring.mDamping >= 0.0f);
		JPH.Assert(inSettings.mRadius > 0.0f);
		JPH.Assert(inSettings.mWidth >= 0.0f);
	}

	/// <summary>
	/// Get settings for the wheel
	/// </summary>
	public WheelSettings GetSettings()
	{
		return mSettings;
	}

	/// <summary>
	/// Get the angular velocity (rad/s) for this wheel, note that positive means the wheel is rotating such that the car moves forward
	/// </summary>
	public float GetAngularVelocity()
	{
		return mAngularVelocity;
	}

	/// <summary>
	/// Update the angular velocity (rad/s)
	/// </summary>
	public void SetAngularVelocity(float inVel)
	{
		mAngularVelocity = inVel;
	}

	/// <summary>
	/// Get the current rotation angle of the wheel in radians [0, 2 pi]
	/// </summary>
	public float GetRotationAngle()
	{
		return mAngle;
	}

	/// <summary>
	/// Set the current rotation angle of the wheel in radians [0, 2 pi]
	/// </summary>
	public void SetRotationAngle(float inAngle)
	{
		mAngle = inAngle;
	}

	/// <summary>
	/// Get the current steer angle of the wheel in radians [-pi, pi], positive is to the left
	/// </summary>
	public float GetSteerAngle()
	{
		return mSteerAngle;
	}

	/// <summary>
	/// Set the current steer angle of the wheel in radians [-pi, pi]
	/// </summary>
	public void SetSteerAngle(float inAngle)
	{
		mSteerAngle = inAngle;
	}

	/// <summary>
	/// Returns true if the wheel is touching an object
	/// </summary>
	public bool HasContact()
	{
		return !mContactBodyID.IsInvalid();
	}

	/// <summary>
	/// Returns the body ID of the body that this wheel is touching
	/// </summary>
	public BodyID GetContactBodyID()
	{
		return mContactBodyID;
	}

	/// <summary>
	/// Returns the sub shape ID where we're contacting the body
	/// </summary>
	public SubShapeID GetContactSubShapeID()
	{
		return mContactSubShapeID;
	}

	/// <summary>
	/// Returns the current contact position in world space (note by the time you call this the vehicle has moved)
	/// </summary>
	public RVec3 GetContactPosition()
	{
		JPH.Assert(HasContact());
		return mContactPosition;
	}

	/// <summary>
	/// Velocity of the contact point (m / s, not relative to the wheel but in world space)
	/// </summary>
	public Vec3 GetContactPointVelocity()
	{
		JPH.Assert(HasContact());
		return mContactPointVelocity;
	}

	/// <summary>
	/// Returns the current contact normal in world space (note by the time you call this the vehicle has moved)
	/// </summary>
	public Vec3 GetContactNormal()
	{
		JPH.Assert(HasContact());
		return mContactNormal;
	}

	/// <summary>
	/// Returns longitudinal direction (direction along the wheel relative to floor) in world space (note by the time you call this the vehicle has moved)
	/// </summary>
	public Vec3 GetContactLongitudinal()
	{
		JPH.Assert(HasContact());
		return mContactLongitudinal;
	}

	/// <summary>
	/// Returns lateral direction (sideways direction) in world space (note by the time you call this the vehicle has moved)
	/// </summary>
	public Vec3 GetContactLateral()
	{
		JPH.Assert(HasContact());
		return mContactLateral;
	}

	/// <summary>
	/// Get the length of the suspension for a wheel (m) relative to the suspension attachment point (hard point)
	/// </summary>
	public float GetSuspensionLength()
	{
		return mSuspensionLength;
	}

	/// <summary>
	/// Check if the suspension hit its upper limit
	/// </summary>
	public bool HasHitHardPoint()
	{
		return mSuspensionMaxUpPart.IsActive();
	}

	/// <summary>
	/// Get the total impulse (N s) that was applied by the suspension
	/// </summary>
	public float GetSuspensionLambda()
	{
		return mSuspensionPart.GetTotalLambda() + mSuspensionMaxUpPart.GetTotalLambda();
	}

	/// <summary>
	/// Get total impulse (N s) applied along the forward direction of the wheel
	/// </summary>
	public float GetLongitudinalLambda()
	{
		return mLongitudinalPart.GetTotalLambda();
	}

	/// <summary>
	/// Get total impulse (N s) applied along the sideways direction of the wheel
	/// </summary>
	public float GetLateralLambda()
	{
		return mLateralPart.GetTotalLambda();
	}

	/// <summary>
	/// Internal function that should only be called by the controller. Used to apply impulses in the forward direction of the vehicle.
	/// </summary>
	public bool SolveLongitudinalConstraintPart(VehicleConstraint inConstraint, float inMinImpulse, float inMaxImpulse)
	{
		return mLongitudinalPart.SolveVelocityConstraint(inConstraint.GetVehicleBody(), mContactBody, -mContactLongitudinal, inMinImpulse, inMaxImpulse);
	}

	/// <summary>
	/// Internal function that should only be called by the controller. Used to apply impulses in the sideways direction of the vehicle.
	/// </summary>
	public bool SolveLateralConstraintPart(VehicleConstraint inConstraint, float inMinImpulse, float inMaxImpulse)
	{
		return mLateralPart.SolveVelocityConstraint(inConstraint.GetVehicleBody(), mContactBody, -mContactLateral, inMinImpulse, inMaxImpulse);
	}

	/// <summary>
	/// Configuration settings for this wheel
	/// </summary>
	internal WheelSettings mSettings;

	/// <summary>
	/// ID of body for ground
	/// </summary>
	internal BodyID mContactBodyID = new BodyID();

	/// <summary>
	/// Sub shape ID for ground
	/// </summary>
	internal SubShapeID mContactSubShapeID;

	/// <summary>
	/// Body for ground
	/// </summary>
	internal Body? mContactBody = null;

	/// <summary>
	/// Current length of the suspension
	/// </summary>
	internal float mSuspensionLength;

	/// <summary>
	/// Position of the contact point between wheel and ground
	/// </summary>
	internal RVec3 mContactPosition;

	/// <summary>
	/// Velocity of the contact point (m / s, not relative to the wheel but in world space)
	/// </summary>
	internal Vec3 mContactPointVelocity;

	/// <summary>
	/// Normal of the contact point between wheel and ground
	/// </summary>
	internal Vec3 mContactNormal;

	/// <summary>
	/// Vector perpendicular to normal in the forward direction
	/// </summary>
	internal Vec3 mContactLongitudinal;

	/// <summary>
	/// Vector perpendicular to normal and longitudinal direction in the right direction
	/// </summary>
	internal Vec3 mContactLateral;

	/// <summary>
	/// Constant for the contact plane of the axle, defined as ContactNormal . (WorldSpaceSuspensionPoint + SuspensionLength * WorldSpaceSuspensionDirection)
	/// </summary>
	internal Real mAxlePlaneConstant;

	/// <summary>
	/// Amount of impulse applied to the suspension from the anti-rollbars
	/// </summary>
	internal float mAntiRollBarImpulse = 0.0f;

	/// <summary>
	/// Rotation around the suspension direction, positive is to the left
	/// </summary>
	internal float mSteerAngle = 0.0f;

	/// <summary>
	/// Rotation speed of wheel, positive when the wheels cause the vehicle to move forwards (rad/s)
	/// </summary>
	internal float mAngularVelocity = 0.0f;

	/// <summary>
	/// Current rotation of the wheel (rad, [0, 2 pi])
	/// </summary>
	internal float mAngle = 0.0f;

	/// <summary>
	/// Controls movement up/down along the contact normal
	/// </summary>
	internal AxisConstraintPart mSuspensionPart;

	/// <summary>
	/// Adds a hard limit when reaching the minimal suspension length
	/// </summary>
	internal AxisConstraintPart mSuspensionMaxUpPart;

	/// <summary>
	/// Controls movement forward/backward
	/// </summary>
	internal AxisConstraintPart mLongitudinalPart;

	/// <summary>
	/// Controls movement sideways (slip)
	/// </summary>
	internal AxisConstraintPart mLateralPart;
}

// using Wheels = Array<Wheel *>;
