// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

// using namespace literals;

/// <summary>
/// Pulley constraint settings, used to create a pulley constraint.
/// A pulley connects two bodies via two fixed world points to each other similar to a distance constraint.
/// We define Length1 = |BodyPoint1 - FixedPoint1| where Body1 is a point on body 1 in world space and FixedPoint1 a fixed point in world space
/// Length2 = |BodyPoint2 - FixedPoint2|
/// The constraint keeps the two line segments constrained so that
/// MinDistance &lt;= Length1 + Ratio * Length2 &lt;= MaxDistance
/// </summary>
public sealed class PulleyConstraintSettings : TwoBodyConstraintSettings
{
	// See: ConstraintSettings::SaveBinaryState
	// virtual void SaveBinaryState(StreamOut &inStream) const override;
	// void PulleyConstraintSettings::SaveBinaryState(StreamOut &inStream) const
	// {
	// 	ConstraintSettings::SaveBinaryState(inStream);
	//
	// 	inStream.Write(mSpace);
	// 	inStream.Write(mBodyPoint1);
	// 	inStream.Write(mFixedPoint1);
	// 	inStream.Write(mBodyPoint2);
	// 	inStream.Write(mFixedPoint2);
	// 	inStream.Write(mRatio);
	// 	inStream.Write(mMinLength);
	// 	inStream.Write(mMaxLength);
	// }

	/// <summary>
	/// Create an instance of this constraint
	/// </summary>
	public override TwoBodyConstraint Create(Body body1, Body body2) => new PulleyConstraint(body1, body2, this);

	/// <summary>
	/// This determines in which space the constraint is setup, specified properties below should be in the specified space
	/// </summary>
	[Serialize(0)]
	public EConstraintSpace mSpace = EConstraintSpace.WorldSpace;

	/// <summary>
	/// Body 1 constraint attachment point (space determined by mSpace).
	/// </summary>
	[Serialize(1)]
	public RVec3 mBodyPoint1 = RVec3.sZero();

	/// <summary>
	/// Fixed world point to which body 1 is connected (always world space)
	/// </summary>
	[Serialize(2)]
	public RVec3 mFixedPoint1 = RVec3.sZero();

	/// <summary>
	/// Body 2 constraint attachment point (space determined by mSpace)
	/// </summary>
	[Serialize(3)]
	public RVec3 mBodyPoint2 = RVec3.sZero();

	/// <summary>
	/// Fixed world point to which body 2 is connected (always world space)
	/// </summary>
	[Serialize(4)]
	public RVec3 mFixedPoint2 = RVec3.sZero();

	/// <summary>
	/// Ratio between the two line segments (see formula above), can be used to create a block and tackle
	/// </summary>
	[Serialize(5)]
	public float mRatio = 1.0f;

	/// <summary>
	/// The minimum length of the line segments (see formula above), use -1 to calculate the length based on the positions of the objects when the constraint is created.
	/// </summary>
	[Serialize(6)]
	public float mMinLength = 0.0f;

	/// <summary>
	/// The maximum length of the line segments (see formula above), use -1 to calculate the length based on the positions of the objects when the constraint is created.
	/// </summary>
	[Serialize(7)]
	public float mMaxLength = -1.0f;

	// See: ConstraintSettings::RestoreBinaryState
	// protected override void RestoreBinaryState(StreamIn &inStream);
	// void PulleyConstraintSettings::RestoreBinaryState(StreamIn &inStream)
	// {
	// 	ConstraintSettings::RestoreBinaryState(inStream);
	//
	// 	inStream.Read(mSpace);
	// 	inStream.Read(mBodyPoint1);
	// 	inStream.Read(mFixedPoint1);
	// 	inStream.Read(mBodyPoint2);
	// 	inStream.Read(mFixedPoint2);
	// 	inStream.Read(mRatio);
	// 	inStream.Read(mMinLength);
	// 	inStream.Read(mMaxLength);
	// }
}

/// <summary>
/// A pulley constraint.
/// </summary>
public sealed class PulleyConstraint : TwoBodyConstraint
{
	/// <summary>
	/// Construct pulley constraint
	/// </summary>
	public PulleyConstraint(Body body1, Body body2, PulleyConstraintSettings settings) : base(body1, body2, settings)
	{
		mFixedPosition1 = settings.mFixedPoint1;
		mFixedPosition2 = settings.mFixedPoint2;
		mRatio = settings.mRatio;
		mMinLength = settings.mMinLength;
		mMaxLength = settings.mMaxLength;

		if (settings.mSpace == EConstraintSpace.WorldSpace)
		{
			// If all properties were specified in world space, take them to local space now
			mLocalSpacePosition1 = (Vec3)(body1.GetInverseCenterOfMassTransform() * settings.mBodyPoint1);
			mLocalSpacePosition2 = (Vec3)(body2.GetInverseCenterOfMassTransform() * settings.mBodyPoint2);
			mWorldSpacePosition1 = settings.mBodyPoint1;
			mWorldSpacePosition2 = settings.mBodyPoint2;
		}
		else
		{
			// If properties were specified in local space, we need to calculate world space positions
			mLocalSpacePosition1 = (Vec3)settings.mBodyPoint1;
			mLocalSpacePosition2 = (Vec3)settings.mBodyPoint2;
			mWorldSpacePosition1 = body1.GetCenterOfMassTransform() * settings.mBodyPoint1;
			mWorldSpacePosition2 = body2.GetCenterOfMassTransform() * settings.mBodyPoint2;
		}

		// Calculate min/max length if it was not provided
		float current_length = GetCurrentLength();
		if (mMinLength < 0.0f)
			mMinLength = current_length;
		if (mMaxLength < 0.0f)
			mMaxLength = current_length;

		// Initialize the normals to a likely valid axis in case the fixed points overlap with the attachment points (most likely the fixed points are above both bodies)
		mWorldSpaceNormal1 = mWorldSpaceNormal2 = -Vec3.sAxisY();
	}

	// Generic interface of a constraint
	public override EConstraintSubType GetSubType() => EConstraintSubType.Pulley;

	public override void NotifyShapeChanged(in BodyID bodyID, Vec3Arg deltaCOM)
	{
		if (mBody1.GetID() == bodyID)
			mLocalSpacePosition1 -= deltaCOM;
		else if (mBody2.GetID() == bodyID)
			mLocalSpacePosition2 -= deltaCOM;
	}

	public override void SetupVelocityConstraint(float deltaTime)
	{
		// Determine if the constraint is active
		float current_length = CalculatePositionsNormalsAndLength();
		bool min_length_violation = current_length <= mMinLength;
		bool max_length_violation = current_length >= mMaxLength;
		if (min_length_violation || max_length_violation)
		{
			// Determine max lambda based on if the length is too big or small
			mMinLambda = max_length_violation? -FLT_MAX : 0.0f;
			mMaxLambda = min_length_violation? FLT_MAX : 0.0f;

			CalculateConstraintProperties();
		}
		else
			mIndependentAxisConstraintPart.Deactivate();
	}

	public override void ResetWarmStart() => mIndependentAxisConstraintPart.Deactivate();

	public override void WarmStartVelocityConstraint(float warmStartImpulseRatio) => mIndependentAxisConstraintPart.WarmStart(ref mBody1, ref mBody2, mWorldSpaceNormal1, mWorldSpaceNormal2, mRatio, warmStartImpulseRatio);

	public override bool SolveVelocityConstraint(float deltaTime)
	{
		if (mIndependentAxisConstraintPart.IsActive())
			return mIndependentAxisConstraintPart.SolveVelocityConstraint(ref mBody1, ref mBody2, mWorldSpaceNormal1, mWorldSpaceNormal2, mRatio, mMinLambda, mMaxLambda);
		else
			return false;
	}

	public override bool SolvePositionConstraint(float deltaTime, float baumgarte)
	{
		// Calculate new length (bodies may have changed)
		float current_length = CalculatePositionsNormalsAndLength();

		float position_error = 0.0f;
		if (current_length < mMinLength)
			position_error = current_length - mMinLength;
		else if (current_length > mMaxLength)
			position_error = current_length - mMaxLength;

		if (position_error != 0.0f)
		{
			// Update constraint properties (bodies may have moved)
			CalculateConstraintProperties();

			return mIndependentAxisConstraintPart.SolvePositionConstraint(ref mBody1, ref mBody2, mWorldSpaceNormal1, mWorldSpaceNormal2, mRatio, position_error, baumgarte);
		}

		return false;
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer renderer)
	{
		// Color according to length vs min/max length
		float current_length = GetCurrentLength();
		Color color = Color.sGreen;
		if (current_length < mMinLength)
			color = Color.sYellow;
		else if (current_length > mMaxLength)
			color = Color.sRed;

		// Draw constraint
		renderer.DrawLine(mWorldSpacePosition1, mFixedPosition1, color);
		renderer.DrawLine(mFixedPosition1, mFixedPosition2, color);
		renderer.DrawLine(mFixedPosition2, mWorldSpacePosition2, color);

		// Draw current length
		renderer.DrawText3D((Real)0.5 * (mFixedPosition1 + mFixedPosition2), string.Create(CultureInfo.InvariantCulture, $"{(double)current_length:F2}")); // 0.5_r
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		mIndependentAxisConstraintPart.SaveState(stream);
		stream.Write(mWorldSpaceNormal1); // When distance to fixed point = 0, the normal is used from last frame so we need to store it
		stream.Write(mWorldSpaceNormal2);
	}

	public override void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		mIndependentAxisConstraintPart.RestoreState(stream);
		stream.Read(ref mWorldSpaceNormal1);
		stream.Read(ref mWorldSpaceNormal2);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		PulleyConstraintSettings settings = new();
		ToConstraintSettings(settings);
		settings.mSpace = EConstraintSpace.LocalToBodyCOM;
		settings.mBodyPoint1 = (RVec3)mLocalSpacePosition1;
		settings.mFixedPoint1 = mFixedPosition1;
		settings.mBodyPoint2 = (RVec3)mLocalSpacePosition2;
		settings.mFixedPoint2 = mFixedPosition2;
		settings.mRatio = mRatio;
		settings.mMinLength = mMinLength;
		settings.mMaxLength = mMaxLength;
		return settings;
	}

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix() => Mat44.sTranslation(mLocalSpacePosition1);
	public override Mat44 GetConstraintToBody2Matrix() => Mat44.sTranslation(mLocalSpacePosition2);  // Note: Incorrect rotation as we don't track the original rotation difference, should not matter though as the constraint is not limiting rotation.

	/// <summary>
	/// Update the minimum and maximum length for the constraint
	/// </summary>
	public void SetLength(float minLength, float maxLength) { JPH.Assert(minLength >= 0.0f && minLength <= maxLength); mMinLength = minLength; mMaxLength = maxLength; }
	public float GetMinLength() => mMinLength;
	public float GetMaxLength() => mMaxLength;

	/// <summary>
	/// Get the current length of both segments (multiplied by the ratio for segment 2)
	/// </summary>
	public float GetCurrentLength() => ((Vec3)(mWorldSpacePosition1 - mFixedPosition1)).Length() + mRatio * ((Vec3)(mWorldSpacePosition2 - mFixedPosition2)).Length();

	/// <summary>
	/// @name Get Lagrange multiplier from last physics update (the linear impulse applied to satisfy the constraint)
	/// </summary>
	public float GetTotalLambdaPosition() => mIndependentAxisConstraintPart.GetTotalLambda();

	// Calculates world positions and normals and returns current length
	private float CalculatePositionsNormalsAndLength()
	{
		// Update world space positions (the bodies may have moved)
		mWorldSpacePosition1 = mBody1.GetCenterOfMassTransform() * mLocalSpacePosition1;
		mWorldSpacePosition2 = mBody2.GetCenterOfMassTransform() * mLocalSpacePosition2;

		// Calculate world space normals
		Vec3 delta1 = (Vec3)(mWorldSpacePosition1 - mFixedPosition1);
		float delta1_len = delta1.Length();
		if (delta1_len > 0.0f)
			mWorldSpaceNormal1 = delta1 / delta1_len;

		Vec3 delta2 = (Vec3)(mWorldSpacePosition2 - mFixedPosition2);
		float delta2_len = delta2.Length();
		if (delta2_len > 0.0f)
			mWorldSpaceNormal2 = delta2 / delta2_len;

		// Calculate length
		return delta1_len + mRatio * delta2_len;
	}

	// Internal helper function to calculate the values below
	private void CalculateConstraintProperties()
	{
		// Calculate attachment points relative to COM
		Vec3 r1 = (Vec3)(mWorldSpacePosition1 - mBody1.GetCenterOfMassPosition());
		Vec3 r2 = (Vec3)(mWorldSpacePosition2 - mBody2.GetCenterOfMassPosition());

		mIndependentAxisConstraintPart.CalculateConstraintProperties(mBody1, mBody2, r1, mWorldSpaceNormal1, r2, mWorldSpaceNormal2, mRatio);
	}

	// CONFIGURATION PROPERTIES FOLLOW

	// Local space constraint positions on the bodies
	private Vec3 mLocalSpacePosition1;
	private Vec3 mLocalSpacePosition2;

	// World space fixed positions
	private RVec3 mFixedPosition1;
	private RVec3 mFixedPosition2;

	/// <summary>
	/// Ratio between the two line segments
	/// </summary>
	private readonly float mRatio;

	// The minimum/maximum length of the line segments
	private float mMinLength;
	private float mMaxLength;

	// RUN TIME PROPERTIES FOLLOW

	// World space positions and normal
	private RVec3 mWorldSpacePosition1;
	private RVec3 mWorldSpacePosition2;
	private Vec3 mWorldSpaceNormal1;
	private Vec3 mWorldSpaceNormal2;

	// Depending on if the length < min or length > max we can apply forces to prevent further violations
	private float mMinLambda;
	private float mMaxLambda;

	// The constraint part
	private IndependentAxisConstraintPart mIndependentAxisConstraintPart;
}
