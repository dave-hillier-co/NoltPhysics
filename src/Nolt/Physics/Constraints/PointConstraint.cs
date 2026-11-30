// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Point constraint settings, used to create a point constraint
/// </summary>
public sealed class PointConstraintSettings : TwoBodyConstraintSettings
{
	// See: ConstraintSettings::SaveBinaryState
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(mSpace);
		stream.Write(mPoint1);
		stream.Write(mPoint2);
	}

	/// <summary>
	/// Create an instance of this constraint
	/// </summary>
	public override TwoBodyConstraint Create(Body body1, Body body2) => new PointConstraint(body1, body2, this);

	/// <summary>
	/// This determines in which space the constraint is setup, all properties below should be in the specified space
	/// </summary>
	[Serialize(0)]
	public EConstraintSpace mSpace = EConstraintSpace.WorldSpace;

	/// <summary>
	/// Body 1 constraint position (space determined by mSpace).
	/// </summary>
	[Serialize(1)]
	public RVec3 mPoint1 = RVec3.sZero();

	/// <summary>
	/// Body 2 constraint position (space determined by mSpace).
	/// Note: Normally you would set mPoint1 = mPoint2 if the bodies are already placed how you want to constrain them (if mSpace = world space).
	/// </summary>
	[Serialize(2)]
	public RVec3 mPoint2 = RVec3.sZero();

	// See: ConstraintSettings::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mSpace);
		stream.Read(ref mPoint1);
		stream.Read(ref mPoint2);
	}
}

/// <summary>
/// A point constraint constrains 2 bodies on a single point (removing 3 degrees of freedom)
/// </summary>
public sealed class PointConstraint : TwoBodyConstraint
{
	/// <summary>
	/// Construct point constraint
	/// </summary>
	public PointConstraint(Body body1, Body body2, PointConstraintSettings settings) :
		base(body1, body2, settings)
	{
		if (settings.mSpace == EConstraintSpace.WorldSpace)
		{
			// If all properties were specified in world space, take them to local space now
			mLocalSpacePosition1 = (Vec3)(body1.GetInverseCenterOfMassTransform() * settings.mPoint1);
			mLocalSpacePosition2 = (Vec3)(body2.GetInverseCenterOfMassTransform() * settings.mPoint2);
		}
		else
		{
			mLocalSpacePosition1 = (Vec3)settings.mPoint1;
			mLocalSpacePosition2 = (Vec3)settings.mPoint2;
		}
	}

	// Generic interface of a constraint
	public override EConstraintSubType GetSubType() => EConstraintSubType.Point;

	public override void NotifyShapeChanged(in BodyID bodyID, Vec3Arg deltaCOM)
	{
		if (mBody1.GetID() == bodyID)
			mLocalSpacePosition1 -= deltaCOM;
		else if (mBody2.GetID() == bodyID)
			mLocalSpacePosition2 -= deltaCOM;
	}

	public override void SetupVelocityConstraint(float deltaTime) => CalculateConstraintProperties();

	public override void ResetWarmStart() => mPointConstraintPart.Deactivate();

	public override void WarmStartVelocityConstraint(float warmStartImpulseRatio) =>
		// Warm starting: Apply previous frame impulse
		mPointConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);

	public override bool SolveVelocityConstraint(float deltaTime) => mPointConstraintPart.SolveVelocityConstraint(mBody1, mBody2);

	public override bool SolvePositionConstraint(float deltaTime, float baumgarte)
	{
		// Update constraint properties (bodies may have moved)
		CalculateConstraintProperties();

		return mPointConstraintPart.SolvePositionConstraint(mBody1, mBody2, baumgarte);
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer renderer)
	{
		// Draw constraint
		renderer.DrawMarker(mBody1.GetCenterOfMassTransform() * mLocalSpacePosition1, Color.sRed, 0.1f);
		renderer.DrawMarker(mBody2.GetCenterOfMassTransform() * mLocalSpacePosition2, Color.sGreen, 0.1f);
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		mPointConstraintPart.SaveState(stream);
	}

	public override void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		mPointConstraintPart.RestoreState(stream);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		PointConstraintSettings settings = new();
		ToConstraintSettings(settings);
		settings.mSpace = EConstraintSpace.LocalToBodyCOM;
		settings.mPoint1 = (RVec3)mLocalSpacePosition1;
		settings.mPoint2 = (RVec3)mLocalSpacePosition2;
		return settings;
	}

	/// <summary>
	/// Update the attachment point for body 1
	/// </summary>
	public void SetPoint1(EConstraintSpace space, RVec3Arg point1)
	{
		if (space == EConstraintSpace.WorldSpace)
			mLocalSpacePosition1 = (Vec3)(mBody1.GetInverseCenterOfMassTransform() * point1);
		else
			mLocalSpacePosition1 = (Vec3)point1;
	}

	/// <summary>
	/// Update the attachment point for body 2
	/// </summary>
	public void SetPoint2(EConstraintSpace space, RVec3Arg point2)
	{
		if (space == EConstraintSpace.WorldSpace)
			mLocalSpacePosition2 = (Vec3)(mBody2.GetInverseCenterOfMassTransform() * point2);
		else
			mLocalSpacePosition2 = (Vec3)point2;
	}

	/// <summary>
	/// Get the attachment point for body 1 relative to body 1 COM (transform by Body::GetCenterOfMassTransform to take to world space)
	/// </summary>
	public Vec3 GetLocalSpacePoint1() => mLocalSpacePosition1;

	/// <summary>
	/// Get the attachment point for body 2 relative to body 2 COM (transform by Body::GetCenterOfMassTransform to take to world space)
	/// </summary>
	public Vec3 GetLocalSpacePoint2() => mLocalSpacePosition2;

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix() => Mat44.sTranslation(mLocalSpacePosition1);
	public override Mat44 GetConstraintToBody2Matrix() => Mat44.sTranslation(mLocalSpacePosition2);  // Note: Incorrect rotation as we don't track the original rotation difference, should not matter though as the constraint is not limiting rotation.

	/// <summary>
	/// @name Get Lagrange multiplier from last physics update (the linear impulse applied to satisfy the constraint)
	/// </summary>
	public Vec3 GetTotalLambdaPosition() => mPointConstraintPart.GetTotalLambda();

	// Internal helper function to calculate the values below
	private void CalculateConstraintProperties() => mPointConstraintPart.CalculateConstraintProperties(mBody1, Mat44.sRotation(mBody1.GetRotation()), mLocalSpacePosition1, mBody2, Mat44.sRotation(mBody2.GetRotation()), mLocalSpacePosition2);

	// Local space constraint positions
	private Vec3 mLocalSpacePosition1;
	private Vec3 mLocalSpacePosition2;

	// The constraint part
	private PointConstraintPart mPointConstraintPart;
}
