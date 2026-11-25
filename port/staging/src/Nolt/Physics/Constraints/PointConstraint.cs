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
	public override void SaveBinaryState(StreamOut inStream)
	{
		// PORT-TODO(other): source calls the grandparent ConstraintSettings::SaveBinaryState; base reaches TwoBodyConstraintSettings
		base.SaveBinaryState(inStream);

		inStream.Write(mSpace);
		inStream.Write(mPoint1);
		inStream.Write(mPoint2);
	}

	/// <summary>
	/// Create an instance of this constraint
	/// </summary>
	public override TwoBodyConstraint Create(Body inBody1, Body inBody2)
	{
		return new PointConstraint(inBody1, inBody2, this);
	}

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
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		// PORT-TODO(other): source calls the grandparent ConstraintSettings::RestoreBinaryState; base reaches TwoBodyConstraintSettings
		base.RestoreBinaryState(inStream);

		inStream.Read(mSpace);
		inStream.Read(mPoint1);
		inStream.Read(mPoint2);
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
	public PointConstraint(Body inBody1, Body inBody2, PointConstraintSettings inSettings) :
		base(inBody1, inBody2, inSettings)
	{
		if (inSettings.mSpace == EConstraintSpace.WorldSpace)
		{
			// If all properties were specified in world space, take them to local space now
			mLocalSpacePosition1 = (Vec3)(inBody1.GetInverseCenterOfMassTransform() * inSettings.mPoint1);
			mLocalSpacePosition2 = (Vec3)(inBody2.GetInverseCenterOfMassTransform() * inSettings.mPoint2);
		}
		else
		{
			mLocalSpacePosition1 = (Vec3)inSettings.mPoint1;
			mLocalSpacePosition2 = (Vec3)inSettings.mPoint2;
		}
	}

	// Generic interface of a constraint
	public override EConstraintSubType GetSubType() { return EConstraintSubType.Point; }

	public override void NotifyShapeChanged(in BodyID inBodyID, Vec3Arg inDeltaCOM)
	{
		if (mBody1.GetID() == inBodyID)
			mLocalSpacePosition1 -= inDeltaCOM;
		else if (mBody2.GetID() == inBodyID)
			mLocalSpacePosition2 -= inDeltaCOM;
	}

	public override void SetupVelocityConstraint(float inDeltaTime)
	{
		CalculateConstraintProperties();
	}

	public override void ResetWarmStart()
	{
		mPointConstraintPart.Deactivate();
	}

	public override void WarmStartVelocityConstraint(float inWarmStartImpulseRatio)
	{
		// Warm starting: Apply previous frame impulse
		mPointConstraintPart.WarmStart(mBody1, mBody2, inWarmStartImpulseRatio);
	}

	public override bool SolveVelocityConstraint(float inDeltaTime)
	{
		return mPointConstraintPart.SolveVelocityConstraint(mBody1, mBody2);
	}

	public override bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte)
	{
		// Update constraint properties (bodies may have moved)
		CalculateConstraintProperties();

		return mPointConstraintPart.SolvePositionConstraint(mBody1, mBody2, inBaumgarte);
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer inRenderer)
	{
		// Draw constraint
		inRenderer.DrawMarker(mBody1.GetCenterOfMassTransform() * mLocalSpacePosition1, Color.sRed, 0.1f);
		inRenderer.DrawMarker(mBody2.GetCenterOfMassTransform() * mLocalSpacePosition2, Color.sGreen, 0.1f);
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder inStream)
	{
		base.SaveState(inStream);

		mPointConstraintPart.SaveState(inStream);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		base.RestoreState(inStream);

		mPointConstraintPart.RestoreState(inStream);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		PointConstraintSettings settings = new PointConstraintSettings();
		ToConstraintSettings(settings);
		settings.mSpace = EConstraintSpace.LocalToBodyCOM;
		settings.mPoint1 = (RVec3)mLocalSpacePosition1;
		settings.mPoint2 = (RVec3)mLocalSpacePosition2;
		return settings;
	}

	/// <summary>
	/// Update the attachment point for body 1
	/// </summary>
	public void SetPoint1(EConstraintSpace inSpace, RVec3Arg inPoint1)
	{
		if (inSpace == EConstraintSpace.WorldSpace)
			mLocalSpacePosition1 = (Vec3)(mBody1.GetInverseCenterOfMassTransform() * inPoint1);
		else
			mLocalSpacePosition1 = (Vec3)inPoint1;
	}

	/// <summary>
	/// Update the attachment point for body 2
	/// </summary>
	public void SetPoint2(EConstraintSpace inSpace, RVec3Arg inPoint2)
	{
		if (inSpace == EConstraintSpace.WorldSpace)
			mLocalSpacePosition2 = (Vec3)(mBody2.GetInverseCenterOfMassTransform() * inPoint2);
		else
			mLocalSpacePosition2 = (Vec3)inPoint2;
	}

	/// <summary>
	/// Get the attachment point for body 1 relative to body 1 COM (transform by Body::GetCenterOfMassTransform to take to world space)
	/// </summary>
	public Vec3 GetLocalSpacePoint1() { return mLocalSpacePosition1; }

	/// <summary>
	/// Get the attachment point for body 2 relative to body 2 COM (transform by Body::GetCenterOfMassTransform to take to world space)
	/// </summary>
	public Vec3 GetLocalSpacePoint2() { return mLocalSpacePosition2; }

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix() { return Mat44.sTranslation(mLocalSpacePosition1); }
	public override Mat44 GetConstraintToBody2Matrix() { return Mat44.sTranslation(mLocalSpacePosition2); } // Note: Incorrect rotation as we don't track the original rotation difference, should not matter though as the constraint is not limiting rotation.

	/// <summary>
	/// @name Get Lagrange multiplier from last physics update (the linear impulse applied to satisfy the constraint)
	/// </summary>
	public Vec3 GetTotalLambdaPosition() { return mPointConstraintPart.GetTotalLambda(); }

	// Internal helper function to calculate the values below
	private void CalculateConstraintProperties()
	{
		mPointConstraintPart.CalculateConstraintProperties(mBody1, Mat44.sRotation(mBody1.GetRotation()), mLocalSpacePosition1, mBody2, Mat44.sRotation(mBody2.GetRotation()), mLocalSpacePosition2);
	}

	// Local space constraint positions
	private Vec3 mLocalSpacePosition1;
	private Vec3 mLocalSpacePosition2;

	// The constraint part
	private PointConstraintPart mPointConstraintPart;
}
