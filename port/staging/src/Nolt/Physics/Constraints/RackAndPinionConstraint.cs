// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Rack and pinion constraint (slider &amp; gear) settings
/// </summary>
public sealed class RackAndPinionConstraintSettings : TwoBodyConstraintSettings
{
	// See: ConstraintSettings::SaveBinaryState
	public override void SaveBinaryState(StreamOut inStream)
	{
		// PORT-TODO(other): ConstraintSettings::SaveBinaryState is two bases up; base is TwoBodyConstraintSettings
		base.SaveBinaryState(inStream);

		inStream.Write(mSpace);
		inStream.Write(mHingeAxis);
		inStream.Write(mSliderAxis);
		inStream.Write(mRatio);
	}

	/// <summary>
	/// Create an instance of this constraint.
	/// Body1 should be the pinion (gear) and body 2 the rack (slider).
	/// </summary>
	public override TwoBodyConstraint Create(Body inBody1, Body inBody2)
	{
		return new RackAndPinionConstraint(inBody1, inBody2, this);
	}

	/// <summary>
	/// Defines the ratio between the rotation of the pinion and the translation of the rack.
	/// The ratio is defined as: PinionRotation(t) = ratio * RackTranslation(t)
	/// @param inNumTeethRack Number of teeth that the rack has
	/// @param inRackLength Length of the rack
	/// @param inNumTeethPinion Number of teeth the pinion has
	/// </summary>
	public void SetRatio(int inNumTeethRack, float inRackLength, int inNumTeethPinion)
	{
		mRatio = 2.0f * JPH_PI * inNumTeethRack / (inRackLength * inNumTeethPinion);
	}

	/// <summary>
	/// This determines in which space the constraint is setup, all properties below should be in the specified space
	/// </summary>
	[Serialize(0)]
	public EConstraintSpace mSpace = EConstraintSpace.WorldSpace;

	/// <summary>
	/// Body 1 (pinion) constraint reference frame (space determined by mSpace).
	/// </summary>
	[Serialize(1)]
	public Vec3 mHingeAxis = Vec3.sAxisX();

	/// <summary>
	/// Body 2 (rack) constraint reference frame (space determined by mSpace)
	/// </summary>
	[Serialize(2)]
	public Vec3 mSliderAxis = Vec3.sAxisX();

	/// <summary>
	/// Ratio between the rack and pinion, see SetRatio.
	/// </summary>
	[Serialize(3)]
	public float mRatio = 1.0f;

	// See: ConstraintSettings::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		// PORT-TODO(other): ConstraintSettings::RestoreBinaryState is two bases up; base is TwoBodyConstraintSettings
		base.RestoreBinaryState(inStream);

		inStream.Read(mSpace);
		inStream.Read(mHingeAxis);
		inStream.Read(mSliderAxis);
		inStream.Read(mRatio);
	}
}

/// <summary>
/// A rack and pinion constraint constrains the rotation of body1 to the translation of body 2.
/// Note that this constraint needs to be used in conjunction with a hinge constraint for body 1 and a slider constraint for body 2.
/// </summary>
public sealed class RackAndPinionConstraint : TwoBodyConstraint
{
	/// <summary>
	/// Construct gear constraint
	/// </summary>
	public RackAndPinionConstraint(Body inBody1, Body inBody2, RackAndPinionConstraintSettings inSettings) : base(inBody1, inBody2, inSettings)
	{
		mLocalSpaceHingeAxis = inSettings.mHingeAxis;
		mLocalSpaceSliderAxis = inSettings.mSliderAxis;
		mRatio = inSettings.mRatio;

		if (inSettings.mSpace == EConstraintSpace.WorldSpace)
		{
			// If all properties were specified in world space, take them to local space now
			mLocalSpaceHingeAxis = inBody1.GetInverseCenterOfMassTransform().Multiply3x3(mLocalSpaceHingeAxis).Normalized();
			mLocalSpaceSliderAxis = inBody2.GetInverseCenterOfMassTransform().Multiply3x3(mLocalSpaceSliderAxis).Normalized();
		}
	}

	// Generic interface of a constraint
	public override EConstraintSubType GetSubType()
	{
		return EConstraintSubType.RackAndPinion;
	}

	public override void NotifyShapeChanged(in BodyID inBodyID, Vec3Arg inDeltaCOM)
	{
		/* Nothing */
	}

	public override void SetupVelocityConstraint(float inDeltaTime)
	{
		// Calculate constraint properties that are constant while bodies don't move
		Mat44 rotation1 = Mat44.sRotation(mBody1.GetRotation());
		Mat44 rotation2 = Mat44.sRotation(mBody2.GetRotation());
		CalculateConstraintProperties(rotation1, rotation2);
	}

	public override void ResetWarmStart()
	{
		mRackAndPinionConstraintPart.Deactivate();
	}

	public override void WarmStartVelocityConstraint(float inWarmStartImpulseRatio)
	{
		// Warm starting: Apply previous frame impulse
		mRackAndPinionConstraintPart.WarmStart(mBody1, mBody2, inWarmStartImpulseRatio);
	}

	public override bool SolveVelocityConstraint(float inDeltaTime)
	{
		return mRackAndPinionConstraintPart.SolveVelocityConstraint(mBody1, mWorldSpaceHingeAxis, mBody2, mWorldSpaceSliderAxis, mRatio);
	}

	public override bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte)
	{
		if (mRackConstraint == null || mPinionConstraint == null)
			return false;

		float rotation;
		if (mPinionConstraint.GetSubType() == EConstraintSubType.Hinge)
		{
			rotation = ((HingeConstraint)mPinionConstraint).GetCurrentAngle();
		}
		else
		{
			JPH.Assert(false, "Unsupported");
			return false;
		}

		float translation;
		if (mRackConstraint.GetSubType() == EConstraintSubType.Slider)
		{
			translation = ((SliderConstraint)mRackConstraint).GetCurrentPosition();
		}
		else
		{
			JPH.Assert(false, "Unsupported");
			return false;
		}

		float error = CenterAngleAroundZero((rotation - mRatio * translation) % (2.0f * JPH_PI));
		if (error == 0.0f)
			return false;

		Mat44 rotation1 = Mat44.sRotation(mBody1.GetRotation());
		Mat44 rotation2 = Mat44.sRotation(mBody2.GetRotation());
		CalculateConstraintProperties(rotation1, rotation2);
		return mRackAndPinionConstraintPart.SolvePositionConstraint(mBody1, mBody2, error, inBaumgarte);
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer inRenderer)
	{
		RMat44 transform1 = mBody1.GetCenterOfMassTransform();
		RMat44 transform2 = mBody2.GetCenterOfMassTransform();

		// Draw constraint axis
		inRenderer.DrawArrow(transform1.GetTranslation(), transform1 * mLocalSpaceHingeAxis, Color.sGreen, 0.01f);
		inRenderer.DrawArrow(transform2.GetTranslation(), transform2 * mLocalSpaceSliderAxis, Color.sBlue, 0.01f);
	}

#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder inStream)
	{
		base.SaveState(inStream);

		mRackAndPinionConstraintPart.SaveState(inStream);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		base.RestoreState(inStream);

		mRackAndPinionConstraintPart.RestoreState(inStream);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		RackAndPinionConstraintSettings settings = new RackAndPinionConstraintSettings();
		ToConstraintSettings(settings);
		settings.mSpace = EConstraintSpace.LocalToBodyCOM;
		settings.mHingeAxis = mLocalSpaceHingeAxis;
		settings.mSliderAxis = mLocalSpaceSliderAxis;
		settings.mRatio = mRatio;
		return settings;
	}

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix()
	{
		Vec3 perp = mLocalSpaceHingeAxis.GetNormalizedPerpendicular();
		return new Mat44(new Vec4(mLocalSpaceHingeAxis, 0), new Vec4(perp, 0), new Vec4(mLocalSpaceHingeAxis.Cross(perp), 0), new Vec4(0, 0, 0, 1));
	}

	public override Mat44 GetConstraintToBody2Matrix()
	{
		Vec3 perp = mLocalSpaceSliderAxis.GetNormalizedPerpendicular();
		return new Mat44(new Vec4(mLocalSpaceSliderAxis, 0), new Vec4(perp, 0), new Vec4(mLocalSpaceSliderAxis.Cross(perp), 0), new Vec4(0, 0, 0, 1));
	}

	/// <summary>
	/// The constraints that constrain the rack and pinion (a slider and a hinge), optional and used to calculate the position error and fix numerical drift.
	/// </summary>
	public void SetConstraints(Constraint inPinion, Constraint inRack)
	{
		mPinionConstraint = inPinion;
		mRackConstraint = inRack;
	}

	/// <summary>
	/// Get Lagrange multiplier from last physics update (the linear/angular impulse applied to satisfy the constraint)
	/// </summary>
	public float GetTotalLambda()
	{
		return mRackAndPinionConstraintPart.GetTotalLambda();
	}

	// Internal helper function to calculate the values below
	private void CalculateConstraintProperties(Mat44Arg inRotation1, Mat44Arg inRotation2)
	{
		// Calculate world space normals
		mWorldSpaceHingeAxis = inRotation1 * mLocalSpaceHingeAxis;
		mWorldSpaceSliderAxis = inRotation2 * mLocalSpaceSliderAxis;

		mRackAndPinionConstraintPart.CalculateConstraintProperties(mBody1, mWorldSpaceHingeAxis, mBody2, mWorldSpaceSliderAxis, mRatio);
	}

	// CONFIGURATION PROPERTIES FOLLOW

	// Local space hinge axis
	private Vec3 mLocalSpaceHingeAxis;

	// Local space sliding direction
	private Vec3 mLocalSpaceSliderAxis;

	// Ratio between rack and pinion
	private float mRatio;

	// The constraints that constrain the rack and pinion (a slider and a hinge), optional and used to calculate the position error and fix numerical drift.
	private Constraint mPinionConstraint;
	private Constraint mRackConstraint;

	// RUN TIME PROPERTIES FOLLOW

	// World space hinge axis
	private Vec3 mWorldSpaceHingeAxis;

	// World space sliding direction
	private Vec3 mWorldSpaceSliderAxis;

	// The constraint parts
	private RackAndPinionConstraintPart mRackAndPinionConstraintPart;
}
