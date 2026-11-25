// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Gear constraint settings
/// </summary>
public sealed class GearConstraintSettings : TwoBodyConstraintSettings
{
	// See: ConstraintSettings::SaveBinaryState
	public override void SaveBinaryState(StreamOut inStream)
	{
		// PORT-TODO(other): C++ calls ConstraintSettings::SaveBinaryState non-virtually, skipping TwoBodyConstraintSettings; C# base call goes to the immediate base
		base.SaveBinaryState(inStream);

		inStream.Write(mSpace);
		inStream.Write(mHingeAxis1);
		inStream.Write(mHingeAxis2);
		inStream.Write(mRatio);
	}

	/// <summary>
	/// Create an instance of this constraint.
	/// </summary>
	public override TwoBodyConstraint Create(Body inBody1, Body inBody2)
	{
		return new GearConstraint(inBody1, inBody2, this);
	}

	/// <summary>
	/// Defines the ratio between the rotation of both gears
	/// The ratio is defined as: Gear1Rotation(t) = -ratio * Gear2Rotation(t)
	/// @param inNumTeethGear1 Number of teeth that body 1 has
	/// @param inNumTeethGear2 Number of teeth that body 2 has
	/// </summary>
	public void SetRatio(int inNumTeethGear1, int inNumTeethGear2)
	{
		mRatio = (float)inNumTeethGear2 / (float)inNumTeethGear1;
	}

	/// <summary>
	/// This determines in which space the constraint is setup, all properties below should be in the specified space
	/// </summary>
	[Serialize(0)]
	public EConstraintSpace mSpace = EConstraintSpace.WorldSpace;

	/// <summary>
	/// Body 1 constraint reference frame (space determined by mSpace).
	/// </summary>
	[Serialize(1)]
	public Vec3 mHingeAxis1 = Vec3.sAxisX();

	/// <summary>
	/// Body 2 constraint reference frame (space determined by mSpace)
	/// </summary>
	[Serialize(2)]
	public Vec3 mHingeAxis2 = Vec3.sAxisX();

	/// <summary>
	/// Ratio between both gears, see SetRatio.
	/// </summary>
	[Serialize(3)]
	public float mRatio = 1.0f;

	// See: ConstraintSettings::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		// PORT-TODO(other): C++ calls ConstraintSettings::RestoreBinaryState non-virtually, skipping TwoBodyConstraintSettings; C# base call goes to the immediate base
		base.RestoreBinaryState(inStream);

		inStream.Read(mSpace);
		inStream.Read(mHingeAxis1);
		inStream.Read(mHingeAxis2);
		inStream.Read(mRatio);
	}
}

/// <summary>
/// A gear constraint constrains the rotation of body1 to the rotation of body 2 using a gear.
/// Note that this constraint needs to be used in conjunction with a two hinge constraints.
/// </summary>
public sealed class GearConstraint : TwoBodyConstraint
{
	/// <summary>
	/// Construct gear constraint
	/// </summary>
	public GearConstraint(Body inBody1, Body inBody2, GearConstraintSettings inSettings) : base(inBody1, inBody2, inSettings)
	{
		mLocalSpaceHingeAxis1 = inSettings.mHingeAxis1;
		mLocalSpaceHingeAxis2 = inSettings.mHingeAxis2;
		mRatio = inSettings.mRatio;

		if (inSettings.mSpace == EConstraintSpace.WorldSpace)
		{
			// If all properties were specified in world space, take them to local space now
			mLocalSpaceHingeAxis1 = inBody1.GetInverseCenterOfMassTransform().Multiply3x3(mLocalSpaceHingeAxis1).Normalized();
			mLocalSpaceHingeAxis2 = inBody2.GetInverseCenterOfMassTransform().Multiply3x3(mLocalSpaceHingeAxis2).Normalized();
		}
	}

	// Generic interface of a constraint
	public override EConstraintSubType GetSubType()
	{
		return EConstraintSubType.Gear;
	}

	public override void NotifyShapeChanged(in BodyID inBodyID, Vec3Arg inDeltaCOM)
	{
		/* Do nothing */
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
		mGearConstraintPart.Deactivate();
	}

	public override void WarmStartVelocityConstraint(float inWarmStartImpulseRatio)
	{
		// Warm starting: Apply previous frame impulse
		mGearConstraintPart.WarmStart(mBody1, mBody2, inWarmStartImpulseRatio);
	}

	public override bool SolveVelocityConstraint(float inDeltaTime)
	{
		return mGearConstraintPart.SolveVelocityConstraint(mBody1, mWorldSpaceHingeAxis1, mBody2, mWorldSpaceHingeAxis2, mRatio);
	}

	public override bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte)
	{
		if (mGear1Constraint == null || mGear2Constraint == null)
			return false;

		float gear1rot;
		if (mGear1Constraint.GetSubType() == EConstraintSubType.Hinge)
		{
			gear1rot = ((HingeConstraint)mGear1Constraint).GetCurrentAngle();
		}
		else
		{
			JPH.Assert(false, "Unsupported");
			return false;
		}

		float gear2rot;
		if (mGear2Constraint.GetSubType() == EConstraintSubType.Hinge)
		{
			gear2rot = ((HingeConstraint)mGear2Constraint).GetCurrentAngle();
		}
		else
		{
			JPH.Assert(false, "Unsupported");
			return false;
		}

		float error = CenterAngleAroundZero((gear1rot + mRatio * gear2rot) % (2.0f * JPH_PI));
		if (error == 0.0f)
			return false;

		Mat44 rotation1 = Mat44.sRotation(mBody1.GetRotation());
		Mat44 rotation2 = Mat44.sRotation(mBody2.GetRotation());
		CalculateConstraintProperties(rotation1, rotation2);
		return mGearConstraintPart.SolvePositionConstraint(mBody1, mBody2, error, inBaumgarte);
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer inRenderer)
	{
		RMat44 transform1 = mBody1.GetCenterOfMassTransform();
		RMat44 transform2 = mBody2.GetCenterOfMassTransform();

		// Draw constraint axis
		inRenderer.DrawArrow(transform1.GetTranslation(), transform1 * mLocalSpaceHingeAxis1, Color.sGreen, 0.01f);
		inRenderer.DrawArrow(transform2.GetTranslation(), transform2 * mLocalSpaceHingeAxis2, Color.sBlue, 0.01f);
	}

#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder inStream)
	{
		base.SaveState(inStream);

		mGearConstraintPart.SaveState(inStream);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		base.RestoreState(inStream);

		mGearConstraintPart.RestoreState(inStream);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		GearConstraintSettings settings = new GearConstraintSettings();
		ToConstraintSettings(settings);
		settings.mSpace = EConstraintSpace.LocalToBodyCOM;
		settings.mHingeAxis1 = mLocalSpaceHingeAxis1;
		settings.mHingeAxis2 = mLocalSpaceHingeAxis2;
		settings.mRatio = mRatio;
		return settings;
	}

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix()
	{
		Vec3 perp = mLocalSpaceHingeAxis1.GetNormalizedPerpendicular();
		return new Mat44(new Vec4(mLocalSpaceHingeAxis1, 0), new Vec4(perp, 0), new Vec4(mLocalSpaceHingeAxis1.Cross(perp), 0), new Vec4(0, 0, 0, 1));
	}

	public override Mat44 GetConstraintToBody2Matrix()
	{
		Vec3 perp = mLocalSpaceHingeAxis2.GetNormalizedPerpendicular();
		return new Mat44(new Vec4(mLocalSpaceHingeAxis2, 0), new Vec4(perp, 0), new Vec4(mLocalSpaceHingeAxis2.Cross(perp), 0), new Vec4(0, 0, 0, 1));
	}

	/// <summary>
	/// The constraints that constrain both gears (2 hinges), optional and used to calculate the rotation error and fix numerical drift.
	/// </summary>
	public void SetConstraints(Constraint inGear1, Constraint inGear2)
	{
		mGear1Constraint = inGear1;
		mGear2Constraint = inGear2;
	}

	/// <summary>
	/// Get Lagrange multiplier from last physics update (the angular impulse applied to satisfy the constraint)
	/// </summary>
	public float GetTotalLambda()
	{
		return mGearConstraintPart.GetTotalLambda();
	}

	// Internal helper function to calculate the values below
	private void CalculateConstraintProperties(Mat44Arg inRotation1, Mat44Arg inRotation2)
	{
		// Calculate world space normals
		mWorldSpaceHingeAxis1 = inRotation1 * mLocalSpaceHingeAxis1;
		mWorldSpaceHingeAxis2 = inRotation2 * mLocalSpaceHingeAxis2;

		mGearConstraintPart.CalculateConstraintProperties(mBody1, mWorldSpaceHingeAxis1, mBody2, mWorldSpaceHingeAxis2, mRatio);
	}

	// CONFIGURATION PROPERTIES FOLLOW

	// Local space hinge axis for body 1
	private Vec3 mLocalSpaceHingeAxis1 = new Vec3();

	// Local space hinge axis for body 2
	private Vec3 mLocalSpaceHingeAxis2 = new Vec3();

	// Ratio between gear 1 and 2
	private float mRatio;

	// The constraints that constrain both gears (2 hinges), optional and used to calculate the rotation error and fix numerical drift.
	private Constraint mGear1Constraint;
	private Constraint mGear2Constraint;

	// RUN TIME PROPERTIES FOLLOW

	// World space hinge axis for body 1
	private Vec3 mWorldSpaceHingeAxis1 = new Vec3();

	// World space hinge axis for body 2
	private Vec3 mWorldSpaceHingeAxis2 = new Vec3();

	// The constraint parts
	private GearConstraintPart mGearConstraintPart = new GearConstraintPart();
}
