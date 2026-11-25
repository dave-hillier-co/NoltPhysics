// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Fixed constraint settings, used to create a fixed constraint
/// </summary>
public sealed class FixedConstraintSettings : TwoBodyConstraintSettings
{
	// See: ConstraintSettings::SaveBinaryState
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		inStream.Write(mSpace);
		inStream.Write(mAutoDetectPoint);
		inStream.Write(mPoint1);
		inStream.Write(mAxisX1);
		inStream.Write(mAxisY1);
		inStream.Write(mPoint2);
		inStream.Write(mAxisX2);
		inStream.Write(mAxisY2);
	}

	/// <summary>
	/// Create an instance of this constraint
	/// </summary>
	public override TwoBodyConstraint Create(Body inBody1, Body inBody2)
	{
		return new FixedConstraint(inBody1, inBody2, this);
	}

	/// <summary>
	/// This determines in which space the constraint is setup, all properties below should be in the specified space
	/// </summary>
	[Serialize(0)]
	public EConstraintSpace mSpace = EConstraintSpace.WorldSpace;

	/// <summary>
	/// When mSpace is WorldSpace mPoint1 and mPoint2 can be automatically calculated based on the positions of the bodies when the constraint is created (they will be fixated in their current relative position/orientation). Set this to false if you want to supply the attachment points yourself.
	/// </summary>
	[Serialize(1)]
	public bool mAutoDetectPoint = false;

	/// <summary>
	/// Body 1 constraint reference frame (space determined by mSpace)
	/// </summary>
	[Serialize(2)]
	public RVec3 mPoint1 = RVec3.sZero();
	[Serialize(3)]
	public Vec3 mAxisX1 = Vec3.sAxisX();
	[Serialize(4)]
	public Vec3 mAxisY1 = Vec3.sAxisY();

	/// <summary>
	/// Body 2 constraint reference frame (space determined by mSpace)
	/// </summary>
	[Serialize(5)]
	public RVec3 mPoint2 = RVec3.sZero();
	[Serialize(6)]
	public Vec3 mAxisX2 = Vec3.sAxisX();
	[Serialize(7)]
	public Vec3 mAxisY2 = Vec3.sAxisY();

	// See: ConstraintSettings::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		inStream.Read(mSpace);
		inStream.Read(mAutoDetectPoint);
		inStream.Read(mPoint1);
		inStream.Read(mAxisX1);
		inStream.Read(mAxisY1);
		inStream.Read(mPoint2);
		inStream.Read(mAxisX2);
		inStream.Read(mAxisY2);
	}
}

/// <summary>
/// A fixed constraint welds two bodies together removing all degrees of freedom between them.
/// This variant uses Euler angles for the rotation constraint.
/// </summary>
public sealed class FixedConstraint : TwoBodyConstraint
{
	/// <summary>
	/// Constructor
	/// </summary>
	public FixedConstraint(Body inBody1, Body inBody2, FixedConstraintSettings inSettings) :
		base(inBody1, inBody2, inSettings)
	{
		// Store inverse of initial rotation from body 1 to body 2 in body 1 space
		mInvInitialOrientation = RotationEulerConstraintPart.sGetInvInitialOrientationXY(inSettings.mAxisX1, inSettings.mAxisY1, inSettings.mAxisX2, inSettings.mAxisY2);

		if (inSettings.mSpace == EConstraintSpace.WorldSpace)
		{
			if (inSettings.mAutoDetectPoint)
			{
				// Determine anchor point: If any of the bodies can never be dynamic use the other body as anchor point
				RVec3 anchor;
				if (!inBody1.CanBeKinematicOrDynamic())
					anchor = inBody2.GetCenterOfMassPosition();
				else if (!inBody2.CanBeKinematicOrDynamic())
					anchor = inBody1.GetCenterOfMassPosition();
				else
				{
					// Otherwise use weighted anchor point towards the lightest body
					Real inv_m1 = (Real)inBody1.GetMotionPropertiesUnchecked().GetInverseMassUnchecked();
					Real inv_m2 = (Real)inBody2.GetMotionPropertiesUnchecked().GetInverseMassUnchecked();
					Real total_inv_mass = inv_m1 + inv_m2;
					// PORT-TODO(other): the _r user-defined literal from Jolt's literals namespace has no C# form yet
					if (total_inv_mass != 0.0_r)
						anchor = (inv_m1 * inBody1.GetCenterOfMassPosition() + inv_m2 * inBody2.GetCenterOfMassPosition()) / (inv_m1 + inv_m2);
					else
						anchor = inBody1.GetCenterOfMassPosition();
				}

				// Store local positions
				mLocalSpacePosition1 = (Vec3)(inBody1.GetInverseCenterOfMassTransform() * anchor);
				mLocalSpacePosition2 = (Vec3)(inBody2.GetInverseCenterOfMassTransform() * anchor);
			}
			else
			{
				// Store local positions
				mLocalSpacePosition1 = (Vec3)(inBody1.GetInverseCenterOfMassTransform() * inSettings.mPoint1);
				mLocalSpacePosition2 = (Vec3)(inBody2.GetInverseCenterOfMassTransform() * inSettings.mPoint2);
			}

			// Constraints were specified in world space, so we should have replaced c1 with q10^-1 c1 and c2 with q20^-1 c2
			// => r0^-1 = (q20^-1 c2) (q10^-1 c1)^1 = q20^-1 (c2 c1^-1) q10
			mInvInitialOrientation = inBody2.GetRotation().Conjugated() * mInvInitialOrientation * inBody1.GetRotation();
		}
		else
		{
			// Store local positions
			mLocalSpacePosition1 = (Vec3)inSettings.mPoint1;
			mLocalSpacePosition2 = (Vec3)inSettings.mPoint2;
		}
	}

	// Generic interface of a constraint
	public override EConstraintSubType GetSubType() { return EConstraintSubType.Fixed; }

	public override void NotifyShapeChanged(BodyID inBodyID, Vec3Arg inDeltaCOM)
	{
		if (mBody1.GetID() == inBodyID)
			mLocalSpacePosition1 -= inDeltaCOM;
		else if (mBody2.GetID() == inBodyID)
			mLocalSpacePosition2 -= inDeltaCOM;
	}

	public override void SetupVelocityConstraint(float inDeltaTime)
	{
		// Calculate constraint values that don't change when the bodies don't change position
		Mat44 rotation1 = Mat44.sRotation(mBody1.GetRotation());
		Mat44 rotation2 = Mat44.sRotation(mBody2.GetRotation());
		mRotationConstraintPart.CalculateConstraintProperties(mBody1, rotation1, mBody2, rotation2);
		mPointConstraintPart.CalculateConstraintProperties(mBody1, rotation1, mLocalSpacePosition1, mBody2, rotation2, mLocalSpacePosition2);
	}

	public override void ResetWarmStart()
	{
		mRotationConstraintPart.Deactivate();
		mPointConstraintPart.Deactivate();
	}

	public override void WarmStartVelocityConstraint(float inWarmStartImpulseRatio)
	{
		// Warm starting: Apply previous frame impulse
		mRotationConstraintPart.WarmStart(mBody1, mBody2, inWarmStartImpulseRatio);
		mPointConstraintPart.WarmStart(mBody1, mBody2, inWarmStartImpulseRatio);
	}

	public override bool SolveVelocityConstraint(float inDeltaTime)
	{
		// Solve rotation constraint
		bool rot = mRotationConstraintPart.SolveVelocityConstraint(mBody1, mBody2);

		// Solve position constraint
		bool pos = mPointConstraintPart.SolveVelocityConstraint(mBody1, mBody2);

		return rot || pos;
	}

	public override bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte)
	{
		// Solve rotation constraint
		mRotationConstraintPart.CalculateConstraintProperties(mBody1, Mat44.sRotation(mBody1.GetRotation()), mBody2, Mat44.sRotation(mBody2.GetRotation()));
		bool rot = mRotationConstraintPart.SolvePositionConstraint(mBody1, mBody2, mInvInitialOrientation, inBaumgarte);

		// Solve position constraint
		mPointConstraintPart.CalculateConstraintProperties(mBody1, Mat44.sRotation(mBody1.GetRotation()), mLocalSpacePosition1, mBody2, Mat44.sRotation(mBody2.GetRotation()), mLocalSpacePosition2);
		bool pos = mPointConstraintPart.SolvePositionConstraint(mBody1, mBody2, inBaumgarte);

		return rot || pos;
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer inRenderer)
	{
		RMat44 com1 = mBody1.GetCenterOfMassTransform();
		RMat44 com2 = mBody2.GetCenterOfMassTransform();

		RVec3 anchor1 = com1 * mLocalSpacePosition1;
		RVec3 anchor2 = com2 * mLocalSpacePosition2;

		// Draw constraint
		inRenderer.DrawLine(com1.GetTranslation(), anchor1, Color.sGreen);
		inRenderer.DrawLine(com2.GetTranslation(), anchor2, Color.sBlue);
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder inStream)
	{
		base.SaveState(inStream);

		mRotationConstraintPart.SaveState(inStream);
		mPointConstraintPart.SaveState(inStream);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		base.RestoreState(inStream);

		mRotationConstraintPart.RestoreState(inStream);
		mPointConstraintPart.RestoreState(inStream);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		FixedConstraintSettings settings = new FixedConstraintSettings();
		ToConstraintSettings(settings);
		settings.mSpace = EConstraintSpace.LocalToBodyCOM;
		settings.mPoint1 = (RVec3)mLocalSpacePosition1;
		settings.mAxisX1 = Vec3.sAxisX();
		settings.mAxisY1 = Vec3.sAxisY();
		settings.mPoint2 = (RVec3)mLocalSpacePosition2;
		settings.mAxisX2 = mInvInitialOrientation.RotateAxisX();
		settings.mAxisY2 = mInvInitialOrientation.RotateAxisY();
		return settings;
	}

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix() { return Mat44.sTranslation(mLocalSpacePosition1); }
	public override Mat44 GetConstraintToBody2Matrix() { return Mat44.sRotationTranslation(mInvInitialOrientation, mLocalSpacePosition2); }

	/// <summary>
	/// @name Get Lagrange multiplier from last physics update (the linear/angular impulse applied to satisfy the constraint)
	/// </summary>
	public Vec3 GetTotalLambdaPosition() { return mPointConstraintPart.GetTotalLambda(); }
	public Vec3 GetTotalLambdaRotation() { return mRotationConstraintPart.GetTotalLambda(); }

	// CONFIGURATION PROPERTIES FOLLOW

	// Local space constraint positions
	private Vec3 mLocalSpacePosition1;
	private Vec3 mLocalSpacePosition2;

	// Inverse of initial rotation from body 1 to body 2 in body 1 space
	private Quat mInvInitialOrientation;

	// RUN TIME PROPERTIES FOLLOW

	// The constraint parts
	private RotationEulerConstraintPart mRotationConstraintPart;
	private PointConstraintPart mPointConstraintPart;
}
