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
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(mSpace);
		stream.Write(mAutoDetectPoint);
		stream.Write(mPoint1);
		stream.Write(mAxisX1);
		stream.Write(mAxisY1);
		stream.Write(mPoint2);
		stream.Write(mAxisX2);
		stream.Write(mAxisY2);
	}

	/// <summary>
	/// Create an instance of this constraint
	/// </summary>
	public override TwoBodyConstraint Create(Body body1, Body body2) => new FixedConstraint(body1, body2, this);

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
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mSpace);
		stream.Read(ref mAutoDetectPoint);
		stream.Read(ref mPoint1);
		stream.Read(ref mAxisX1);
		stream.Read(ref mAxisY1);
		stream.Read(ref mPoint2);
		stream.Read(ref mAxisX2);
		stream.Read(ref mAxisY2);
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
	public FixedConstraint(Body body1, Body body2, FixedConstraintSettings settings) :
		base(body1, body2, settings)
	{
		// Store inverse of initial rotation from body 1 to body 2 in body 1 space
		mInvInitialOrientation = RotationEulerConstraintPart.sGetInvInitialOrientationXY(settings.mAxisX1, settings.mAxisY1, settings.mAxisX2, settings.mAxisY2);

		if (settings.mSpace == EConstraintSpace.WorldSpace)
		{
			if (settings.mAutoDetectPoint)
			{
				// Determine anchor point: If any of the bodies can never be dynamic use the other body as anchor point
				RVec3 anchor;
				if (!body1.CanBeKinematicOrDynamic())
					anchor = body2.GetCenterOfMassPosition();
				else if (!body2.CanBeKinematicOrDynamic())
					anchor = body1.GetCenterOfMassPosition();
				else
				{
					// Otherwise use weighted anchor point towards the lightest body
					Real inv_m1 = (Real)body1.GetMotionPropertiesUnchecked().GetInverseMassUnchecked();
					Real inv_m2 = (Real)body2.GetMotionPropertiesUnchecked().GetInverseMassUnchecked();
					Real total_inv_mass = inv_m1 + inv_m2;
					if (total_inv_mass != (Real)0.0)
						anchor = (inv_m1 * body1.GetCenterOfMassPosition() + inv_m2 * body2.GetCenterOfMassPosition()) / (inv_m1 + inv_m2);
					else
						anchor = body1.GetCenterOfMassPosition();
				}

				// Store local positions
				mLocalSpacePosition1 = (Vec3)(body1.GetInverseCenterOfMassTransform() * anchor);
				mLocalSpacePosition2 = (Vec3)(body2.GetInverseCenterOfMassTransform() * anchor);
			}
			else
			{
				// Store local positions
				mLocalSpacePosition1 = (Vec3)(body1.GetInverseCenterOfMassTransform() * settings.mPoint1);
				mLocalSpacePosition2 = (Vec3)(body2.GetInverseCenterOfMassTransform() * settings.mPoint2);
			}

			// Constraints were specified in world space, so we should have replaced c1 with q10^-1 c1 and c2 with q20^-1 c2
			// => r0^-1 = (q20^-1 c2) (q10^-1 c1)^1 = q20^-1 (c2 c1^-1) q10
			mInvInitialOrientation = body2.GetRotation().Conjugated() * mInvInitialOrientation * body1.GetRotation();
		}
		else
		{
			// Store local positions
			mLocalSpacePosition1 = (Vec3)settings.mPoint1;
			mLocalSpacePosition2 = (Vec3)settings.mPoint2;
		}
	}

	// Generic interface of a constraint
	public override EConstraintSubType GetSubType() => EConstraintSubType.Fixed;

	public override void NotifyShapeChanged(in BodyID bodyID, Vec3Arg deltaCOM)
	{
		if (mBody1.GetID() == bodyID)
			mLocalSpacePosition1 -= deltaCOM;
		else if (mBody2.GetID() == bodyID)
			mLocalSpacePosition2 -= deltaCOM;
	}

	public override void SetupVelocityConstraint(float deltaTime)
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

	public override void WarmStartVelocityConstraint(float warmStartImpulseRatio)
	{
		// Warm starting: Apply previous frame impulse
		mRotationConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);
		mPointConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);
	}

	public override bool SolveVelocityConstraint(float deltaTime)
	{
		// Solve rotation constraint
		bool rot = mRotationConstraintPart.SolveVelocityConstraint(mBody1, mBody2);

		// Solve position constraint
		bool pos = mPointConstraintPart.SolveVelocityConstraint(mBody1, mBody2);

		return rot || pos;
	}

	public override bool SolvePositionConstraint(float deltaTime, float baumgarte)
	{
		// Solve rotation constraint
		mRotationConstraintPart.CalculateConstraintProperties(mBody1, Mat44.sRotation(mBody1.GetRotation()), mBody2, Mat44.sRotation(mBody2.GetRotation()));
		bool rot = mRotationConstraintPart.SolvePositionConstraint(mBody1, mBody2, mInvInitialOrientation, baumgarte);

		// Solve position constraint
		mPointConstraintPart.CalculateConstraintProperties(mBody1, Mat44.sRotation(mBody1.GetRotation()), mLocalSpacePosition1, mBody2, Mat44.sRotation(mBody2.GetRotation()), mLocalSpacePosition2);
		bool pos = mPointConstraintPart.SolvePositionConstraint(mBody1, mBody2, baumgarte);

		return rot || pos;
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer renderer)
	{
		RMat44 com1 = mBody1.GetCenterOfMassTransform();
		RMat44 com2 = mBody2.GetCenterOfMassTransform();

		RVec3 anchor1 = com1 * mLocalSpacePosition1;
		RVec3 anchor2 = com2 * mLocalSpacePosition2;

		// Draw constraint
		renderer.DrawLine(com1.GetTranslation(), anchor1, Color.sGreen);
		renderer.DrawLine(com2.GetTranslation(), anchor2, Color.sBlue);
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		mRotationConstraintPart.SaveState(stream);
		mPointConstraintPart.SaveState(stream);
	}

	public override void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		mRotationConstraintPart.RestoreState(stream);
		mPointConstraintPart.RestoreState(stream);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		FixedConstraintSettings settings = new();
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
	public override Mat44 GetConstraintToBody1Matrix() => Mat44.sTranslation(mLocalSpacePosition1);
	public override Mat44 GetConstraintToBody2Matrix() => Mat44.sRotationTranslation(mInvInitialOrientation, mLocalSpacePosition2);

	/// <summary>
	/// @name Get Lagrange multiplier from last physics update (the linear/angular impulse applied to satisfy the constraint)
	/// </summary>
	public Vec3 GetTotalLambdaPosition() => mPointConstraintPart.GetTotalLambda();
	public Vec3 GetTotalLambdaRotation() => mRotationConstraintPart.GetTotalLambda();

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
