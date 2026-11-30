// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Cone constraint settings, used to create a cone constraint
/// </summary>
public sealed class ConeConstraintSettings : TwoBodyConstraintSettings
{
	// See: ConstraintSettings::SaveBinaryState
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(mSpace);
		stream.Write(mPoint1);
		stream.Write(mTwistAxis1);
		stream.Write(mPoint2);
		stream.Write(mTwistAxis2);
		stream.Write(mHalfConeAngle);
	}

	/// <summary>
	/// Create an instance of this constraint
	/// </summary>
	public override TwoBodyConstraint Create(Body body1, Body body2) => new ConeConstraint(body1, body2, this);

	/// <summary>
	/// This determines in which space the constraint is setup, all properties below should be in the specified space
	/// </summary>
	[Serialize(0)]
	public EConstraintSpace mSpace = EConstraintSpace.WorldSpace;

	/// <summary>
	/// Body 1 constraint reference frame (space determined by mSpace)
	/// </summary>
	[Serialize(1)]
	public RVec3 mPoint1 = RVec3.sZero();
	[Serialize(2)]
	public Vec3 mTwistAxis1 = Vec3.sAxisX();

	/// <summary>
	/// Body 2 constraint reference frame (space determined by mSpace)
	/// </summary>
	[Serialize(3)]
	public RVec3 mPoint2 = RVec3.sZero();
	[Serialize(4)]
	public Vec3 mTwistAxis2 = Vec3.sAxisX();

	/// <summary>
	/// Half of maximum angle between twist axis of body 1 and 2
	/// </summary>
	[Serialize(5)]
	public float mHalfConeAngle = 0.0f;

	// See: ConstraintSettings::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mSpace);
		stream.Read(ref mPoint1);
		stream.Read(ref mTwistAxis1);
		stream.Read(ref mPoint2);
		stream.Read(ref mTwistAxis2);
		stream.Read(ref mHalfConeAngle);
	}
}

/// <summary>
/// A cone constraint constraints 2 bodies to a single point and limits the swing between the twist axis within a cone:
///
/// t1 . t2 &lt;= cos(theta)
///
/// Where:
///
/// t1 = twist axis of body 1.
/// t2 = twist axis of body 2.
/// theta = half cone angle (angle from the principal axis of the cone to the edge).
///
/// Calculating the Jacobian:
///
/// Constraint equation:
///
/// C = t1 . t2 - cos(theta)
///
/// Derivative:
///
/// d/dt C = d/dt (t1 . t2) = (d/dt t1) . t2 + t1 . (d/dt t2) = (w1 x t1) . t2 + t1 . (w2 x t2) = (t1 x t2) . w1 + (t2 x t1) . w2
///
/// d/dt C = J v = [0, -t2 x t1, 0, t2 x t1] [v1, w1, v2, w2]
///
/// Where J is the Jacobian.
///
/// Note that this is the exact same equation as used in AngleConstraintPart if we use t2 x t1 as the world space axis
/// </summary>
public sealed class ConeConstraint : TwoBodyConstraint
{
	/// <summary>
	/// Construct cone constraint
	/// </summary>
	public ConeConstraint(Body body1, Body body2, ConeConstraintSettings settings) :
		base(body1, body2, settings)
	{
		// Store limits
		SetHalfConeAngle(settings.mHalfConeAngle);

		// Initialize rotation axis to perpendicular of twist axis in case the angle between the twist axis is 0 in the first frame
		mWorldSpaceRotationAxis = settings.mTwistAxis1.GetNormalizedPerpendicular();

		if (settings.mSpace == EConstraintSpace.WorldSpace)
		{
			// If all properties were specified in world space, take them to local space now
			RMat44 inv_transform1 = body1.GetInverseCenterOfMassTransform();
			mLocalSpacePosition1 = (Vec3)(inv_transform1 * settings.mPoint1);
			mLocalSpaceTwistAxis1 = inv_transform1.Multiply3x3(settings.mTwistAxis1);

			RMat44 inv_transform2 = body2.GetInverseCenterOfMassTransform();
			mLocalSpacePosition2 = (Vec3)(inv_transform2 * settings.mPoint2);
			mLocalSpaceTwistAxis2 = inv_transform2.Multiply3x3(settings.mTwistAxis2);
		}
		else
		{
			// Properties already in local space
			mLocalSpacePosition1 = (Vec3)settings.mPoint1;
			mLocalSpacePosition2 = (Vec3)settings.mPoint2;
			mLocalSpaceTwistAxis1 = settings.mTwistAxis1;
			mLocalSpaceTwistAxis2 = settings.mTwistAxis2;

			// If they were in local space, we need to take the initial rotation axis to world space
			mWorldSpaceRotationAxis = body1.GetRotation() * mWorldSpaceRotationAxis;
		}
	}

	public override EConstraintSubType GetSubType() => EConstraintSubType.Cone;

	public override void NotifyShapeChanged(in BodyID bodyID, Vec3Arg deltaCOM)
	{
		if (mBody1.GetID() == bodyID)
			mLocalSpacePosition1 -= deltaCOM;
		else if (mBody2.GetID() == bodyID)
			mLocalSpacePosition2 -= deltaCOM;
	}

	// Internal helper function to calculate the values below
	private void CalculateRotationConstraintProperties(Mat44Arg rotation1, Mat44Arg rotation2)
	{
		// Rotation is along the cross product of both twist axis
		Vec3 twist1 = rotation1.Multiply3x3(mLocalSpaceTwistAxis1);
		Vec3 twist2 = rotation2.Multiply3x3(mLocalSpaceTwistAxis2);

		// Calculate dot product between twist axis, if it's smaller than the cone angle we need to correct
		mCosTheta = twist1.Dot(twist2);
		if (mCosTheta < mCosHalfConeAngle)
		{
			// Rotation axis is defined by the two twist axis
			Vec3 rot_axis = twist2.Cross(twist1);

			// If we can't find a rotation axis because the twist is too small, we'll use last frame's rotation axis
			float len = rot_axis.Length();
			if (len > 0.0f)
				mWorldSpaceRotationAxis = rot_axis / len;

			mAngleConstraintPart.CalculateConstraintProperties(mBody1, mBody2, mWorldSpaceRotationAxis);
		}
		else
			mAngleConstraintPart.Deactivate();
	}

	public override void SetupVelocityConstraint(float deltaTime)
	{
		Mat44 rotation1 = Mat44.sRotation(mBody1.GetRotation());
		Mat44 rotation2 = Mat44.sRotation(mBody2.GetRotation());
		mPointConstraintPart.CalculateConstraintProperties(mBody1, rotation1, mLocalSpacePosition1, mBody2, rotation2, mLocalSpacePosition2);
		CalculateRotationConstraintProperties(rotation1, rotation2);
	}

	public override void ResetWarmStart()
	{
		mPointConstraintPart.Deactivate();
		mAngleConstraintPart.Deactivate();
	}

	public override void WarmStartVelocityConstraint(float warmStartImpulseRatio)
	{
		// Warm starting: Apply previous frame impulse
		mPointConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);
		mAngleConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);
	}

	public override bool SolveVelocityConstraint(float deltaTime)
	{
		bool pos = mPointConstraintPart.SolveVelocityConstraint(mBody1, mBody2);

		bool rot = false;
		if (mAngleConstraintPart.IsActive())
			rot = mAngleConstraintPart.SolveVelocityConstraint(mBody1, mBody2, mWorldSpaceRotationAxis, 0, FLT_MAX);

		return pos || rot;
	}

	public override bool SolvePositionConstraint(float deltaTime, float baumgarte)
	{
		mPointConstraintPart.CalculateConstraintProperties(mBody1, Mat44.sRotation(mBody1.GetRotation()), mLocalSpacePosition1, mBody2, Mat44.sRotation(mBody2.GetRotation()), mLocalSpacePosition2);
		bool pos = mPointConstraintPart.SolvePositionConstraint(mBody1, mBody2, baumgarte);

		bool rot = false;
		CalculateRotationConstraintProperties(Mat44.sRotation(mBody1.GetRotation()), Mat44.sRotation(mBody2.GetRotation()));
		if (mAngleConstraintPart.IsActive())
			rot = mAngleConstraintPart.SolvePositionConstraint(mBody1, mBody2, mCosTheta - mCosHalfConeAngle, baumgarte);

		return pos || rot;
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer renderer)
	{
		RMat44 transform1 = mBody1.GetCenterOfMassTransform();
		RMat44 transform2 = mBody2.GetCenterOfMassTransform();

		RVec3 p1 = transform1 * mLocalSpacePosition1;
		RVec3 p2 = transform2 * mLocalSpacePosition2;

		// Draw constraint
		renderer.DrawMarker(p1, Color.sRed, 0.1f);
		renderer.DrawMarker(p2, Color.sGreen, 0.1f);

		// Draw twist axis
		renderer.DrawLine(p1, p1 + mDrawConstraintSize * transform1.Multiply3x3(mLocalSpaceTwistAxis1), Color.sRed);
		renderer.DrawLine(p2, p2 + mDrawConstraintSize * transform2.Multiply3x3(mLocalSpaceTwistAxis2), Color.sGreen);
	}

	public override void DrawConstraintLimits(DebugRenderer renderer)
	{
		// Get constraint properties in world space
		RMat44 transform1 = mBody1.GetCenterOfMassTransform();
		RVec3 position1 = transform1 * mLocalSpacePosition1;
		Vec3 twist_axis1 = transform1.Multiply3x3(mLocalSpaceTwistAxis1);
		Vec3 normal_axis1 = transform1.Multiply3x3(mLocalSpaceTwistAxis1.GetNormalizedPerpendicular());

		renderer.DrawOpenCone(position1, twist_axis1, normal_axis1, ACos(mCosHalfConeAngle), mDrawConstraintSize * mCosHalfConeAngle, Color.sPurple, DebugRenderer.ECastShadow.Off);
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		mPointConstraintPart.SaveState(stream);
		mAngleConstraintPart.SaveState(stream);
		stream.Write(mWorldSpaceRotationAxis); // When twist is too small, the rotation is used from last frame so we need to store it
	}

	public override void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		mPointConstraintPart.RestoreState(stream);
		mAngleConstraintPart.RestoreState(stream);
		stream.Read(ref mWorldSpaceRotationAxis);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		ConeConstraintSettings settings = new();
		ToConstraintSettings(settings);
		settings.mSpace = EConstraintSpace.LocalToBodyCOM;
		settings.mPoint1 = (RVec3)mLocalSpacePosition1;
		settings.mTwistAxis1 = mLocalSpaceTwistAxis1;
		settings.mPoint2 = (RVec3)mLocalSpacePosition2;
		settings.mTwistAxis2 = mLocalSpaceTwistAxis2;
		settings.mHalfConeAngle = ACos(mCosHalfConeAngle);
		return settings;
	}

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix()
	{
		Vec3 perp = mLocalSpaceTwistAxis1.GetNormalizedPerpendicular();
		Vec3 perp2 = mLocalSpaceTwistAxis1.Cross(perp);
		return new Mat44(new Vec4(mLocalSpaceTwistAxis1, 0), new Vec4(perp, 0), new Vec4(perp2, 0), new Vec4(mLocalSpacePosition1, 1));
	}

	public override Mat44 GetConstraintToBody2Matrix()
	{
		// Note: Incorrect in rotation around the twist axis (the perpendicular does not match that of body 1),
		// this should not matter as we're not limiting rotation around the twist axis.
		Vec3 perp = mLocalSpaceTwistAxis2.GetNormalizedPerpendicular();
		Vec3 perp2 = mLocalSpaceTwistAxis2.Cross(perp);
		return new Mat44(new Vec4(mLocalSpaceTwistAxis2, 0), new Vec4(perp, 0), new Vec4(perp2, 0), new Vec4(mLocalSpacePosition2, 1));
	}

	/// <summary>
	/// Update maximum angle between body 1 and 2 (see ConeConstraintSettings)
	/// </summary>
	public void SetHalfConeAngle(float halfConeAngle)
	{
		JPH.Assert(halfConeAngle >= 0.0f && halfConeAngle <= JPH_PI);
		mCosHalfConeAngle = Cos(halfConeAngle);
	}

	public float GetCosHalfConeAngle() => mCosHalfConeAngle;

	/// <summary>
	/// @name Get Lagrange multiplier from last physics update (the linear/angular impulse applied to satisfy the constraint)
	/// </summary>
	public Vec3 GetTotalLambdaPosition() => mPointConstraintPart.GetTotalLambda();

	public float GetTotalLambdaRotation() => mAngleConstraintPart.GetTotalLambda();

	// CONFIGURATION PROPERTIES FOLLOW

	// Local space constraint positions
	private Vec3 mLocalSpacePosition1;
	private Vec3 mLocalSpacePosition2;

	// Local space constraint axis
	private Vec3 mLocalSpaceTwistAxis1;
	private Vec3 mLocalSpaceTwistAxis2;

	// Angular limits
	private float mCosHalfConeAngle;

	// RUN TIME PROPERTIES FOLLOW

	// Axis and angle of rotation between the two bodies
	private Vec3 mWorldSpaceRotationAxis;
	private float mCosTheta;

	// The constraint parts
	private PointConstraintPart mPointConstraintPart;
	private AngleConstraintPart mAngleConstraintPart;
}
