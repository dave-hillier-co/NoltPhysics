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
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		inStream.Write(mSpace);
		inStream.Write(mPoint1);
		inStream.Write(mTwistAxis1);
		inStream.Write(mPoint2);
		inStream.Write(mTwistAxis2);
		inStream.Write(mHalfConeAngle);
	}

	/// <summary>
	/// Create an instance of this constraint
	/// </summary>
	public override TwoBodyConstraint Create(Body inBody1, Body inBody2)
	{
		return new ConeConstraint(inBody1, inBody2, this);
	}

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
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		inStream.Read(ref mSpace);
		inStream.Read(ref mPoint1);
		inStream.Read(ref mTwistAxis1);
		inStream.Read(ref mPoint2);
		inStream.Read(ref mTwistAxis2);
		inStream.Read(ref mHalfConeAngle);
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
	public ConeConstraint(Body inBody1, Body inBody2, ConeConstraintSettings inSettings) :
		base(inBody1, inBody2, inSettings)
	{
		// Store limits
		SetHalfConeAngle(inSettings.mHalfConeAngle);

		// Initialize rotation axis to perpendicular of twist axis in case the angle between the twist axis is 0 in the first frame
		mWorldSpaceRotationAxis = inSettings.mTwistAxis1.GetNormalizedPerpendicular();

		if (inSettings.mSpace == EConstraintSpace.WorldSpace)
		{
			// If all properties were specified in world space, take them to local space now
			RMat44 inv_transform1 = inBody1.GetInverseCenterOfMassTransform();
			mLocalSpacePosition1 = (Vec3)(inv_transform1 * inSettings.mPoint1);
			mLocalSpaceTwistAxis1 = inv_transform1.Multiply3x3(inSettings.mTwistAxis1);

			RMat44 inv_transform2 = inBody2.GetInverseCenterOfMassTransform();
			mLocalSpacePosition2 = (Vec3)(inv_transform2 * inSettings.mPoint2);
			mLocalSpaceTwistAxis2 = inv_transform2.Multiply3x3(inSettings.mTwistAxis2);
		}
		else
		{
			// Properties already in local space
			mLocalSpacePosition1 = (Vec3)inSettings.mPoint1;
			mLocalSpacePosition2 = (Vec3)inSettings.mPoint2;
			mLocalSpaceTwistAxis1 = inSettings.mTwistAxis1;
			mLocalSpaceTwistAxis2 = inSettings.mTwistAxis2;

			// If they were in local space, we need to take the initial rotation axis to world space
			mWorldSpaceRotationAxis = inBody1.GetRotation() * mWorldSpaceRotationAxis;
		}
	}

	public override EConstraintSubType GetSubType()
	{
		return EConstraintSubType.Cone;
	}

	public override void NotifyShapeChanged(in BodyID inBodyID, Vec3Arg inDeltaCOM)
	{
		if (mBody1.GetID() == inBodyID)
			mLocalSpacePosition1 -= inDeltaCOM;
		else if (mBody2.GetID() == inBodyID)
			mLocalSpacePosition2 -= inDeltaCOM;
	}

	// Internal helper function to calculate the values below
	private void CalculateRotationConstraintProperties(Mat44Arg inRotation1, Mat44Arg inRotation2)
	{
		// Rotation is along the cross product of both twist axis
		Vec3 twist1 = inRotation1.Multiply3x3(mLocalSpaceTwistAxis1);
		Vec3 twist2 = inRotation2.Multiply3x3(mLocalSpaceTwistAxis2);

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

	public override void SetupVelocityConstraint(float inDeltaTime)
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

	public override void WarmStartVelocityConstraint(float inWarmStartImpulseRatio)
	{
		// Warm starting: Apply previous frame impulse
		mPointConstraintPart.WarmStart(mBody1, mBody2, inWarmStartImpulseRatio);
		mAngleConstraintPart.WarmStart(mBody1, mBody2, inWarmStartImpulseRatio);
	}

	public override bool SolveVelocityConstraint(float inDeltaTime)
	{
		bool pos = mPointConstraintPart.SolveVelocityConstraint(mBody1, mBody2);

		bool rot = false;
		if (mAngleConstraintPart.IsActive())
			rot = mAngleConstraintPart.SolveVelocityConstraint(mBody1, mBody2, mWorldSpaceRotationAxis, 0, FLT_MAX);

		return pos || rot;
	}

	public override bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte)
	{
		mPointConstraintPart.CalculateConstraintProperties(mBody1, Mat44.sRotation(mBody1.GetRotation()), mLocalSpacePosition1, mBody2, Mat44.sRotation(mBody2.GetRotation()), mLocalSpacePosition2);
		bool pos = mPointConstraintPart.SolvePositionConstraint(mBody1, mBody2, inBaumgarte);

		bool rot = false;
		CalculateRotationConstraintProperties(Mat44.sRotation(mBody1.GetRotation()), Mat44.sRotation(mBody2.GetRotation()));
		if (mAngleConstraintPart.IsActive())
			rot = mAngleConstraintPart.SolvePositionConstraint(mBody1, mBody2, mCosTheta - mCosHalfConeAngle, inBaumgarte);

		return pos || rot;
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer inRenderer)
	{
		RMat44 transform1 = mBody1.GetCenterOfMassTransform();
		RMat44 transform2 = mBody2.GetCenterOfMassTransform();

		RVec3 p1 = transform1 * mLocalSpacePosition1;
		RVec3 p2 = transform2 * mLocalSpacePosition2;

		// Draw constraint
		inRenderer.DrawMarker(p1, Color.sRed, 0.1f);
		inRenderer.DrawMarker(p2, Color.sGreen, 0.1f);

		// Draw twist axis
		inRenderer.DrawLine(p1, p1 + mDrawConstraintSize * transform1.Multiply3x3(mLocalSpaceTwistAxis1), Color.sRed);
		inRenderer.DrawLine(p2, p2 + mDrawConstraintSize * transform2.Multiply3x3(mLocalSpaceTwistAxis2), Color.sGreen);
	}

	public override void DrawConstraintLimits(DebugRenderer inRenderer)
	{
		// Get constraint properties in world space
		RMat44 transform1 = mBody1.GetCenterOfMassTransform();
		RVec3 position1 = transform1 * mLocalSpacePosition1;
		Vec3 twist_axis1 = transform1.Multiply3x3(mLocalSpaceTwistAxis1);
		Vec3 normal_axis1 = transform1.Multiply3x3(mLocalSpaceTwistAxis1.GetNormalizedPerpendicular());

		inRenderer.DrawOpenCone(position1, twist_axis1, normal_axis1, ACos(mCosHalfConeAngle), mDrawConstraintSize * mCosHalfConeAngle, Color.sPurple, DebugRenderer.ECastShadow.Off);
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder inStream)
	{
		base.SaveState(inStream);

		mPointConstraintPart.SaveState(inStream);
		mAngleConstraintPart.SaveState(inStream);
		inStream.Write(mWorldSpaceRotationAxis); // When twist is too small, the rotation is used from last frame so we need to store it
	}

	public override void RestoreState(StateRecorder inStream)
	{
		base.RestoreState(inStream);

		mPointConstraintPart.RestoreState(inStream);
		mAngleConstraintPart.RestoreState(inStream);
		inStream.Read(ref mWorldSpaceRotationAxis);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		ConeConstraintSettings settings = new ConeConstraintSettings();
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
	public void SetHalfConeAngle(float inHalfConeAngle)
	{
		JPH.Assert(inHalfConeAngle >= 0.0f && inHalfConeAngle <= JPH_PI);
		mCosHalfConeAngle = Cos(inHalfConeAngle);
	}

	public float GetCosHalfConeAngle()
	{
		return mCosHalfConeAngle;
	}

	/// <summary>
	/// @name Get Lagrange multiplier from last physics update (the linear/angular impulse applied to satisfy the constraint)
	/// </summary>
	public Vec3 GetTotalLambdaPosition()
	{
		return mPointConstraintPart.GetTotalLambda();
	}

	public float GetTotalLambdaRotation()
	{
		return mAngleConstraintPart.GetTotalLambda();
	}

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
