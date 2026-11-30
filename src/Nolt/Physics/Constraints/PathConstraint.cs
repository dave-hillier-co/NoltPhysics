// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

// GCC complains about the 'Free' value conflicting with the 'Free' method
/// <summary>
/// How to constrain the rotation of the body to a PathConstraint
/// </summary>
public enum EPathRotationConstraintType
{
	/// <summary>
	/// Do not constrain the rotation of the body at all
	/// </summary>
	Free,

	/// <summary>
	/// Only allow rotation around the tangent vector (following the path)
	/// </summary>
	ConstrainAroundTangent,

	/// <summary>
	/// Only allow rotation around the normal vector (perpendicular to the path)
	/// </summary>
	ConstrainAroundNormal,

	/// <summary>
	/// Only allow rotation around the binormal vector (perpendicular to the path)
	/// </summary>
	ConstrainAroundBinormal,

	/// <summary>
	/// Fully constrain the rotation of body 2 to the path (following the tangent and normal of the path)
	/// </summary>
	ConstrainToPath,

	/// <summary>
	/// Fully constrain the rotation of the body 2 to the rotation of body 1
	/// </summary>
	FullyConstrained,
}

/// <summary>
/// Path constraint settings, used to constrain the degrees of freedom between two bodies to a path
///
/// The requirements of the path are that:
/// * Tangent, normal and bi-normal form an orthonormal basis with: tangent cross bi-normal = normal
/// * The path points along the tangent vector
/// * The path is continuous so doesn't contain any sharp corners
///
/// The reason for all this is that the constraint acts like a slider constraint with the sliding axis being the tangent vector (the assumption here is that delta time will be small enough so that the path is linear for that delta time).
/// </summary>
public sealed class PathConstraintSettings : TwoBodyConstraintSettings
{
	// See: ConstraintSettings::SaveBinaryState
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		mPath.SaveBinaryState(inStream);
		inStream.Write(mPathPosition);
		inStream.Write(mPathRotation);
		inStream.Write(mPathFraction);
		inStream.Write(mMaxFrictionForce);
		inStream.Write(mRotationConstraintType);
		mPositionMotorSettings.SaveBinaryState(inStream);
	}

	/// <summary>
	/// Create an instance of this constraint
	/// </summary>
	public override TwoBodyConstraint Create(Body inBody1, Body inBody2)
	{
		return new PathConstraint(inBody1, inBody2, this);
	}

	/// <summary>
	/// The path that constrains the two bodies
	/// </summary>
	[Serialize(0)]
	public PathConstraintPath mPath;

	/// <summary>
	/// The position of the path start relative to world transform of body 1
	/// </summary>
	[Serialize(1)]
	public Vec3 mPathPosition = Vec3.sZero();

	/// <summary>
	/// The rotation of the path start relative to world transform of body 1
	/// </summary>
	[Serialize(2)]
	public Quat mPathRotation = Quat.sIdentity();

	/// <summary>
	/// The fraction along the path that corresponds to the initial position of body 2. Usually this is 0, the beginning of the path. But if you want to start an object halfway the path you can calculate this with mPath-&gt;GetClosestPoint(point on path to attach body to).
	/// </summary>
	[Serialize(3)]
	public float mPathFraction = 0.0f;

	/// <summary>
	/// Maximum amount of friction force to apply (N) when not driven by a motor.
	/// </summary>
	[Serialize(4)]
	public float mMaxFrictionForce = 0.0f;

	/// <summary>
	/// In case the constraint is powered, this determines the motor settings along the path
	/// </summary>
	[Serialize(5)]
	public MotorSettings mPositionMotorSettings;

	/// <summary>
	/// How to constrain the rotation of the body to the path
	/// </summary>
	[Serialize(6)]
	public EPathRotationConstraintType mRotationConstraintType = EPathRotationConstraintType.Free;

	// See: ConstraintSettings::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		Result<PathConstraintPath> result = PathConstraintPath.sRestoreFromBinaryState(inStream);
		if (!result.HasError())
			mPath = result.Get();
		inStream.Read(ref mPathPosition);
		inStream.Read(ref mPathRotation);
		inStream.Read(ref mPathFraction);
		inStream.Read(ref mMaxFrictionForce);
		inStream.Read(ref mRotationConstraintType);
		mPositionMotorSettings.RestoreBinaryState(inStream);
	}
}

/// <summary>
/// Path constraint, used to constrain the degrees of freedom between two bodies to a path
/// </summary>
public sealed class PathConstraint : TwoBodyConstraint
{
	/// <summary>
	/// Construct point constraint
	/// </summary>
	public PathConstraint(Body inBody1, Body inBody2, PathConstraintSettings inSettings) :
		base(inBody1, inBody2, inSettings)
	{
		mRotationConstraintType = inSettings.mRotationConstraintType;
		mMaxFrictionForce = inSettings.mMaxFrictionForce;
		mPositionMotorSettings = inSettings.mPositionMotorSettings;

		// Calculate transform that takes us from the path start to center of mass space of body 1
		mPathToBody1 = Mat44.sRotationTranslation(inSettings.mPathRotation, inSettings.mPathPosition - inBody1.GetShape().GetCenterOfMass());

		SetPath(inSettings.mPath, inSettings.mPathFraction);
	}

	// Generic interface of a constraint
	public override EConstraintSubType GetSubType()
	{
		return EConstraintSubType.Path;
	}

	public override void NotifyShapeChanged(in BodyID inBodyID, Vec3Arg inDeltaCOM)
	{
		if (mBody1.GetID() == inBodyID)
			mPathToBody1.SetTranslation(mPathToBody1.GetTranslation() - inDeltaCOM);
		else if (mBody2.GetID() == inBodyID)
			mPathToBody2.SetTranslation(mPathToBody2.GetTranslation() - inDeltaCOM);
	}

	public override void SetupVelocityConstraint(float inDeltaTime)
	{
		CalculateConstraintProperties(inDeltaTime);
	}

	public override void ResetWarmStart()
	{
		mPositionMotorConstraintPart.Deactivate();
		mPositionConstraintPart.Deactivate();
		mPositionLimitsConstraintPart.Deactivate();
		mHingeConstraintPart.Deactivate();
		mRotationConstraintPart.Deactivate();
	}

	public override void WarmStartVelocityConstraint(float inWarmStartImpulseRatio)
	{
		// Warm starting: Apply previous frame impulse
		mPositionMotorConstraintPart.WarmStart(mBody1, mBody2, mPathTangent, inWarmStartImpulseRatio);
		mPositionConstraintPart.WarmStart(mBody1, mBody2, mPathNormal, mPathBinormal, inWarmStartImpulseRatio);
		mPositionLimitsConstraintPart.WarmStart(mBody1, mBody2, mPathTangent, inWarmStartImpulseRatio);

		switch (mRotationConstraintType)
		{
		case EPathRotationConstraintType.Free:
			// No rotational limits
			break;

		case EPathRotationConstraintType.ConstrainAroundTangent:
		case EPathRotationConstraintType.ConstrainAroundNormal:
		case EPathRotationConstraintType.ConstrainAroundBinormal:
			mHingeConstraintPart.WarmStart(mBody1, mBody2, inWarmStartImpulseRatio);
			break;

		case EPathRotationConstraintType.ConstrainToPath:
		case EPathRotationConstraintType.FullyConstrained:
			mRotationConstraintPart.WarmStart(mBody1, mBody2, inWarmStartImpulseRatio);
			break;
		}
	}

	public override bool SolveVelocityConstraint(float inDeltaTime)
	{
		// Solve motor
		bool motor = false;
		if (mPositionMotorConstraintPart.IsActive())
		{
			switch (mPositionMotorState)
			{
			case EMotorState.Off:
				{
					float max_lambda = mMaxFrictionForce * inDeltaTime;
					motor = mPositionMotorConstraintPart.SolveVelocityConstraint(mBody1, mBody2, mPathTangent, -max_lambda, max_lambda);
					break;
				}

			case EMotorState.Velocity:
			case EMotorState.Position:
			case EMotorState.PositionAndVelocity:
				motor = mPositionMotorConstraintPart.SolveVelocityConstraint(mBody1, mBody2, mPathTangent, inDeltaTime * mPositionMotorSettings.mMinForceLimit, inDeltaTime * mPositionMotorSettings.mMaxForceLimit);
				break;
			}
		}

		// Solve position constraint along 2 axis
		bool pos = mPositionConstraintPart.SolveVelocityConstraint(mBody1, mBody2, mPathNormal, mPathBinormal);

		// Solve limits along path axis
		bool limit = false;
		if (mPositionLimitsConstraintPart.IsActive())
		{
			if (mPathFraction <= 0.0f)
				limit = mPositionLimitsConstraintPart.SolveVelocityConstraint(mBody1, mBody2, mPathTangent, 0, FLT_MAX);
			else
			{
				JPH.Assert(mPathFraction >= mPath.GetPathMaxFraction());
				limit = mPositionLimitsConstraintPart.SolveVelocityConstraint(mBody1, mBody2, mPathTangent, -FLT_MAX, 0);
			}
		}

		// Solve rotational constraint
		// Note, this is not entirely correct, we should apply a velocity constraint so that the body will actually follow the path
		// by looking at the derivative of the tangent, normal or binormal but we don't. This means the position constraint solver
		// will need to correct the orientation error that builds up, which in turn means that the simulation is not physically correct.
		bool rot = false;
		switch (mRotationConstraintType)
		{
		case EPathRotationConstraintType.Free:
			// No rotational limits
			break;

		case EPathRotationConstraintType.ConstrainAroundTangent:
		case EPathRotationConstraintType.ConstrainAroundNormal:
		case EPathRotationConstraintType.ConstrainAroundBinormal:
			rot = mHingeConstraintPart.SolveVelocityConstraint(mBody1, mBody2);
			break;

		case EPathRotationConstraintType.ConstrainToPath:
		case EPathRotationConstraintType.FullyConstrained:
			rot = mRotationConstraintPart.SolveVelocityConstraint(mBody1, mBody2);
			break;
		}

		return motor || pos || limit || rot;
	}

	public override bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte)
	{
		// Update constraint properties (bodies may have moved)
		CalculateConstraintProperties(inDeltaTime);

		// Solve position constraint along 2 axis
		bool pos = mPositionConstraintPart.SolvePositionConstraint(mBody1, mBody2, mU, mPathNormal, mPathBinormal, inBaumgarte);

		// Solve limits along path axis
		bool limit = false;
		if (mPositionLimitsConstraintPart.IsActive())
		{
			if (mPathFraction <= 0.0f)
				limit = mPositionLimitsConstraintPart.SolvePositionConstraint(mBody1, mBody2, mPathTangent, mU.Dot(mPathTangent), inBaumgarte);
			else
			{
				JPH.Assert(mPathFraction >= mPath.GetPathMaxFraction());
				limit = mPositionLimitsConstraintPart.SolvePositionConstraint(mBody1, mBody2, mPathTangent, mU.Dot(mPathTangent), inBaumgarte);
			}
		}

		// Solve rotational constraint
		bool rot = false;
		switch (mRotationConstraintType)
		{
		case EPathRotationConstraintType.Free:
			// No rotational limits
			break;

		case EPathRotationConstraintType.ConstrainAroundTangent:
		case EPathRotationConstraintType.ConstrainAroundNormal:
		case EPathRotationConstraintType.ConstrainAroundBinormal:
			rot = mHingeConstraintPart.SolvePositionConstraint(mBody1, mBody2, inBaumgarte);
			break;

		case EPathRotationConstraintType.ConstrainToPath:
		case EPathRotationConstraintType.FullyConstrained:
			rot = mRotationConstraintPart.SolvePositionConstraint(mBody1, mBody2, mInvInitialOrientation, inBaumgarte);
			break;
		}

		return pos || limit || rot;
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer inRenderer)
	{
		if (mPath != null)
		{
			// Draw the path in world space
			RMat44 path_to_world = mBody1.GetCenterOfMassTransform() * mPathToBody1;
			mPath.DrawPath(inRenderer, path_to_world);

			// Draw anchor point of both bodies in world space
			RVec3 x1 = mBody1.GetCenterOfMassPosition() + mR1;
			RVec3 x2 = mBody2.GetCenterOfMassPosition() + mR2;
			inRenderer.DrawMarker(x1, Color.sYellow, 0.1f);
			inRenderer.DrawMarker(x2, Color.sYellow, 0.1f);
			inRenderer.DrawArrow(x1, x1 + mPathTangent, Color.sBlue, 0.1f);
			inRenderer.DrawArrow(x1, x1 + mPathNormal, Color.sRed, 0.1f);
			inRenderer.DrawArrow(x1, x1 + mPathBinormal, Color.sGreen, 0.1f);
			inRenderer.DrawText3D(x1, string.Create(CultureInfo.InvariantCulture, $"{(double)mPathFraction:F1}"));

			// Draw motor
			if (IsPositionMotor(mPositionMotorState))
			{
				// Draw target marker
				Vec3 position, tangent, normal, binormal;
				mPath.GetPointOnPath(mTargetPathFraction, out position, out tangent, out normal, out binormal);
				inRenderer.DrawMarker(path_to_world * position, Color.sYellow, 1.0f);
			}

			if (IsVelocityMotor(mPositionMotorState))
			{
				RVec3 position = mBody2.GetCenterOfMassPosition() + mR2;
				inRenderer.DrawArrow(position, position + mPathTangent * mTargetVelocity, Color.sRed, 0.1f);
			}
		}
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder inStream)
	{
		base.SaveState(inStream);

		mPositionConstraintPart.SaveState(inStream);
		mPositionLimitsConstraintPart.SaveState(inStream);
		mPositionMotorConstraintPart.SaveState(inStream);
		mHingeConstraintPart.SaveState(inStream);
		mRotationConstraintPart.SaveState(inStream);

		inStream.Write(mMaxFrictionForce);
		inStream.Write(mPositionMotorSettings);
		inStream.Write(mPositionMotorState);
		inStream.Write(mTargetVelocity);
		inStream.Write(mTargetPathFraction);
		inStream.Write(mPathFraction);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		base.RestoreState(inStream);

		mPositionConstraintPart.RestoreState(inStream);
		mPositionLimitsConstraintPart.RestoreState(inStream);
		mPositionMotorConstraintPart.RestoreState(inStream);
		mHingeConstraintPart.RestoreState(inStream);
		mRotationConstraintPart.RestoreState(inStream);

		inStream.Read(ref mMaxFrictionForce);
		inStream.Read(ref mPositionMotorSettings);
		inStream.Read(ref mPositionMotorState);
		inStream.Read(ref mTargetVelocity);
		inStream.Read(ref mTargetPathFraction);
		inStream.Read(ref mPathFraction);
	}

	public override bool IsActive()
	{
		return base.IsActive() && mPath != null;
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		JPH.Assert(false); // Not implemented yet
		return null;
	}

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix()
	{
		return mPathToBody1;
	}

	public override Mat44 GetConstraintToBody2Matrix()
	{
		return mPathToBody2;
	}

	/// <summary>
	/// Update the path for this constraint
	/// </summary>
	public void SetPath(PathConstraintPath inPath, float inPathFraction)
	{
		mPath = inPath;
		mPathFraction = inPathFraction;

		if (mPath != null)
		{
			// Get the point on the path for this fraction
			Vec3 path_point, path_tangent, path_normal, path_binormal;
			mPath.GetPointOnPath(mPathFraction, out path_point, out path_tangent, out path_normal, out path_binormal);

			// Construct the matrix that takes us from the closest point on the path to body 2 center of mass space
			Mat44 closest_point_to_path = new(new Vec4(path_tangent, 0), new Vec4(path_binormal, 0), new Vec4(path_normal, 0), new Vec4(path_point, 1));
			Mat44 cp_to_body1 = mPathToBody1 * closest_point_to_path;
			mPathToBody2 = (mBody2.GetInverseCenterOfMassTransform() * mBody1.GetCenterOfMassTransform()).ToMat44() * cp_to_body1;

			// Calculate initial orientation
			if (mRotationConstraintType == EPathRotationConstraintType.FullyConstrained)
				mInvInitialOrientation = RotationEulerConstraintPart.sGetInvInitialOrientation(mBody1, mBody2);
		}
	}

	/// <summary>
	/// Access to the current path
	/// </summary>
	public PathConstraintPath GetPath()
	{
		return mPath;
	}

	/// <summary>
	/// Access to the current fraction along the path e [0, GetPath()-&gt;GetMaxPathFraction()]
	/// </summary>
	public float GetPathFraction()
	{
		return mPathFraction;
	}

	/// <summary>
	/// Friction control
	/// </summary>
	public void SetMaxFrictionForce(float inFrictionForce)
	{
		mMaxFrictionForce = inFrictionForce;
	}

	public float GetMaxFrictionForce()
	{
		return mMaxFrictionForce;
	}

	/// <summary>
	/// Position motor settings
	/// </summary>
	public ref MotorSettings GetPositionMotorSettings()
	{
		return ref mPositionMotorSettings;
	}

	// The C++ const overload returns ref readonly and differs only by return kind, which C# cannot overload, so the single ref overload above serves both
	// public ref readonly MotorSettings GetPositionMotorSettings() { return ref mPositionMotorSettings; }

	// Position motor controls (drives body 2 along the path)
	public void SetPositionMotorState(EMotorState inState)
	{
		JPH.Assert(inState == EMotorState.Off || mPositionMotorSettings.IsValid());
		mPositionMotorState = inState;
	}

	public EMotorState GetPositionMotorState()
	{
		return mPositionMotorState;
	}

	public void SetTargetVelocity(float inVelocity)
	{
		mTargetVelocity = inVelocity;
	}

	public float GetTargetVelocity()
	{
		return mTargetVelocity;
	}

	public void SetTargetPathFraction(float inFraction)
	{
		JPH.Assert(mPath.IsLooping() || (inFraction >= 0.0f && inFraction <= mPath.GetPathMaxFraction()));
		mTargetPathFraction = inFraction;
	}

	public float GetTargetPathFraction()
	{
		return mTargetPathFraction;
	}

	/// <summary>
	/// @name Get Lagrange multiplier from last physics update (the linear/angular impulse applied to satisfy the constraint)
	/// </summary>
	public Vector_2 GetTotalLambdaPosition()
	{
		return mPositionConstraintPart.GetTotalLambda();
	}

	public float GetTotalLambdaPositionLimits()
	{
		return mPositionLimitsConstraintPart.GetTotalLambda();
	}

	public float GetTotalLambdaMotor()
	{
		return mPositionMotorConstraintPart.GetTotalLambda();
	}

	public Vector_2 GetTotalLambdaRotationHinge()
	{
		return mHingeConstraintPart.GetTotalLambda();
	}

	public Vec3 GetTotalLambdaRotation()
	{
		return mRotationConstraintPart.GetTotalLambda();
	}

	// Internal helper function to calculate the values below
	private void CalculateConstraintProperties(float inDeltaTime)
	{
		// Get transforms of body 1 and 2
		RMat44 transform1 = mBody1.GetCenterOfMassTransform();
		RMat44 transform2 = mBody2.GetCenterOfMassTransform();

		// Get the transform of the path transform as seen from body 1 in world space
		RMat44 path_to_world_1 = transform1 * mPathToBody1;

		// Get the transform of from the point on path that body 2 is attached to in world space
		RMat44 path_to_world_2 = transform2 * mPathToBody2;

		// Calculate new closest point on path
		RVec3 position2 = path_to_world_2.GetTranslation();
		Vec3 position2_local_to_path = (Vec3)(path_to_world_1.InversedRotationTranslation() * position2);
		mPathFraction = mPath.GetClosestPoint(position2_local_to_path, mPathFraction);

		// Get the point on the path for this fraction
		Vec3 path_point, path_tangent, path_normal, path_binormal;
		mPath.GetPointOnPath(mPathFraction, out path_point, out path_tangent, out path_normal, out path_binormal);

		// Calculate R1 and R2
		RVec3 path_point_ws = path_to_world_1 * path_point;
		mR1 = (Vec3)(path_point_ws - mBody1.GetCenterOfMassPosition());
		mR2 = (Vec3)(position2 - mBody2.GetCenterOfMassPosition());

		// Calculate U = X2 + R2 - X1 - R1
		mU = (Vec3)(position2 - path_point_ws);

		// Calculate world space normals
		mPathNormal = path_to_world_1.Multiply3x3(path_normal);
		mPathBinormal = path_to_world_1.Multiply3x3(path_binormal);

		// Calculate slide axis
		mPathTangent = path_to_world_1.Multiply3x3(path_tangent);

		// Prepare constraint part for position constraint to slide along the path
		mPositionConstraintPart.CalculateConstraintProperties(mBody1, transform1.GetRotation(), mR1 + mU, mBody2, transform2.GetRotation(), mR2, mPathNormal, mPathBinormal);

		// Check if closest point is on the boundary of the path and if so apply limit
		if (!mPath.IsLooping() && (mPathFraction <= 0.0f || mPathFraction >= mPath.GetPathMaxFraction()))
			mPositionLimitsConstraintPart.CalculateConstraintProperties(mBody1, mR1 + mU, mBody2, mR2, mPathTangent);
		else
			mPositionLimitsConstraintPart.Deactivate();

		// Prepare rotation constraint part
		switch (mRotationConstraintType)
		{
		case EPathRotationConstraintType.Free:
			// No rotational limits
			break;

		case EPathRotationConstraintType.ConstrainAroundTangent:
			mHingeConstraintPart.CalculateConstraintProperties(mBody1, transform1.GetRotation(), mPathTangent, mBody2, transform2.GetRotation(), path_to_world_2.GetAxisX());
			break;

		case EPathRotationConstraintType.ConstrainAroundNormal:
			mHingeConstraintPart.CalculateConstraintProperties(mBody1, transform1.GetRotation(), mPathNormal, mBody2, transform2.GetRotation(), path_to_world_2.GetAxisZ());
			break;

		case EPathRotationConstraintType.ConstrainAroundBinormal:
			mHingeConstraintPart.CalculateConstraintProperties(mBody1, transform1.GetRotation(), mPathBinormal, mBody2, transform2.GetRotation(), path_to_world_2.GetAxisY());
			break;

		case EPathRotationConstraintType.ConstrainToPath:
			// We need to calculate the inverse of the rotation from body 1 to body 2 for the current path position (see: RotationEulerConstraintPart::sGetInvInitialOrientation)
			// RotationBody2 = RotationBody1 * InitialOrientation <=> InitialOrientation^-1 = RotationBody2^-1 * RotationBody1
			// We can express RotationBody2 in terms of RotationBody1: RotationBody2 = RotationBody1 * PathToBody1 * RotationClosestPointOnPath * PathToBody2^-1
			// Combining these two: InitialOrientation^-1 = PathToBody2 * (PathToBody1 * RotationClosestPointOnPath)^-1
			mInvInitialOrientation = mPathToBody2.Multiply3x3RightTransposed(mPathToBody1.Multiply3x3(new Mat44(new Vec4(path_tangent, 0), new Vec4(path_binormal, 0), new Vec4(path_normal, 0), Vec4.sZero()))).GetQuaternion();
			goto case EPathRotationConstraintType.FullyConstrained;

		case EPathRotationConstraintType.FullyConstrained:
			mRotationConstraintPart.CalculateConstraintProperties(mBody1, transform1.GetRotation(), mBody2, transform2.GetRotation());
			break;
		}

		// Motor properties
		switch (mPositionMotorState)
		{
		case EMotorState.Off:
			if (mMaxFrictionForce > 0.0f)
				mPositionMotorConstraintPart.CalculateConstraintProperties(mBody1, mR1 + mU, mBody2, mR2, mPathTangent);
			else
				mPositionMotorConstraintPart.Deactivate();
			break;

		case EMotorState.Velocity:
			mPositionMotorConstraintPart.CalculateConstraintProperties(mBody1, mR1 + mU, mBody2, mR2, mPathTangent, -mTargetVelocity);
			break;

		case EMotorState.Position:
			if (mPositionMotorSettings.mSpringSettings.HasStiffness())
				mPositionMotorConstraintPart.CalculateConstraintPropertiesWithSettingsForMotor(inDeltaTime, mBody1, mR1 + mU, mBody2, mR2, mPathTangent, 0.0f, CalculateConstraintValue(), mPositionMotorSettings.mSpringSettings);
			else
				mPositionMotorConstraintPart.Deactivate();
			break;

		case EMotorState.PositionAndVelocity:
			if (mPositionMotorSettings.mSpringSettings.HasStiffnessOrDamping())
				mPositionMotorConstraintPart.CalculateConstraintPropertiesWithSettingsForMotor(inDeltaTime, mBody1, mR1 + mU, mBody2, mR2, mPathTangent, -mTargetVelocity, CalculateConstraintValue(), mPositionMotorSettings.mSpringSettings);
			else
				mPositionMotorConstraintPart.Deactivate();
			break;
		}
	}

	// Internal helper function to calculate the current constraint value C
	private float CalculateConstraintValue()
	{
		float c;
		if (mPath.IsLooping())
		{
			float max_fraction = mPath.GetPathMaxFraction();
			c = (mPathFraction - mTargetPathFraction) % max_fraction;
			float half_max_fraction = 0.5f * max_fraction;
			if (c > half_max_fraction)
				c -= max_fraction;
			else if (c < -half_max_fraction)
				c += max_fraction;
		}
		else
			c = mPathFraction - mTargetPathFraction;
		return c;
	}

	// CONFIGURATION PROPERTIES FOLLOW

	/// <summary>
	/// The path that attaches the two bodies
	/// </summary>
	private PathConstraintPath mPath;

	/// <summary>
	/// Transform that takes a quantity from path space to body 1 center of mass space
	/// </summary>
	private Mat44 mPathToBody1;

	/// <summary>
	/// Transform that takes a quantity from path space to body 2 center of mass space
	/// </summary>
	private Mat44 mPathToBody2;

	/// <summary>
	/// How to constrain the rotation of the path
	/// </summary>
	private readonly EPathRotationConstraintType mRotationConstraintType;

	// Friction
	private float mMaxFrictionForce;

	// Motor controls
	private MotorSettings mPositionMotorSettings;
	private EMotorState mPositionMotorState = EMotorState.Off;
	private float mTargetVelocity = 0.0f;
	private float mTargetPathFraction = 0.0f;

	// RUN TIME PROPERTIES FOLLOW

	// Positions where the point constraint acts on in world space
	private Vec3 mR1;
	private Vec3 mR2;

	// X2 + R2 - X1 - R1
	private Vec3 mU;

	// World space path tangent
	private Vec3 mPathTangent;

	// Normals to the path tangent
	private Vec3 mPathNormal;
	private Vec3 mPathBinormal;

	// Inverse of initial rotation from body 1 to body 2 in body 1 space (only used when rotation constraint type is FullyConstrained)
	private Quat mInvInitialOrientation;

	// Current fraction along the path where body 2 is attached
	private float mPathFraction = 0.0f;

	/// <summary>
	/// Constraint part that keeps the movement along the tangent of the path
	/// </summary>
	private DualAxisConstraintPart mPositionConstraintPart;

	/// <summary>
	/// Constraint part that prevents movement beyond the beginning and end of the path
	/// </summary>
	private AxisConstraintPart mPositionLimitsConstraintPart;

	/// <summary>
	/// Constraint to drive the object along the path or to apply friction
	/// </summary>
	private AxisConstraintPart mPositionMotorConstraintPart;

	/// <summary>
	/// Constraint part that removes 2 degrees of rotation freedom
	/// </summary>
	private HingeRotationConstraintPart mHingeConstraintPart;

	/// <summary>
	/// Constraint part that removes all rotational freedom
	/// </summary>
	private RotationEulerConstraintPart mRotationConstraintPart;
}
