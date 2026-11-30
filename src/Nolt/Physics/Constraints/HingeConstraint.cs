// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Hinge constraint settings, used to create a hinge constraint
/// </summary>
public sealed class HingeConstraintSettings : TwoBodyConstraintSettings
{
	// See: ConstraintSettings::SaveBinaryState
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(mSpace);
		stream.Write(mPoint1);
		stream.Write(mHingeAxis1);
		stream.Write(mNormalAxis1);
		stream.Write(mPoint2);
		stream.Write(mHingeAxis2);
		stream.Write(mNormalAxis2);
		stream.Write(mLimitsMin);
		stream.Write(mLimitsMax);
		stream.Write(mMaxFrictionTorque);
		mLimitsSpringSettings.SaveBinaryState(stream);
		mMotorSettings.SaveBinaryState(stream);
	}

	/// <summary>
	/// Create an instance of this constraint
	/// </summary>
	public override TwoBodyConstraint Create(Body body1, Body body2) => new HingeConstraint(body1, body2, this);

	/// <summary>
	/// This determines in which space the constraint is setup, all properties below should be in the specified space
	/// </summary>
	[Serialize(0)]
	public EConstraintSpace mSpace = EConstraintSpace.WorldSpace;

	/// <summary>
	/// Body 1 constraint reference frame (space determined by mSpace).
	/// Hinge axis is the axis where rotation is allowed.
	/// When the normal axis of both bodies align in world space, the hinge angle is defined to be 0.
	/// mHingeAxis1 and mNormalAxis1 should be perpendicular. mHingeAxis2 and mNormalAxis2 should also be perpendicular.
	/// If you configure the joint in world space and create both bodies with a relative rotation you want to be defined as zero,
	/// you can simply set mHingeAxis1 = mHingeAxis2 and mNormalAxis1 = mNormalAxis2.
	/// </summary>
	[Serialize(1)]
	public RVec3 mPoint1 = RVec3.sZero();
	[Serialize(2)]
	public Vec3 mHingeAxis1 = Vec3.sAxisY();
	[Serialize(3)]
	public Vec3 mNormalAxis1 = Vec3.sAxisX();

	/// <summary>
	/// Body 2 constraint reference frame (space determined by mSpace)
	/// </summary>
	[Serialize(4)]
	public RVec3 mPoint2 = RVec3.sZero();
	[Serialize(5)]
	public Vec3 mHingeAxis2 = Vec3.sAxisY();
	[Serialize(6)]
	public Vec3 mNormalAxis2 = Vec3.sAxisX();

	/// <summary>
	/// Rotation around the hinge axis will be limited between [mLimitsMin, mLimitsMax] where mLimitsMin e [-pi, 0] and mLimitsMax e [0, pi].
	/// Both angles are in radians.
	/// </summary>
	[Serialize(7)]
	public float mLimitsMin = -JPH_PI;
	[Serialize(8)]
	public float mLimitsMax = JPH_PI;

	/// <summary>
	/// When enabled, this makes the limits soft. When the constraint exceeds the limits, a spring force will pull it back.
	/// </summary>
	[Serialize(9)]
	public SpringSettings mLimitsSpringSettings = new();

	/// <summary>
	/// Maximum amount of torque (N m) to apply as friction when the constraint is not powered by a motor
	/// </summary>
	[Serialize(10)]
	public float mMaxFrictionTorque = 0.0f;

	/// <summary>
	/// In case the constraint is powered, this determines the motor settings around the hinge axis
	/// </summary>
	[Serialize(11)]
	public MotorSettings mMotorSettings = new();

	// See: ConstraintSettings::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mSpace);
		stream.Read(ref mPoint1);
		stream.Read(ref mHingeAxis1);
		stream.Read(ref mNormalAxis1);
		stream.Read(ref mPoint2);
		stream.Read(ref mHingeAxis2);
		stream.Read(ref mNormalAxis2);
		stream.Read(ref mLimitsMin);
		stream.Read(ref mLimitsMax);
		stream.Read(ref mMaxFrictionTorque);
		mLimitsSpringSettings.RestoreBinaryState(stream);
		mMotorSettings.RestoreBinaryState(stream);
	}
}

/// <summary>
/// A hinge constraint constrains 2 bodies on a single point and allows only a single axis of rotation
/// </summary>
public sealed class HingeConstraint : TwoBodyConstraint
{
	/// <summary>
	/// Construct hinge constraint
	/// </summary>
	public HingeConstraint(Body body1, Body body2, HingeConstraintSettings settings) : base(body1, body2, settings)
	{
		mMaxFrictionTorque = settings.mMaxFrictionTorque;
		mMotorSettings = settings.mMotorSettings;

		// Store limits
		JPH.Assert(settings.mLimitsMin != settings.mLimitsMax || settings.mLimitsSpringSettings.mFrequency > 0.0f, "Better use a fixed constraint in this case");
		SetLimits(settings.mLimitsMin, settings.mLimitsMax);

		// Store inverse of initial rotation from body 1 to body 2 in body 1 space
		mInvInitialOrientation = RotationEulerConstraintPart.sGetInvInitialOrientationXZ(settings.mNormalAxis1, settings.mHingeAxis1, settings.mNormalAxis2, settings.mHingeAxis2);

		if (settings.mSpace == EConstraintSpace.WorldSpace)
		{
			// If all properties were specified in world space, take them to local space now
			RMat44 inv_transform1 = body1.GetInverseCenterOfMassTransform();
			mLocalSpacePosition1 = (Vec3)(inv_transform1 * settings.mPoint1);
			mLocalSpaceHingeAxis1 = inv_transform1.Multiply3x3(settings.mHingeAxis1).Normalized();
			mLocalSpaceNormalAxis1 = inv_transform1.Multiply3x3(settings.mNormalAxis1).Normalized();

			RMat44 inv_transform2 = body2.GetInverseCenterOfMassTransform();
			mLocalSpacePosition2 = (Vec3)(inv_transform2 * settings.mPoint2);
			mLocalSpaceHingeAxis2 = inv_transform2.Multiply3x3(settings.mHingeAxis2).Normalized();
			mLocalSpaceNormalAxis2 = inv_transform2.Multiply3x3(settings.mNormalAxis2).Normalized();

			// Constraints were specified in world space, so we should have replaced c1 with q10^-1 c1 and c2 with q20^-1 c2
			// => r0^-1 = (q20^-1 c2) (q10^-1 c1)^1 = q20^-1 (c2 c1^-1) q10
			mInvInitialOrientation = body2.GetRotation().Conjugated() * mInvInitialOrientation * body1.GetRotation();
		}
		else
		{
			mLocalSpacePosition1 = (Vec3)settings.mPoint1;
			mLocalSpaceHingeAxis1 = settings.mHingeAxis1;
			mLocalSpaceNormalAxis1 = settings.mNormalAxis1;

			mLocalSpacePosition2 = (Vec3)settings.mPoint2;
			mLocalSpaceHingeAxis2 = settings.mHingeAxis2;
			mLocalSpaceNormalAxis2 = settings.mNormalAxis2;
		}

		// Store spring settings
		SetLimitsSpringSettings(settings.mLimitsSpringSettings);
	}

	// Generic interface of a constraint
	public override EConstraintSubType GetSubType() => EConstraintSubType.Hinge;

	public override void NotifyShapeChanged(in BodyID bodyID, Vec3Arg deltaCOM)
	{
		if (mBody1.GetID() == bodyID)
			mLocalSpacePosition1 -= deltaCOM;
		else if (mBody2.GetID() == bodyID)
			mLocalSpacePosition2 -= deltaCOM;
	}

	public override void SetupVelocityConstraint(float deltaTime)
	{
		// Cache constraint values that are valid until the bodies move
		Mat44 rotation1 = Mat44.sRotation(mBody1.GetRotation());
		Mat44 rotation2 = Mat44.sRotation(mBody2.GetRotation());
		mPointConstraintPart.CalculateConstraintProperties(mBody1, rotation1, mLocalSpacePosition1, mBody2, rotation2, mLocalSpacePosition2);
		mRotationConstraintPart.CalculateConstraintProperties(mBody1, rotation1, rotation1.Multiply3x3(mLocalSpaceHingeAxis1), mBody2, rotation2, rotation2.Multiply3x3(mLocalSpaceHingeAxis2));
		CalculateA1AndTheta();
		CalculateRotationLimitsConstraintProperties(deltaTime);
		CalculateMotorConstraintProperties(deltaTime);
	}

	public override void ResetWarmStart()
	{
		mMotorConstraintPart.Deactivate();
		mPointConstraintPart.Deactivate();
		mRotationConstraintPart.Deactivate();
		mRotationLimitsConstraintPart.Deactivate();
	}

	public override void WarmStartVelocityConstraint(float warmStartImpulseRatio)
	{
		// Warm starting: Apply previous frame impulse
		mMotorConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);
		mPointConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);
		mRotationConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);
		mRotationLimitsConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);
	}

	public override bool SolveVelocityConstraint(float deltaTime)
	{
		// Solve motor
		bool motor = false;
		if (mMotorConstraintPart.IsActive())
		{
			switch (mMotorState)
			{
			case EMotorState.Off:
				{
					float max_lambda = mMaxFrictionTorque * deltaTime;
					motor = mMotorConstraintPart.SolveVelocityConstraint(mBody1, mBody2, mA1, -max_lambda, max_lambda);
					break;
				}

			case EMotorState.Velocity:
			case EMotorState.Position:
			case EMotorState.PositionAndVelocity:
				motor = mMotorConstraintPart.SolveVelocityConstraint(mBody1, mBody2, mA1, deltaTime * mMotorSettings.mMinTorqueLimit, deltaTime * mMotorSettings.mMaxTorqueLimit);
				break;
			}
		}

		// Solve point constraint
		bool pos = mPointConstraintPart.SolveVelocityConstraint(mBody1, mBody2);

		// Solve rotation constraint
		bool rot = mRotationConstraintPart.SolveVelocityConstraint(mBody1, mBody2);

		// Solve rotation limits
		bool limit = false;
		if (mRotationLimitsConstraintPart.IsActive())
		{
			float min_lambda, max_lambda;
			if (mLimitsMin == mLimitsMax)
			{
				min_lambda = -FLT_MAX;
				max_lambda = FLT_MAX;
			}
			else if (IsMinLimitClosest())
			{
				min_lambda = 0.0f;
				max_lambda = FLT_MAX;
			}
			else
			{
				min_lambda = -FLT_MAX;
				max_lambda = 0.0f;
			}
			limit = mRotationLimitsConstraintPart.SolveVelocityConstraint(mBody1, mBody2, mA1, min_lambda, max_lambda);
		}

		return motor || pos || rot || limit;
	}

	public override bool SolvePositionConstraint(float deltaTime, float baumgarte)
	{
		// Motor operates on velocities only, don't call SolvePositionConstraint

		// Solve point constraint
		mPointConstraintPart.CalculateConstraintProperties(mBody1, Mat44.sRotation(mBody1.GetRotation()), mLocalSpacePosition1, mBody2, Mat44.sRotation(mBody2.GetRotation()), mLocalSpacePosition2);
		bool pos = mPointConstraintPart.SolvePositionConstraint(mBody1, mBody2, baumgarte);

		// Solve rotation constraint
		Mat44 rotation1 = Mat44.sRotation(mBody1.GetRotation()); // Note that previous call to GetRotation() is out of date since the rotation has changed
		Mat44 rotation2 = Mat44.sRotation(mBody2.GetRotation());
		mRotationConstraintPart.CalculateConstraintProperties(mBody1, rotation1, rotation1.Multiply3x3(mLocalSpaceHingeAxis1), mBody2, rotation2, rotation2.Multiply3x3(mLocalSpaceHingeAxis2));
		bool rot = mRotationConstraintPart.SolvePositionConstraint(mBody1, mBody2, baumgarte);

		// Solve rotation limits
		bool limit = false;
		if (mHasLimits && mLimitsSpringSettings.mFrequency <= 0.0f)
		{
			CalculateA1AndTheta();
			CalculateRotationLimitsConstraintProperties(deltaTime);
			if (mRotationLimitsConstraintPart.IsActive())
				limit = mRotationLimitsConstraintPart.SolvePositionConstraint(mBody1, mBody2, GetSmallestAngleToLimit(), baumgarte);
		}

		return pos || rot || limit;
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer renderer)
	{
		RMat44 transform1 = mBody1.GetCenterOfMassTransform();
		RMat44 transform2 = mBody2.GetCenterOfMassTransform();

		// Draw constraint
		RVec3 constraint_pos1 = transform1 * mLocalSpacePosition1;
		renderer.DrawMarker(constraint_pos1, Color.sRed, 0.1f);
		renderer.DrawLine(constraint_pos1, transform1 * (mLocalSpacePosition1 + mDrawConstraintSize * mLocalSpaceHingeAxis1), Color.sRed);

		RVec3 constraint_pos2 = transform2 * mLocalSpacePosition2;
		renderer.DrawMarker(constraint_pos2, Color.sGreen, 0.1f);
		renderer.DrawLine(constraint_pos2, transform2 * (mLocalSpacePosition2 + mDrawConstraintSize * mLocalSpaceHingeAxis2), Color.sGreen);
		renderer.DrawLine(constraint_pos2, transform2 * (mLocalSpacePosition2 + mDrawConstraintSize * mLocalSpaceNormalAxis2), Color.sWhite);
	}

	public override void DrawConstraintLimits(DebugRenderer renderer)
	{
		if (mHasLimits && mLimitsMax > mLimitsMin)
		{
			// Get constraint properties in world space
			RMat44 transform1 = mBody1.GetCenterOfMassTransform();
			RVec3 position1 = transform1 * mLocalSpacePosition1;
			Vec3 hinge_axis1 = transform1.Multiply3x3(mLocalSpaceHingeAxis1);
			Vec3 normal_axis1 = transform1.Multiply3x3(mLocalSpaceNormalAxis1);

			renderer.DrawPie(position1, mDrawConstraintSize, hinge_axis1, normal_axis1, mLimitsMin, mLimitsMax, Color.sPurple, DebugRenderer.ECastShadow.Off);
		}
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		mMotorConstraintPart.SaveState(stream);
		mRotationConstraintPart.SaveState(stream);
		mPointConstraintPart.SaveState(stream);
		mRotationLimitsConstraintPart.SaveState(stream);

		stream.Write(mMotorState);
		stream.Write(mTargetAngularVelocity);
		stream.Write(mTargetAngle);
	}

	public override void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		mMotorConstraintPart.RestoreState(stream);
		mRotationConstraintPart.RestoreState(stream);
		mPointConstraintPart.RestoreState(stream);
		mRotationLimitsConstraintPart.RestoreState(stream);

		stream.Read(ref mMotorState);
		stream.Read(ref mTargetAngularVelocity);
		stream.Read(ref mTargetAngle);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		HingeConstraintSettings settings = new();
		ToConstraintSettings(settings);
		settings.mSpace = EConstraintSpace.LocalToBodyCOM;
		settings.mPoint1 = (RVec3)mLocalSpacePosition1;
		settings.mHingeAxis1 = mLocalSpaceHingeAxis1;
		settings.mNormalAxis1 = mLocalSpaceNormalAxis1;
		settings.mPoint2 = (RVec3)mLocalSpacePosition2;
		settings.mHingeAxis2 = mLocalSpaceHingeAxis2;
		settings.mNormalAxis2 = mLocalSpaceNormalAxis2;
		settings.mLimitsMin = mLimitsMin;
		settings.mLimitsMax = mLimitsMax;
		settings.mLimitsSpringSettings = mLimitsSpringSettings;
		settings.mMaxFrictionTorque = mMaxFrictionTorque;
		settings.mMotorSettings = mMotorSettings;
		return settings;
	}

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix() => new Mat44(new Vec4(mLocalSpaceHingeAxis1, 0), new Vec4(mLocalSpaceNormalAxis1, 0), new Vec4(mLocalSpaceHingeAxis1.Cross(mLocalSpaceNormalAxis1), 0), new Vec4(mLocalSpacePosition1, 1));

	public override Mat44 GetConstraintToBody2Matrix() => new Mat44(new Vec4(mLocalSpaceHingeAxis2, 0), new Vec4(mLocalSpaceNormalAxis2, 0), new Vec4(mLocalSpaceHingeAxis2.Cross(mLocalSpaceNormalAxis2), 0), new Vec4(mLocalSpacePosition2, 1));

	/// <summary>
	/// Get the attachment point for body 1 relative to body 1 COM (transform by Body::GetCenterOfMassTransform to take to world space)
	/// </summary>
	public Vec3 GetLocalSpacePoint1() => mLocalSpacePosition1;

	/// <summary>
	/// Get the attachment point for body 2 relative to body 2 COM (transform by Body::GetCenterOfMassTransform to take to world space)
	/// </summary>
	public Vec3 GetLocalSpacePoint2() => mLocalSpacePosition2;

	// Local space hinge directions (transform direction by Body::GetCenterOfMassTransform to take to world space)
	public Vec3 GetLocalSpaceHingeAxis1() => mLocalSpaceHingeAxis1;

	public Vec3 GetLocalSpaceHingeAxis2() => mLocalSpaceHingeAxis2;

	// Local space normal directions (transform direction by Body::GetCenterOfMassTransform to take to world space)
	public Vec3 GetLocalSpaceNormalAxis1() => mLocalSpaceNormalAxis1;

	public Vec3 GetLocalSpaceNormalAxis2() => mLocalSpaceNormalAxis2;

	/// <summary>
	/// Get the current rotation angle from the rest position
	/// </summary>
	public float GetCurrentAngle()
	{
		// See: CalculateA1AndTheta
		Quat rotation1 = mBody1.GetRotation();
		Quat diff = mBody2.GetRotation() * mInvInitialOrientation * rotation1.Conjugated();
		return diff.GetRotationAngle(rotation1 * mLocalSpaceHingeAxis1);
	}

	// Friction control
	public void SetMaxFrictionTorque(float frictionTorque) => mMaxFrictionTorque = frictionTorque;

	public float GetMaxFrictionTorque() => mMaxFrictionTorque;

	// Motor settings
	public ref MotorSettings GetMotorSettings() => ref mMotorSettings;

	// const MotorSettings & GetMotorSettings() const { return mMotorSettings; }
	// public ref readonly MotorSettings GetMotorSettings()
	// {
	// 	return ref mMotorSettings;
	// }

	// Motor controls
	public void SetMotorState(EMotorState state)
	{
		JPH.Assert(state == EMotorState.Off || mMotorSettings.IsValid());
		mMotorState = state;
	}

	public EMotorState GetMotorState() => mMotorState;

	public void SetTargetAngularVelocity(float angularVelocity) => mTargetAngularVelocity = angularVelocity; // rad/s

	public float GetTargetAngularVelocity() => mTargetAngularVelocity;

	public void SetTargetAngle(float angle) => mTargetAngle = mHasLimits ? Clamp(angle, mLimitsMin, mLimitsMax) : angle; // rad

	public float GetTargetAngle() => mTargetAngle;

	/// <summary>
	/// Set the target orientation in body space (R2 = R1 * inOrientation, where R1 and R2 are the world space rotations for body 1 and 2).
	/// Calculates the local space target angle and calls SetTargetAngle. Motor state must be EMotorState::Position or EMotorState::PositionAndVelocity for this to have any effect.
	/// May set the wrong angle if inOrientation contains large rotations around other axis than the hinge axis.
	/// </summary>
	public void SetTargetOrientationBS(QuatArg orientation)
	{
		// See: CalculateA1AndTheta
		//
		// The rotation between body 1 and 2 can be written as:
		//
		// q2 = q1 rh1 r0
		//
		// where rh1 is a rotation around local hinge axis 1, also:
		//
		// q2 = q1 inOrientation
		//
		// This means:
		//
		// rh1 r0 = inOrientation <=> rh1 = inOrientation * r0^-1
		Quat rh1 = orientation * mInvInitialOrientation;
		SetTargetAngle(rh1.GetRotationAngle(mLocalSpaceHingeAxis1));
	}

	/// <summary>
	/// Update the rotation limits of the hinge, value in radians (see HingeConstraintSettings)
	/// </summary>
	public void SetLimits(float limitsMin, float limitsMax)
	{
		JPH.Assert(limitsMin <= 0.0f && limitsMin >= -JPH_PI);
		JPH.Assert(limitsMax >= 0.0f && limitsMax <= JPH_PI);
		mLimitsMin = limitsMin;
		mLimitsMax = limitsMax;
		mHasLimits = mLimitsMin > -JPH_PI || mLimitsMax < JPH_PI;
	}

	public float GetLimitsMin() => mLimitsMin;

	public float GetLimitsMax() => mLimitsMax;

	public bool HasLimits() => mHasLimits;

	/// <summary>
	/// Update the limits spring settings
	/// </summary>
	public ref SpringSettings GetLimitsSpringSettings() => ref mLimitsSpringSettings;

	// const SpringSettings & GetLimitsSpringSettings() const { return mLimitsSpringSettings; }
	// public ref readonly SpringSettings GetLimitsSpringSettings()
	// {
	// 	return ref mLimitsSpringSettings;
	// }

	public void SetLimitsSpringSettings(in SpringSettings limitsSpringSettings) => mLimitsSpringSettings = limitsSpringSettings;

	/// <summary>
	/// @name Get Lagrange multiplier from last physics update (the linear/angular impulse applied to satisfy the constraint)
	/// </summary>
	public Vec3 GetTotalLambdaPosition() => mPointConstraintPart.GetTotalLambda();

	public Vector_2 GetTotalLambdaRotation() => mRotationConstraintPart.GetTotalLambda();

	public float GetTotalLambdaRotationLimits() => mRotationLimitsConstraintPart.GetTotalLambda();

	public float GetTotalLambdaMotor() => mMotorConstraintPart.GetTotalLambda();

	// Internal helper function to calculate the values below
	private void CalculateA1AndTheta()
	{
		if (mHasLimits || mMotorState != EMotorState.Off || mMaxFrictionTorque > 0.0f)
		{
			Quat rotation1 = mBody1.GetRotation();

			// Calculate relative rotation in world space
			//
			// The rest rotation is:
			//
			// q2 = q1 r0
			//
			// But the actual rotation is
			//
			// q2 = diff q1 r0
			// <=> diff = q2 r0^-1 q1^-1
			//
			// Where:
			// q1 = current rotation of body 1
			// q2 = current rotation of body 2
			// diff = relative rotation in world space
			Quat diff = mBody2.GetRotation() * mInvInitialOrientation * rotation1.Conjugated();

			// Calculate hinge axis in world space
			mA1 = rotation1 * mLocalSpaceHingeAxis1;

			// Get rotation angle around the hinge axis
			mTheta = diff.GetRotationAngle(mA1);
		}
	}

	private void CalculateRotationLimitsConstraintProperties(float deltaTime)
	{
		// Apply constraint if outside of limits
		if (mHasLimits && (mTheta <= mLimitsMin || mTheta >= mLimitsMax))
			mRotationLimitsConstraintPart.CalculateConstraintPropertiesWithSettingsForLimit(deltaTime, mBody1, mBody2, mA1, 0.0f, GetSmallestAngleToLimit(), mLimitsSpringSettings);
		else
			mRotationLimitsConstraintPart.Deactivate();
	}

	private void CalculateMotorConstraintProperties(float deltaTime)
	{
		switch (mMotorState)
		{
		case EMotorState.Off:
			if (mMaxFrictionTorque > 0.0f)
				mMotorConstraintPart.CalculateConstraintProperties(mBody1, mBody2, mA1);
			else
				mMotorConstraintPart.Deactivate();
			break;

		case EMotorState.Velocity:
			mMotorConstraintPart.CalculateConstraintProperties(mBody1, mBody2, mA1, -mTargetAngularVelocity);
			break;

		case EMotorState.Position:
			if (mMotorSettings.mSpringSettings.HasStiffness())
				mMotorConstraintPart.CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, mBody1, mBody2, mA1, 0.0f, CenterAngleAroundZero(mTheta - mTargetAngle), mMotorSettings.mSpringSettings);
			else
				mMotorConstraintPart.Deactivate();
			break;

		case EMotorState.PositionAndVelocity:
			if (mMotorSettings.mSpringSettings.HasStiffnessOrDamping())
				mMotorConstraintPart.CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, mBody1, mBody2, mA1, -mTargetAngularVelocity, CenterAngleAroundZero(mTheta - mTargetAngle), mMotorSettings.mSpringSettings);
			else
				mMotorConstraintPart.Deactivate();
			break;
		}
	}

	private float GetSmallestAngleToLimit()
	{
		float dist_to_min = CenterAngleAroundZero(mTheta - mLimitsMin);
		float dist_to_max = CenterAngleAroundZero(mTheta - mLimitsMax);
		return MathF.Abs(dist_to_min) < MathF.Abs(dist_to_max) ? dist_to_min : dist_to_max;
	}

	private bool IsMinLimitClosest()
	{
		float dist_to_min = CenterAngleAroundZero(mTheta - mLimitsMin);
		float dist_to_max = CenterAngleAroundZero(mTheta - mLimitsMax);
		return MathF.Abs(dist_to_min) < MathF.Abs(dist_to_max);
	}

	// CONFIGURATION PROPERTIES FOLLOW

	// Local space constraint positions
	private Vec3 mLocalSpacePosition1 = new();
	private Vec3 mLocalSpacePosition2 = new();

	// Local space hinge directions
	private Vec3 mLocalSpaceHingeAxis1 = new();
	private Vec3 mLocalSpaceHingeAxis2 = new();

	// Local space normal direction (direction relative to which to draw constraint limits)
	private Vec3 mLocalSpaceNormalAxis1 = new();
	private Vec3 mLocalSpaceNormalAxis2 = new();

	// Inverse of initial relative orientation between bodies (which defines hinge angle = 0)
	private Quat mInvInitialOrientation = new();

	// Hinge limits
	private bool mHasLimits;
	private float mLimitsMin;
	private float mLimitsMax;

	// Soft constraint limits
	private SpringSettings mLimitsSpringSettings = new();

	// Friction
	private float mMaxFrictionTorque;

	// Motor controls
	private MotorSettings mMotorSettings = new();
	private EMotorState mMotorState = EMotorState.Off;
	private float mTargetAngularVelocity = 0.0f;
	private float mTargetAngle = 0.0f;

	// RUN TIME PROPERTIES FOLLOW

	// Current rotation around the hinge axis
	private float mTheta = 0.0f;

	// World space hinge axis for body 1
	private Vec3 mA1 = new();

	// The constraint parts
	private PointConstraintPart mPointConstraintPart = new();
	private HingeRotationConstraintPart mRotationConstraintPart = new();
	private AngleConstraintPart mRotationLimitsConstraintPart = new();
	private AngleConstraintPart mMotorConstraintPart = new();
}
