// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Slider constraint settings, used to create a slider constraint
/// </summary>
public sealed class SliderConstraintSettings : TwoBodyConstraintSettings
{
	// See: ConstraintSettings::SaveBinaryState
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(mSpace);
		stream.Write(mAutoDetectPoint);
		stream.Write(mPoint1);
		stream.Write(mSliderAxis1);
		stream.Write(mNormalAxis1);
		stream.Write(mPoint2);
		stream.Write(mSliderAxis2);
		stream.Write(mNormalAxis2);
		stream.Write(mLimitsMin);
		stream.Write(mLimitsMax);
		stream.Write(mMaxFrictionForce);
		mLimitsSpringSettings.SaveBinaryState(stream);
		mMotorSettings.SaveBinaryState(stream);
	}

	/// <summary>
	/// Create an instance of this constraint.
	/// Note that the rotation constraint will be solved from body 1. This means that if body 1 and body 2 have different masses / inertias (kinematic body = infinite mass / inertia), body 1 should be the heaviest body.
	/// </summary>
	public override TwoBodyConstraint Create(Body body1, Body body2) => new SliderConstraint(body1, body2, this);

	/// <summary>
	/// Simple way of setting the slider and normal axis in world space (assumes the bodies are already oriented correctly when the constraint is created)
	/// </summary>
	public void SetSliderAxis(Vec3Arg sliderAxis)
	{
		JPH.Assert(mSpace == EConstraintSpace.WorldSpace);

		mSliderAxis1 = mSliderAxis2 = sliderAxis;
		mNormalAxis1 = mNormalAxis2 = sliderAxis.GetNormalizedPerpendicular();
	}

	/// <summary>
	/// This determines in which space the constraint is setup, all properties below should be in the specified space
	/// </summary>
	[Serialize(0)]
	public EConstraintSpace mSpace = EConstraintSpace.WorldSpace;

	/// <summary>
	/// When mSpace is WorldSpace mPoint1 and mPoint2 can be automatically calculated based on the positions of the bodies when the constraint is created (the current relative position/orientation is chosen as the '0' position). Set this to false if you want to supply the attachment points yourself.
	/// </summary>
	[Serialize(1)]
	public bool mAutoDetectPoint = false;

	/// <summary>
	/// Body 1 constraint reference frame (space determined by mSpace).
	/// Slider axis is the axis along which movement is possible (direction), normal axis is a perpendicular vector to define the frame.
	/// </summary>
	[Serialize(2)]
	public RVec3 mPoint1 = RVec3.sZero();
	[Serialize(3)]
	public Vec3 mSliderAxis1 = Vec3.sAxisX();
	[Serialize(4)]
	public Vec3 mNormalAxis1 = Vec3.sAxisY();

	/// <summary>
	/// Body 2 constraint reference frame (space determined by mSpace)
	/// </summary>
	[Serialize(5)]
	public RVec3 mPoint2 = RVec3.sZero();
	[Serialize(6)]
	public Vec3 mSliderAxis2 = Vec3.sAxisX();
	[Serialize(7)]
	public Vec3 mNormalAxis2 = Vec3.sAxisY();

	/// <summary>
	/// When the bodies move so that mPoint1 coincides with mPoint2 the slider position is defined to be 0, movement will be limited between [mLimitsMin, mLimitsMax] where mLimitsMin e [-inf, 0] and mLimitsMax e [0, inf]
	/// </summary>
	[Serialize(8)]
	public float mLimitsMin = -FLT_MAX;
	[Serialize(9)]
	public float mLimitsMax = FLT_MAX;

	/// <summary>
	/// When enabled, this makes the limits soft. When the constraint exceeds the limits, a spring force will pull it back.
	/// </summary>
	[SerializeMember(10, nameof(SpringSettings.mMode), "mSpringMode")]
	[SerializeMember(11, nameof(SpringSettings.mFrequency), "mFrequency")]
	[SerializeMember(12, nameof(SpringSettings.mDamping), "mDamping")]
	public SpringSettings mLimitsSpringSettings;

	/// <summary>
	/// Maximum amount of friction force to apply (N) when not driven by a motor.
	/// </summary>
	[Serialize(13)]
	public float mMaxFrictionForce = 0.0f;

	/// <summary>
	/// In case the constraint is powered, this determines the motor settings around the sliding axis
	/// </summary>
	[Serialize(14)]
	public MotorSettings mMotorSettings = new();

	// See: ConstraintSettings::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mSpace);
		stream.Read(ref mAutoDetectPoint);
		stream.Read(ref mPoint1);
		stream.Read(ref mSliderAxis1);
		stream.Read(ref mNormalAxis1);
		stream.Read(ref mPoint2);
		stream.Read(ref mSliderAxis2);
		stream.Read(ref mNormalAxis2);
		stream.Read(ref mLimitsMin);
		stream.Read(ref mLimitsMax);
		stream.Read(ref mMaxFrictionForce);
		mLimitsSpringSettings.RestoreBinaryState(stream);
		mMotorSettings.RestoreBinaryState(stream);
	}
}

/// <summary>
/// A slider constraint allows movement in only 1 axis (and no rotation). Also known as a prismatic constraint.
/// </summary>
public sealed class SliderConstraint : TwoBodyConstraint
{
	/// <summary>
	/// Construct slider constraint
	/// </summary>
	public SliderConstraint(Body body1, Body body2, SliderConstraintSettings settings) : base(body1, body2, settings)
	{
		mMaxFrictionForce = settings.mMaxFrictionForce;
		mMotorSettings = settings.mMotorSettings;

		// Store inverse of initial rotation from body 1 to body 2 in body 1 space
		mInvInitialOrientation = RotationEulerConstraintPart.sGetInvInitialOrientationXY(settings.mSliderAxis1, settings.mNormalAxis1, settings.mSliderAxis2, settings.mNormalAxis2);

		if (settings.mSpace == EConstraintSpace.WorldSpace)
		{
			RMat44 inv_transform1 = body1.GetInverseCenterOfMassTransform();
			RMat44 inv_transform2 = body2.GetInverseCenterOfMassTransform();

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
						anchor = (inv_m1 * body1.GetCenterOfMassPosition() + inv_m2 * body2.GetCenterOfMassPosition()) / total_inv_mass;
					else
						anchor = body1.GetCenterOfMassPosition();
				}

				// Store local positions
				mLocalSpacePosition1 = (Vec3)(inv_transform1 * anchor);
				mLocalSpacePosition2 = (Vec3)(inv_transform2 * anchor);
			}
			else
			{
				// Store local positions
				mLocalSpacePosition1 = (Vec3)(inv_transform1 * settings.mPoint1);
				mLocalSpacePosition2 = (Vec3)(inv_transform2 * settings.mPoint2);
			}

			// If all properties were specified in world space, take them to local space now
			mLocalSpaceSliderAxis1 = inv_transform1.Multiply3x3(settings.mSliderAxis1).Normalized();
			mLocalSpaceNormal1 = inv_transform1.Multiply3x3(settings.mNormalAxis1).Normalized();

			// Constraints were specified in world space, so we should have replaced c1 with q10^-1 c1 and c2 with q20^-1 c2
			// => r0^-1 = (q20^-1 c2) (q10^-1 c1)^1 = q20^-1 (c2 c1^-1) q10
			mInvInitialOrientation = body2.GetRotation().Conjugated() * mInvInitialOrientation * body1.GetRotation();
		}
		else
		{
			// Store local positions
			mLocalSpacePosition1 = (Vec3)settings.mPoint1;
			mLocalSpacePosition2 = (Vec3)settings.mPoint2;

			// Store local space axis
			mLocalSpaceSliderAxis1 = settings.mSliderAxis1;
			mLocalSpaceNormal1 = settings.mNormalAxis1;
		}

		// Calculate 2nd local space normal
		mLocalSpaceNormal2 = mLocalSpaceSliderAxis1.Cross(mLocalSpaceNormal1);

		// Store limits
		JPH.Assert(settings.mLimitsMin != settings.mLimitsMax || settings.mLimitsSpringSettings.mFrequency > 0.0f, "Better use a fixed constraint");
		SetLimits(settings.mLimitsMin, settings.mLimitsMax);

		// Store spring settings
		SetLimitsSpringSettings(settings.mLimitsSpringSettings);
	}

	// Generic interface of a constraint
	public override EConstraintSubType GetSubType() => EConstraintSubType.Slider;

	public override void NotifyShapeChanged(in BodyID bodyID, Vec3Arg deltaCOM)
	{
		if (mBody1.GetID() == bodyID)
			mLocalSpacePosition1 -= deltaCOM;
		else if (mBody2.GetID() == bodyID)
			mLocalSpacePosition2 -= deltaCOM;
	}

	public override void SetupVelocityConstraint(float deltaTime)
	{
		// Calculate constraint properties that are constant while bodies don't move
		Mat44 rotation1 = Mat44.sRotation(mBody1.GetRotation());
		Mat44 rotation2 = Mat44.sRotation(mBody2.GetRotation());
		CalculateR1R2U(rotation1, rotation2);
		CalculatePositionConstraintProperties(rotation1, rotation2);
		mRotationConstraintPart.CalculateConstraintProperties(mBody1, rotation1, mBody2, rotation2);
		CalculateSlidingAxisAndPosition(rotation1);
		CalculatePositionLimitsConstraintProperties(deltaTime);
		CalculateMotorConstraintProperties(deltaTime);
	}

	public override void ResetWarmStart()
	{
		mMotorConstraintPart.Deactivate();
		mPositionConstraintPart.Deactivate();
		mRotationConstraintPart.Deactivate();
		mPositionLimitsConstraintPart.Deactivate();
	}

	public override void WarmStartVelocityConstraint(float warmStartImpulseRatio)
	{
		// Warm starting: Apply previous frame impulse
		mMotorConstraintPart.WarmStart(mBody1, mBody2, mWorldSpaceSliderAxis, warmStartImpulseRatio);
		mPositionConstraintPart.WarmStart(mBody1, mBody2, mN1, mN2, warmStartImpulseRatio);
		mRotationConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);
		mPositionLimitsConstraintPart.WarmStart(mBody1, mBody2, mWorldSpaceSliderAxis, warmStartImpulseRatio);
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
					float max_lambda = mMaxFrictionForce * deltaTime;
					motor = mMotorConstraintPart.SolveVelocityConstraint(mBody1, mBody2, mWorldSpaceSliderAxis, -max_lambda, max_lambda);
					break;
				}

			case EMotorState.Velocity:
			case EMotorState.Position:
			case EMotorState.PositionAndVelocity:
				motor = mMotorConstraintPart.SolveVelocityConstraint(mBody1, mBody2, mWorldSpaceSliderAxis, deltaTime * mMotorSettings.mMinForceLimit, deltaTime * mMotorSettings.mMaxForceLimit);
				break;
			}
		}

		// Solve position constraint along 2 axis
		bool pos = mPositionConstraintPart.SolveVelocityConstraint(mBody1, mBody2, mN1, mN2);

		// Solve rotation constraint
		bool rot = mRotationConstraintPart.SolveVelocityConstraint(mBody1, mBody2);

		// Solve limits along slider axis
		bool limit = false;
		if (mPositionLimitsConstraintPart.IsActive())
		{
			float min_lambda, max_lambda;
			if (mLimitsMin == mLimitsMax)
			{
				min_lambda = -FLT_MAX;
				max_lambda = FLT_MAX;
			}
			else if (mD <= mLimitsMin)
			{
				min_lambda = 0.0f;
				max_lambda = FLT_MAX;
			}
			else
			{
				min_lambda = -FLT_MAX;
				max_lambda = 0.0f;
			}
			limit = mPositionLimitsConstraintPart.SolveVelocityConstraint(mBody1, mBody2, mWorldSpaceSliderAxis, min_lambda, max_lambda);
		}

		return motor || pos || rot || limit;
	}

	public override bool SolvePositionConstraint(float deltaTime, float baumgarte)
	{
		// Motor operates on velocities only, don't call SolvePositionConstraint

		// Solve position constraint along 2 axis
		Mat44 rotation1 = Mat44.sRotation(mBody1.GetRotation());
		Mat44 rotation2 = Mat44.sRotation(mBody2.GetRotation());
		CalculateR1R2U(rotation1, rotation2);
		CalculatePositionConstraintProperties(rotation1, rotation2);
		bool pos = mPositionConstraintPart.SolvePositionConstraint(mBody1, mBody2, mU, mN1, mN2, baumgarte);

		// Solve rotation constraint
		mRotationConstraintPart.CalculateConstraintProperties(mBody1, Mat44.sRotation(mBody1.GetRotation()), mBody2, Mat44.sRotation(mBody2.GetRotation()));
		bool rot = mRotationConstraintPart.SolvePositionConstraint(mBody1, mBody2, mInvInitialOrientation, baumgarte);

		// Solve limits along slider axis
		bool limit = false;
		if (mHasLimits && mLimitsSpringSettings.mFrequency <= 0.0f)
		{
			rotation1 = Mat44.sRotation(mBody1.GetRotation());
			rotation2 = Mat44.sRotation(mBody2.GetRotation());
			CalculateR1R2U(rotation1, rotation2);
			CalculateSlidingAxisAndPosition(rotation1);
			CalculatePositionLimitsConstraintProperties(deltaTime);
			if (mPositionLimitsConstraintPart.IsActive())
			{
				if (mD <= mLimitsMin)
					limit = mPositionLimitsConstraintPart.SolvePositionConstraint(mBody1, mBody2, mWorldSpaceSliderAxis, mD - mLimitsMin, baumgarte);
				else
				{
					JPH.Assert(mD >= mLimitsMax);
					limit = mPositionLimitsConstraintPart.SolvePositionConstraint(mBody1, mBody2, mWorldSpaceSliderAxis, mD - mLimitsMax, baumgarte);
				}
			}
		}

		return pos || rot || limit;
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer renderer)
	{
		RMat44 transform1 = mBody1.GetCenterOfMassTransform();
		RMat44 transform2 = mBody2.GetCenterOfMassTransform();

		// Transform the local positions into world space
		Vec3 slider_axis = transform1.Multiply3x3(mLocalSpaceSliderAxis1);
		RVec3 position1 = transform1 * mLocalSpacePosition1;
		RVec3 position2 = transform2 * mLocalSpacePosition2;

		// Draw constraint
		renderer.DrawMarker(position1, Color.sRed, 0.1f);
		renderer.DrawMarker(position2, Color.sGreen, 0.1f);
		renderer.DrawLine(position1, position2, Color.sGreen);

		// Draw motor
		if (IsPositionMotor(mMotorState))
			renderer.DrawMarker(position1 + mTargetPosition * slider_axis, Color.sYellow, 1.0f);

		if (IsVelocityMotor(mMotorState))
		{
			Vec3 cur_vel = (mBody2.GetLinearVelocity() - mBody1.GetLinearVelocity()).Dot(slider_axis) * slider_axis;
			renderer.DrawLine(position2, position2 + cur_vel, Color.sBlue);
			renderer.DrawArrow(position2 + cur_vel, position2 + mTargetVelocity * slider_axis, Color.sRed, 0.1f);
		}
	}

	public override void DrawConstraintLimits(DebugRenderer renderer)
	{
		if (mHasLimits)
		{
			RMat44 transform1 = mBody1.GetCenterOfMassTransform();
			RMat44 transform2 = mBody2.GetCenterOfMassTransform();

			// Transform the local positions into world space
			Vec3 slider_axis = transform1.Multiply3x3(mLocalSpaceSliderAxis1);
			RVec3 position1 = transform1 * mLocalSpacePosition1;
			RVec3 position2 = transform2 * mLocalSpacePosition2;

			// Calculate the limits in world space
			RVec3 limits_min = position1 + mLimitsMin * slider_axis;
			RVec3 limits_max = position1 + mLimitsMax * slider_axis;

			renderer.DrawLine(limits_min, position1, Color.sWhite);
			renderer.DrawLine(position2, limits_max, Color.sWhite);

			renderer.DrawMarker(limits_min, Color.sWhite, 0.1f);
			renderer.DrawMarker(limits_max, Color.sWhite, 0.1f);
		}
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		mMotorConstraintPart.SaveState(stream);
		mPositionConstraintPart.SaveState(stream);
		mRotationConstraintPart.SaveState(stream);
		mPositionLimitsConstraintPart.SaveState(stream);

		stream.Write(mMotorState);
		stream.Write(mTargetVelocity);
		stream.Write(mTargetPosition);
	}

	public override void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		mMotorConstraintPart.RestoreState(stream);
		mPositionConstraintPart.RestoreState(stream);
		mRotationConstraintPart.RestoreState(stream);
		mPositionLimitsConstraintPart.RestoreState(stream);

		stream.Read(ref mMotorState);
		stream.Read(ref mTargetVelocity);
		stream.Read(ref mTargetPosition);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		SliderConstraintSettings settings = new();
		ToConstraintSettings(settings);
		settings.mSpace = EConstraintSpace.LocalToBodyCOM;
		settings.mPoint1 = (RVec3)mLocalSpacePosition1;
		settings.mSliderAxis1 = mLocalSpaceSliderAxis1;
		settings.mNormalAxis1 = mLocalSpaceNormal1;
		settings.mPoint2 = (RVec3)mLocalSpacePosition2;
		Mat44 inv_initial_rotation = Mat44.sRotation(mInvInitialOrientation);
		settings.mSliderAxis2 = inv_initial_rotation.Multiply3x3(mLocalSpaceSliderAxis1);
		settings.mNormalAxis2 = inv_initial_rotation.Multiply3x3(mLocalSpaceNormal1);
		settings.mLimitsMin = mLimitsMin;
		settings.mLimitsMax = mLimitsMax;
		settings.mLimitsSpringSettings = mLimitsSpringSettings;
		settings.mMaxFrictionForce = mMaxFrictionForce;
		settings.mMotorSettings = mMotorSettings;
		return settings;
	}

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix() => new Mat44(new Vec4(mLocalSpaceSliderAxis1, 0), new Vec4(mLocalSpaceNormal1, 0), new Vec4(mLocalSpaceNormal2, 0), new Vec4(mLocalSpacePosition1, 1));

	public override Mat44 GetConstraintToBody2Matrix()
	{
		Mat44 mat = Mat44.sRotation(mInvInitialOrientation).Multiply3x3(new Mat44(new Vec4(mLocalSpaceSliderAxis1, 0), new Vec4(mLocalSpaceNormal1, 0), new Vec4(mLocalSpaceNormal2, 0), new Vec4(0, 0, 0, 1)));
		mat.SetTranslation(mLocalSpacePosition2);
		return mat;
	}

	/// <summary>
	/// Get the current distance from the rest position
	/// </summary>
	public float GetCurrentPosition()
	{
		// See: CalculateR1R2U and CalculateSlidingAxisAndPosition
		Vec3 r1 = mBody1.GetRotation() * mLocalSpacePosition1;
		Vec3 r2 = mBody2.GetRotation() * mLocalSpacePosition2;
		Vec3 u = (Vec3)(mBody2.GetCenterOfMassPosition() - mBody1.GetCenterOfMassPosition()) + r2 - r1;
		return u.Dot(mBody1.GetRotation() * mLocalSpaceSliderAxis1);
	}

	/// <summary>
	/// Friction control
	/// </summary>
	public void SetMaxFrictionForce(float frictionForce) => mMaxFrictionForce = frictionForce;

	public float GetMaxFrictionForce() => mMaxFrictionForce;

	/// <summary>
	/// Motor settings
	/// </summary>
	public ref MotorSettings GetMotorSettings() => ref mMotorSettings;

	// public ref readonly MotorSettings GetMotorSettings() { return ref mMotorSettings; }

	// Motor controls
	public void SetMotorState(EMotorState state)
	{
		JPH.Assert(state == EMotorState.Off || mMotorSettings.IsValid());
		mMotorState = state;
	}

	public EMotorState GetMotorState() => mMotorState;

	public void SetTargetVelocity(float velocity) => mTargetVelocity = velocity;

	public float GetTargetVelocity() => mTargetVelocity;

	public void SetTargetPosition(float position) => mTargetPosition = mHasLimits ? Clamp(position, mLimitsMin, mLimitsMax) : position;

	public float GetTargetPosition() => mTargetPosition;

	/// <summary>
	/// Update the limits of the slider constraint (see SliderConstraintSettings)
	/// </summary>
	public void SetLimits(float limitsMin, float limitsMax)
	{
		JPH.Assert(limitsMin <= 0.0f);
		JPH.Assert(limitsMax >= 0.0f);
		mLimitsMin = limitsMin;
		mLimitsMax = limitsMax;
		mHasLimits = mLimitsMin != -FLT_MAX || mLimitsMax != FLT_MAX;
	}

	public float GetLimitsMin() => mLimitsMin;

	public float GetLimitsMax() => mLimitsMax;

	public bool HasLimits() => mHasLimits;

	/// <summary>
	/// Update the limits spring settings
	/// </summary>
	public ref SpringSettings GetLimitsSpringSettings() => ref mLimitsSpringSettings;

	// public ref readonly SpringSettings GetLimitsSpringSettings() { return ref mLimitsSpringSettings; }

	public void SetLimitsSpringSettings(in SpringSettings limitsSpringSettings) => mLimitsSpringSettings = limitsSpringSettings;

	/// <summary>
	/// @name Get Lagrange multiplier from last physics update (the linear/angular impulse applied to satisfy the constraint)
	/// </summary>
	public Vector_2 GetTotalLambdaPosition() => mPositionConstraintPart.GetTotalLambda();

	public float GetTotalLambdaPositionLimits() => mPositionLimitsConstraintPart.GetTotalLambda();

	public Vec3 GetTotalLambdaRotation() => mRotationConstraintPart.GetTotalLambda();

	public float GetTotalLambdaMotor() => mMotorConstraintPart.GetTotalLambda();

	// Internal helper function to calculate the values below
	private void CalculateR1R2U(Mat44Arg rotation1, Mat44Arg rotation2)
	{
		// Calculate points relative to body
		mR1 = rotation1 * mLocalSpacePosition1;
		mR2 = rotation2 * mLocalSpacePosition2;

		// Calculate X2 + R2 - X1 - R1
		mU = (Vec3)(mBody2.GetCenterOfMassPosition() - mBody1.GetCenterOfMassPosition()) + mR2 - mR1;
	}

	private void CalculateSlidingAxisAndPosition(Mat44Arg rotation1)
	{
		if (mHasLimits || mMotorState != EMotorState.Off || mMaxFrictionForce > 0.0f)
		{
			// Calculate world space slider axis
			mWorldSpaceSliderAxis = rotation1 * mLocalSpaceSliderAxis1;

			// Calculate slide distance along axis
			mD = mU.Dot(mWorldSpaceSliderAxis);
		}
	}

	private void CalculatePositionConstraintProperties(Mat44Arg rotation1, Mat44Arg rotation2)
	{
		// Calculate world space normals
		mN1 = rotation1 * mLocalSpaceNormal1;
		mN2 = rotation1 * mLocalSpaceNormal2;

		mPositionConstraintPart.CalculateConstraintProperties(mBody1, rotation1, mR1 + mU, mBody2, rotation2, mR2, mN1, mN2);
	}

	private void CalculatePositionLimitsConstraintProperties(float deltaTime)
	{
		// Check if distance is within limits
		bool below_min = mD <= mLimitsMin;
		if (mHasLimits && (below_min || mD >= mLimitsMax))
			mPositionLimitsConstraintPart.CalculateConstraintPropertiesWithSettingsForLimit(deltaTime, mBody1, mR1 + mU, mBody2, mR2, mWorldSpaceSliderAxis, 0.0f, mD - (below_min ? mLimitsMin : mLimitsMax), mLimitsSpringSettings);
		else
			mPositionLimitsConstraintPart.Deactivate();
	}

	private void CalculateMotorConstraintProperties(float deltaTime)
	{
		switch (mMotorState)
		{
		case EMotorState.Off:
			if (mMaxFrictionForce > 0.0f)
				mMotorConstraintPart.CalculateConstraintProperties(mBody1, mR1 + mU, mBody2, mR2, mWorldSpaceSliderAxis);
			else
				mMotorConstraintPart.Deactivate();
			break;

		case EMotorState.Velocity:
			mMotorConstraintPart.CalculateConstraintProperties(mBody1, mR1 + mU, mBody2, mR2, mWorldSpaceSliderAxis, -mTargetVelocity);
			break;

		case EMotorState.Position:
			if (mMotorSettings.mSpringSettings.HasStiffness())
				mMotorConstraintPart.CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, mBody1, mR1 + mU, mBody2, mR2, mWorldSpaceSliderAxis, 0.0f, mD - mTargetPosition, mMotorSettings.mSpringSettings);
			else
				mMotorConstraintPart.Deactivate();
			break;

		case EMotorState.PositionAndVelocity:
			if (mMotorSettings.mSpringSettings.HasStiffnessOrDamping())
				mMotorConstraintPart.CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, mBody1, mR1 + mU, mBody2, mR2, mWorldSpaceSliderAxis, -mTargetVelocity, mD - mTargetPosition, mMotorSettings.mSpringSettings);
			else
				mMotorConstraintPart.Deactivate();
			break;
		}
	}

	// CONFIGURATION PROPERTIES FOLLOW

	// Local space constraint positions
	private Vec3 mLocalSpacePosition1;
	private Vec3 mLocalSpacePosition2;

	// Local space sliding direction
	private Vec3 mLocalSpaceSliderAxis1;

	// Local space normals to the sliding direction (in body 1 space)
	private Vec3 mLocalSpaceNormal1;
	private Vec3 mLocalSpaceNormal2;

	// Inverse of initial rotation from body 1 to body 2 in body 1 space
	private Quat mInvInitialOrientation;

	// Slider limits
	private bool mHasLimits;
	private float mLimitsMin;
	private float mLimitsMax;

	// Soft constraint limits
	private SpringSettings mLimitsSpringSettings;

	// Friction
	private float mMaxFrictionForce;

	// Motor controls
	private MotorSettings mMotorSettings = new();
	private EMotorState mMotorState = EMotorState.Off;
	private float mTargetVelocity = 0.0f;
	private float mTargetPosition = 0.0f;

	// RUN TIME PROPERTIES FOLLOW

	// Positions where the point constraint acts on (middle point between center of masses)
	private Vec3 mR1;
	private Vec3 mR2;

	// X2 + R2 - X1 - R1
	private Vec3 mU;

	// World space sliding direction
	private Vec3 mWorldSpaceSliderAxis;

	// Normals to the slider axis
	private Vec3 mN1;
	private Vec3 mN2;

	// Distance along the slide axis
	private float mD = 0.0f;

	// The constraint parts
	private DualAxisConstraintPart mPositionConstraintPart;
	private RotationEulerConstraintPart mRotationConstraintPart;
	private AxisConstraintPart mPositionLimitsConstraintPart;
	private AxisConstraintPart mMotorConstraintPart;
}
