// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// 6 Degree Of Freedom Constraint setup structure. Allows control over each of the 6 degrees of freedom.
/// </summary>
public sealed class SixDOFConstraintSettings : TwoBodyConstraintSettings
{
	/// <summary>
	/// Constraint is split up into translation/rotation around X, Y and Z axis.
	/// </summary>
	public enum EAxis
	{
		TranslationX,
		TranslationY,
		TranslationZ,

		RotationX,
		RotationY,
		RotationZ,

		Num,
		NumTranslation = TranslationZ + 1,
	}

	public const EAxis TranslationX = EAxis.TranslationX;
	public const EAxis TranslationY = EAxis.TranslationY;
	public const EAxis TranslationZ = EAxis.TranslationZ;
	public const EAxis RotationX = EAxis.RotationX;
	public const EAxis RotationY = EAxis.RotationY;
	public const EAxis RotationZ = EAxis.RotationZ;
	public const EAxis Num = EAxis.Num;
	public const EAxis NumTranslation = EAxis.NumTranslation;

	// See: ConstraintSettings::SaveBinaryState
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		inStream.Write(mSpace);
		inStream.Write(mPosition1);
		inStream.Write(mAxisX1);
		inStream.Write(mAxisY1);
		inStream.Write(mPosition2);
		inStream.Write(mAxisX2);
		inStream.Write(mAxisY2);
		inStream.WriteBytes(MemoryMarshal.AsBytes(mMaxFriction.AsSpan()));
		inStream.Write(mSwingType);
		inStream.WriteBytes(MemoryMarshal.AsBytes(mLimitMin.AsSpan()));
		inStream.WriteBytes(MemoryMarshal.AsBytes(mLimitMax.AsSpan()));
		foreach (SpringSettings s in mLimitsSpringSettings)
			s.SaveBinaryState(inStream);
		foreach (MotorSettings m in mMotorSettings)
			m.SaveBinaryState(inStream);
	}

	/// <summary>
	/// Create an instance of this constraint
	/// </summary>
	public override TwoBodyConstraint Create(Body inBody1, Body inBody2)
	{
		return new SixDOFConstraint(inBody1, inBody2, this);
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
	public RVec3 mPosition1 = RVec3.sZero();
	[Serialize(2)]
	public Vec3 mAxisX1 = Vec3.sAxisX();
	[Serialize(3)]
	public Vec3 mAxisY1 = Vec3.sAxisY();

	/// <summary>
	/// Body 2 constraint reference frame (space determined by mSpace)
	/// </summary>
	[Serialize(4)]
	public RVec3 mPosition2 = RVec3.sZero();
	[Serialize(5)]
	public Vec3 mAxisX2 = Vec3.sAxisX();
	[Serialize(6)]
	public Vec3 mAxisY2 = Vec3.sAxisY();

	/// <summary>
	/// Friction settings.
	/// For translation: Max friction force in N. 0 = no friction.
	/// For rotation: Max friction torque in Nm. 0 = no friction.
	/// </summary>
	[Serialize(7)]
	public float[] mMaxFriction = new float[(int)EAxis.Num] { 0, 0, 0, 0, 0, 0 };

	/// <summary>
	/// The type of swing constraint that we want to use.
	/// </summary>
	[Serialize(8)]
	public ESwingType mSwingType = ESwingType.Cone;

	/// <summary>
	/// Limits.
	/// For translation: Min and max linear limits in m (0 is frame of body 1 and 2 coincide).
	/// For rotation: Min and max angular limits in rad (0 is frame of body 1 and 2 coincide). See comments at Axis enum for limit ranges.
	///
	/// Remove degree of freedom by setting min = FLT_MAX and max = -FLT_MAX. The constraint will be driven to 0 for this axis.
	///
	/// Free movement over an axis is allowed when min = -FLT_MAX and max = FLT_MAX.
	///
	/// Rotation limit around X-Axis: When limited, should be \f$\in [-\pi, \pi]\f$. Can be asymmetric around zero.
	///
	/// Rotation limit around Y-Z Axis: Forms a pyramid or cone shaped limit:
	/// * For pyramid, should be \f$\in [-\pi, \pi]\f$ and does not need to be symmetrical around zero.
	/// * For cone should be \f$\in [0, \pi]\f$ and needs to be symmetrical around zero (min limit is assumed to be -max limit).
	/// </summary>
	[Serialize(9)]
	public float[] mLimitMin = new float[(int)EAxis.Num] { -FLT_MAX, -FLT_MAX, -FLT_MAX, -FLT_MAX, -FLT_MAX, -FLT_MAX };
	[Serialize(10)]
	public float[] mLimitMax = new float[(int)EAxis.Num] { FLT_MAX, FLT_MAX, FLT_MAX, FLT_MAX, FLT_MAX, FLT_MAX };

	/// <summary>
	/// When enabled, this makes the limits soft. When the constraint exceeds the limits, a spring force will pull it back.
	/// Only soft translation limits are supported, soft rotation limits are not currently supported.
	/// </summary>
	[Serialize(11)]
	public SpringSettings[] mLimitsSpringSettings = new SpringSettings[(int)EAxis.NumTranslation];

	/// <summary>
	/// Make axis free (unconstrained)
	/// </summary>
	public void MakeFreeAxis(EAxis inAxis) { mLimitMin[(int)inAxis] = -FLT_MAX; mLimitMax[(int)inAxis] = FLT_MAX; }
	public bool IsFreeAxis(EAxis inAxis) { return mLimitMin[(int)inAxis] == -FLT_MAX && mLimitMax[(int)inAxis] == FLT_MAX; }

	/// <summary>
	/// Make axis fixed (fixed at value 0)
	/// </summary>
	public void MakeFixedAxis(EAxis inAxis) { mLimitMin[(int)inAxis] = FLT_MAX; mLimitMax[(int)inAxis] = -FLT_MAX; }
	public bool IsFixedAxis(EAxis inAxis) { return mLimitMin[(int)inAxis] >= mLimitMax[(int)inAxis]; }

	/// <summary>
	/// Set a valid range for the constraint (if inMax &lt; inMin, the axis will become fixed)
	/// </summary>
	public void SetLimitedAxis(EAxis inAxis, float inMin, float inMax) { mLimitMin[(int)inAxis] = inMin; mLimitMax[(int)inAxis] = inMax; }

	/// <summary>
	/// Motor settings for each axis
	/// </summary>
	[Serialize(12)]
	public MotorSettings[] mMotorSettings = Array.ConvertAll(new MotorSettings[(int)EAxis.Num], _ => new MotorSettings());

	// See: ConstraintSettings::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		inStream.Read(ref mSpace);
		inStream.Read(ref mPosition1);
		inStream.Read(ref mAxisX1);
		inStream.Read(ref mAxisY1);
		inStream.Read(ref mPosition2);
		inStream.Read(ref mAxisX2);
		inStream.Read(ref mAxisY2);
		inStream.ReadBytes(MemoryMarshal.AsBytes(mMaxFriction.AsSpan()));
		inStream.Read(ref mSwingType);
		inStream.ReadBytes(MemoryMarshal.AsBytes(mLimitMin.AsSpan()));
		inStream.ReadBytes(MemoryMarshal.AsBytes(mLimitMax.AsSpan()));
		foreach (ref SpringSettings s in mLimitsSpringSettings.AsSpan())
			s.RestoreBinaryState(inStream);
		foreach (ref MotorSettings m in mMotorSettings.AsSpan())
			m.RestoreBinaryState(inStream);
	}
}

/// <summary>
/// 6 Degree Of Freedom Constraint. Allows control over each of the 6 degrees of freedom.
/// </summary>
public sealed class SixDOFConstraint : TwoBodyConstraint
{
	// Get Axis from settings class
	// using EAxis = SixDOFConstraintSettings::EAxis;

	/// <summary>
	/// Construct six DOF constraint
	/// </summary>
	public SixDOFConstraint(Body inBody1, Body inBody2, SixDOFConstraintSettings inSettings) :
		base(inBody1, inBody2, inSettings)
	{
		// Override swing type
		mSwingTwistConstraintPart.SetSwingType(inSettings.mSwingType);

		// Calculate rotation needed to go from constraint space to body1 local space
		Vec3 axis_z1 = inSettings.mAxisX1.Cross(inSettings.mAxisY1);
		Mat44 c_to_b1 = new(new Vec4(inSettings.mAxisX1, 0), new Vec4(inSettings.mAxisY1, 0), new Vec4(axis_z1, 0), new Vec4(0, 0, 0, 1));
		mConstraintToBody1 = c_to_b1.GetQuaternion();

		// Calculate rotation needed to go from constraint space to body2 local space
		Vec3 axis_z2 = inSettings.mAxisX2.Cross(inSettings.mAxisY2);
		Mat44 c_to_b2 = new(new Vec4(inSettings.mAxisX2, 0), new Vec4(inSettings.mAxisY2, 0), new Vec4(axis_z2, 0), new Vec4(0, 0, 0, 1));
		mConstraintToBody2 = c_to_b2.GetQuaternion();

		if (inSettings.mSpace == EConstraintSpace.WorldSpace)
		{
			// If all properties were specified in world space, take them to local space now
			mLocalSpacePosition1 = (Vec3)(inBody1.GetInverseCenterOfMassTransform() * inSettings.mPosition1);
			mConstraintToBody1 = inBody1.GetRotation().Conjugated() * mConstraintToBody1;

			mLocalSpacePosition2 = (Vec3)(inBody2.GetInverseCenterOfMassTransform() * inSettings.mPosition2);
			mConstraintToBody2 = inBody2.GetRotation().Conjugated() * mConstraintToBody2;
		}
		else
		{
			mLocalSpacePosition1 = (Vec3)(inSettings.mPosition1);
			mLocalSpacePosition2 = (Vec3)(inSettings.mPosition2);
		}

		// Copy translation and rotation limits
		inSettings.mLimitMin.AsSpan().CopyTo(mLimitMin);
		inSettings.mLimitMax.AsSpan().CopyTo(mLimitMax);
		inSettings.mLimitsSpringSettings.AsSpan().CopyTo(mLimitsSpringSettings);
		UpdateTranslationLimits();
		UpdateRotationLimits();
		UpdateFixedFreeAxis();
		CacheHasSpringLimits();

		// Store friction settings
		inSettings.mMaxFriction.AsSpan().CopyTo(mMaxFriction);

		// Store motor settings
		for (int i = 0; i < (int)SixDOFConstraintSettings.EAxis.Num; ++i)
			mMotorSettings[i] = inSettings.mMotorSettings[i];

		// Cache if motors are active (motors are off initially, but we may have friction)
		CacheTranslationMotorActive();
		CacheRotationMotorActive();
	}

	/// <summary>
	/// Generic interface of a constraint
	/// </summary>
	public override EConstraintSubType GetSubType() { return EConstraintSubType.SixDOF; }

	public override void NotifyShapeChanged(in BodyID inBodyID, Vec3Arg inDeltaCOM)
	{
		if (mBody1.GetID() == inBodyID)
			mLocalSpacePosition1 -= inDeltaCOM;
		else if (mBody2.GetID() == inBodyID)
			mLocalSpacePosition2 -= inDeltaCOM;
	}

	public override void SetupVelocityConstraint(float inDeltaTime)
	{
		// Get body rotations
		Quat rotation1 = mBody1.GetRotation();
		Quat rotation2 = mBody2.GetRotation();

		// Quaternion that rotates from body1's constraint space to world space
		Quat constraint_body1_to_world = rotation1 * mConstraintToBody1;

		// Store world space axis of constraint space
		Mat44 translation_axis_mat = Mat44.sRotation(constraint_body1_to_world);
		for (int i = 0; i < 3; ++i)
			mTranslationAxis[i] = translation_axis_mat.GetColumn3((uint)i);

		if (IsTranslationFullyConstrained())
		{
			// All translation locked: Setup point constraint
			mPointConstraintPart.CalculateConstraintProperties(mBody1, Mat44.sRotation(rotation1), mLocalSpacePosition1, mBody2, Mat44.sRotation(rotation2), mLocalSpacePosition2);
		}
		else if (IsTranslationConstrained() || mTranslationMotorActive)
		{
			// Update world space positions (the bodies may have moved)
			Vec3 r1_plus_u, r2, u;
			GetPositionConstraintProperties(out r1_plus_u, out r2, out u);

			// Setup axis constraint parts
			for (int i = 0; i < 3; ++i)
			{
				SixDOFConstraintSettings.EAxis axis = (SixDOFConstraintSettings.EAxis)(SixDOFConstraintSettings.EAxis.TranslationX + i);

				Vec3 translation_axis = mTranslationAxis[i];

				// Calculate displacement along this axis
				float d = translation_axis.Dot(u);
				mDisplacement[i] = d; // Store for SolveVelocityConstraint

				// Setup limit constraint
				bool constraint_active = false;
				float constraint_value = 0.0f;
				if (IsFixedAxis(axis))
				{
					// When constraint is fixed it is always active
					constraint_value = d - mLimitMin[i];
					constraint_active = true;
				}
				else if (!IsFreeAxis(axis))
				{
					// When constraint is limited, it is only active when outside of the allowed range
					if (d <= mLimitMin[i])
					{
						constraint_value = d - mLimitMin[i];
						constraint_active = true;
					}
					else if (d >= mLimitMax[i])
					{
						constraint_value = d - mLimitMax[i];
						constraint_active = true;
					}
				}

				if (constraint_active)
					mTranslationConstraintPart[i].CalculateConstraintPropertiesWithSettingsForLimit(inDeltaTime, mBody1, r1_plus_u, mBody2, r2, translation_axis, 0.0f, constraint_value, mLimitsSpringSettings[i]);
				else
					mTranslationConstraintPart[i].Deactivate();

				// Setup motor constraint
				switch (mMotorState[i])
				{
				case EMotorState.Off:
					if (HasFriction(axis))
						mMotorTranslationConstraintPart[i].CalculateConstraintProperties(mBody1, r1_plus_u, mBody2, r2, translation_axis);
					else
						mMotorTranslationConstraintPart[i].Deactivate();
					break;

				case EMotorState.Velocity:
					mMotorTranslationConstraintPart[i].CalculateConstraintProperties(mBody1, r1_plus_u, mBody2, r2, translation_axis, -mTargetVelocity[(uint)i]);
					break;

				case EMotorState.Position:
					{
						SpringSettings spring_settings = mMotorSettings[i].mSpringSettings;
						if (spring_settings.HasStiffness())
							mMotorTranslationConstraintPart[i].CalculateConstraintPropertiesWithSettingsForMotor(inDeltaTime, mBody1, r1_plus_u, mBody2, r2, translation_axis, 0.0f, translation_axis.Dot(u) - mTargetPosition[(uint)i], spring_settings);
						else
							mMotorTranslationConstraintPart[i].Deactivate();
						break;
					}

				case EMotorState.PositionAndVelocity:
					{
						SpringSettings spring_settings = mMotorSettings[i].mSpringSettings;
						if (spring_settings.HasStiffnessOrDamping())
							mMotorTranslationConstraintPart[i].CalculateConstraintPropertiesWithSettingsForMotor(inDeltaTime, mBody1, r1_plus_u, mBody2, r2, translation_axis, -mTargetVelocity[(uint)i], translation_axis.Dot(u) - mTargetPosition[(uint)i], spring_settings);
						else
							mMotorTranslationConstraintPart[i].Deactivate();
						break;
					}
				}
			}
		}

		// Setup rotation constraints
		if (IsRotationFullyConstrained())
		{
			// All rotation locked: Setup rotation constraint
			mRotationConstraintPart.CalculateConstraintProperties(mBody1, Mat44.sRotation(rotation1), mBody2, Mat44.sRotation(rotation2));
		}
		else if (IsRotationConstrained() || mRotationMotorActive)
		{
			// GetRotationInConstraintSpace without redoing the calculation of constraint_body1_to_world
			Quat constraint_body2_to_world = rotation2 * mConstraintToBody2;
			Quat q = constraint_body1_to_world.Conjugated() * constraint_body2_to_world;

			// Use swing twist constraint part
			if (IsRotationConstrained())
				mSwingTwistConstraintPart.CalculateConstraintProperties(mBody1, mBody2, q, constraint_body1_to_world);
			else
				mSwingTwistConstraintPart.Deactivate();

			if (mRotationMotorActive)
			{
				// Calculate rotation motor axis
				Mat44 ws_axis = Mat44.sRotation(constraint_body2_to_world);
				for (int i = 0; i < 3; ++i)
					mRotationAxis[i] = ws_axis.GetColumn3((uint)i);

				// Get target orientation along the shortest path from q
				Quat target_orientation = q.Dot(mTargetOrientation) > 0.0f? mTargetOrientation : -mTargetOrientation;

				// The definition of the constraint rotation q:
				// R2 * ConstraintToBody2 = R1 * ConstraintToBody1 * q (1)
				//
				// R2' is the rotation of body 2 when reaching the target_orientation:
				// R2' * ConstraintToBody2 = R1 * ConstraintToBody1 * target_orientation (2)
				//
				// The difference in body 2 space:
				// R2' = R2 * diff_body2 (3)
				//
				// We want to specify the difference in the constraint space of body 2:
				// diff_body2 = ConstraintToBody2 * diff * ConstraintToBody2^* (4)
				//
				// Extracting R2' from 2: R2' = R1 * ConstraintToBody1 * target_orientation * ConstraintToBody2^* (5)
				// Combining 3 & 4: R2' = R2 * ConstraintToBody2 * diff * ConstraintToBody2^* (6)
				// Combining 1 & 6: R2' = R1 * ConstraintToBody1 * q * diff * ConstraintToBody2^* (7)
				// Combining 5 & 7: R1 * ConstraintToBody1 * target_orientation * ConstraintToBody2^* = R1 * ConstraintToBody1 * q * diff * ConstraintToBody2^*
				// <=> target_orientation = q * diff
				// <=> diff = q^* * target_orientation
				Quat diff = q.Conjugated() * target_orientation;

				// Project diff so that only rotation around axis that have a position motor are remaining
				Quat projected_diff;
				switch (mRotationPositionMotorActive)
				{
				case 0b001:
					// Keep only rotation around X
					projected_diff = diff.GetTwist(Vec3.sAxisX());
					break;

				case 0b010:
					// Keep only rotation around Y
					projected_diff = diff.GetTwist(Vec3.sAxisY());
					break;

				case 0b100:
					// Keep only rotation around Z
					projected_diff = diff.GetTwist(Vec3.sAxisZ());
					break;

				case 0b011:
					// Remove rotation around Z
					// q = swing_xy * twist_z <=> swing_xy = q * twist_z^*
					projected_diff = diff * diff.GetTwist(Vec3.sAxisZ()).Conjugated();
					break;

				case 0b101:
					// Remove rotation around Y
					// q = swing_xz * twist_y <=> swing_xz = q * twist_y^*
					projected_diff = diff * diff.GetTwist(Vec3.sAxisY()).Conjugated();
					break;

				case 0b110:
					// Remove rotation around X
					// q = swing_yz * twist_x <=> swing_yz = q * twist_x^*
					projected_diff = diff * diff.GetTwist(Vec3.sAxisX()).Conjugated();
					break;

				case 0b111:
				default: // All motors off is handled here but the results are unused
					// Keep entire rotation
					projected_diff = diff;
					break;
				}

				// Approximate error angles
				// The imaginary part of a quaternion is rotation_axis * sin(angle / 2)
				// If angle is small, sin(x) = x so angle[i] ~ 2.0f * rotation_axis[i]
				// We'll be making small time steps, so if the angle is not small at least the sign will be correct and we'll move in the right direction
				Vec3 rotation_error = -2.0f * projected_diff.GetXYZ();

				// Setup motors
				for (int i = 0; i < 3; ++i)
				{
					SixDOFConstraintSettings.EAxis axis = (SixDOFConstraintSettings.EAxis)(SixDOFConstraintSettings.EAxis.RotationX + i);

					Vec3 rotation_axis = mRotationAxis[i];

					switch (mMotorState[(int)axis])
					{
					case EMotorState.Off:
						if (HasFriction(axis))
							mMotorRotationConstraintPart[i].CalculateConstraintProperties(mBody1, mBody2, rotation_axis);
						else
							mMotorRotationConstraintPart[i].Deactivate();
						break;

					case EMotorState.Velocity:
						mMotorRotationConstraintPart[i].CalculateConstraintProperties(mBody1, mBody2, rotation_axis, -mTargetAngularVelocity[(uint)i]);
						break;

					case EMotorState.Position:
						{
							SpringSettings spring_settings = mMotorSettings[(int)axis].mSpringSettings;
							if (spring_settings.HasStiffness())
								mMotorRotationConstraintPart[i].CalculateConstraintPropertiesWithSettingsForMotor(inDeltaTime, mBody1, mBody2, rotation_axis, 0.0f, rotation_error[(uint)i], spring_settings);
							else
								mMotorRotationConstraintPart[i].Deactivate();
							break;
						}

					case EMotorState.PositionAndVelocity:
						{
							SpringSettings spring_settings = mMotorSettings[(int)axis].mSpringSettings;
							if (spring_settings.HasStiffnessOrDamping())
								mMotorRotationConstraintPart[i].CalculateConstraintPropertiesWithSettingsForMotor(inDeltaTime, mBody1, mBody2, rotation_axis, -mTargetAngularVelocity[(uint)i], rotation_error[(uint)i], spring_settings);
							else
								mMotorRotationConstraintPart[i].Deactivate();
							break;
						}
					}
				}
			}
		}
	}

	public override void ResetWarmStart()
	{
		foreach (ref AxisConstraintPart c in mMotorTranslationConstraintPart.AsSpan())
			c.Deactivate();
		foreach (ref AngleConstraintPart c in mMotorRotationConstraintPart.AsSpan())
			c.Deactivate();
		mRotationConstraintPart.Deactivate();
		mSwingTwistConstraintPart.Deactivate();
		mPointConstraintPart.Deactivate();
		foreach (ref AxisConstraintPart c in mTranslationConstraintPart.AsSpan())
			c.Deactivate();
	}

	public override void WarmStartVelocityConstraint(float inWarmStartImpulseRatio)
	{
		// Warm start translation motors
		if (mTranslationMotorActive)
			for (int i = 0; i < 3; ++i)
				if (mMotorTranslationConstraintPart[i].IsActive())
					mMotorTranslationConstraintPart[i].WarmStart(mBody1, mBody2, mTranslationAxis[i], inWarmStartImpulseRatio);

		// Warm start rotation motors
		if (mRotationMotorActive)
			foreach (ref AngleConstraintPart c in mMotorRotationConstraintPart.AsSpan())
				if (c.IsActive())
					c.WarmStart(mBody1, mBody2, inWarmStartImpulseRatio);

		// Warm start rotation constraints
		if (IsRotationFullyConstrained())
			mRotationConstraintPart.WarmStart(mBody1, mBody2, inWarmStartImpulseRatio);
		else if (IsRotationConstrained())
			mSwingTwistConstraintPart.WarmStart(mBody1, mBody2, inWarmStartImpulseRatio);

		// Warm start translation constraints
		if (IsTranslationFullyConstrained())
			mPointConstraintPart.WarmStart(mBody1, mBody2, inWarmStartImpulseRatio);
		else if (IsTranslationConstrained())
			for (int i = 0; i < 3; ++i)
				if (mTranslationConstraintPart[i].IsActive())
					mTranslationConstraintPart[i].WarmStart(mBody1, mBody2, mTranslationAxis[i], inWarmStartImpulseRatio);
	}

	public override bool SolveVelocityConstraint(float inDeltaTime)
	{
		bool impulse = false;

		// Solve translation motor
		if (mTranslationMotorActive)
			for (int i = 0; i < 3; ++i)
				if (mMotorTranslationConstraintPart[i].IsActive())
					switch (mMotorState[i])
					{
					case EMotorState.Off:
					{
						// Apply friction only
						float max_lambda = mMaxFriction[i] * inDeltaTime;
						impulse |= mMotorTranslationConstraintPart[i].SolveVelocityConstraint(mBody1, mBody2, mTranslationAxis[i], -max_lambda, max_lambda);
						break;
					}

					case EMotorState.Velocity:
					case EMotorState.Position:
					case EMotorState.PositionAndVelocity:
						// Drive motor
						impulse |= mMotorTranslationConstraintPart[i].SolveVelocityConstraint(mBody1, mBody2, mTranslationAxis[i], inDeltaTime * mMotorSettings[i].mMinForceLimit, inDeltaTime * mMotorSettings[i].mMaxForceLimit);
						break;
					}

		// Solve rotation motor
		if (mRotationMotorActive)
			for (int i = 0; i < 3; ++i)
			{
				SixDOFConstraintSettings.EAxis axis = (SixDOFConstraintSettings.EAxis)(SixDOFConstraintSettings.EAxis.RotationX + i);
				if (mMotorRotationConstraintPart[i].IsActive())
					switch (mMotorState[(int)axis])
					{
					case EMotorState.Off:
					{
						// Apply friction only
						float max_lambda = mMaxFriction[(int)axis] * inDeltaTime;
						impulse |= mMotorRotationConstraintPart[i].SolveVelocityConstraint(mBody1, mBody2, mRotationAxis[i], -max_lambda, max_lambda);
						break;
					}

					case EMotorState.Velocity:
					case EMotorState.Position:
					case EMotorState.PositionAndVelocity:
						// Drive motor
						impulse |= mMotorRotationConstraintPart[i].SolveVelocityConstraint(mBody1, mBody2, mRotationAxis[i], inDeltaTime * mMotorSettings[(int)axis].mMinTorqueLimit, inDeltaTime * mMotorSettings[(int)axis].mMaxTorqueLimit);
						break;
					}
			}

		// Solve rotation constraint
		if (IsRotationFullyConstrained())
			impulse |= mRotationConstraintPart.SolveVelocityConstraint(mBody1, mBody2);
		else if (IsRotationConstrained())
			impulse |= mSwingTwistConstraintPart.SolveVelocityConstraint(mBody1, mBody2);

		// Solve position constraint
		if (IsTranslationFullyConstrained())
			impulse |= mPointConstraintPart.SolveVelocityConstraint(mBody1, mBody2);
		else if (IsTranslationConstrained())
			for (int i = 0; i < 3; ++i)
				if (mTranslationConstraintPart[i].IsActive())
				{
					// If the axis is not fixed it must be limited (or else the constraint would not be active)
					// Calculate the min and max constraint force based on on which side we're limited
					float limit_min = -FLT_MAX, limit_max = FLT_MAX;
					if (!IsFixedAxis((SixDOFConstraintSettings.EAxis)(SixDOFConstraintSettings.EAxis.TranslationX + i)))
					{
						JPH.Assert(!IsFreeAxis((SixDOFConstraintSettings.EAxis)(SixDOFConstraintSettings.EAxis.TranslationX + i)));
						if (mDisplacement[i] <= mLimitMin[i])
							limit_min = 0;
						else if (mDisplacement[i] >= mLimitMax[i])
							limit_max = 0;
					}

					impulse |= mTranslationConstraintPart[i].SolveVelocityConstraint(mBody1, mBody2, mTranslationAxis[i], limit_min, limit_max);
				}

		return impulse;
	}

	public override bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte)
	{
		bool impulse = false;

		if (IsRotationFullyConstrained())
		{
			// Rotation locked: Solve rotation constraint

			// Inverse of initial rotation from body 1 to body 2 in body 1 space
			// Definition of initial orientation r0: q2 = q1 r0
			// Initial rotation (see: GetRotationInConstraintSpace): q2 = q1 c1 c2^-1
			// So: r0^-1 = (c1 c2^-1)^-1 = c2 * c1^-1
			Quat constraint_to_body1 = mConstraintToBody1 * Quat.sEulerAngles(GetRotationLimitsMin());
			Quat inv_initial_orientation = mConstraintToBody2 * constraint_to_body1.Conjugated();

			// Solve rotation violations
			mRotationConstraintPart.CalculateConstraintProperties(mBody1, Mat44.sRotation(mBody1.GetRotation()), mBody2, Mat44.sRotation(mBody2.GetRotation()));
			impulse |= mRotationConstraintPart.SolvePositionConstraint(mBody1, mBody2, inv_initial_orientation, inBaumgarte);
		}
		else if (IsRotationConstrained())
		{
			// Rotation partially constraint

			// Solve rotation violations
			Quat q = GetRotationInConstraintSpace();
			impulse |= mSwingTwistConstraintPart.SolvePositionConstraint(mBody1, mBody2, q, mConstraintToBody1, mConstraintToBody2, inBaumgarte);
		}

		// Solve position violations
		if (IsTranslationFullyConstrained())
		{
			// Translation locked: Solve point constraint
			Vec3 local_space_position1 = mLocalSpacePosition1 + mConstraintToBody1 * GetTranslationLimitsMin();
			mPointConstraintPart.CalculateConstraintProperties(mBody1, Mat44.sRotation(mBody1.GetRotation()), local_space_position1, mBody2, Mat44.sRotation(mBody2.GetRotation()), mLocalSpacePosition2);
			impulse |= mPointConstraintPart.SolvePositionConstraint(mBody1, mBody2, inBaumgarte);
		}
		else if (IsTranslationConstrained())
		{
			// Translation partially locked: Solve per axis
			for (int i = 0; i < 3; ++i)
				if (mLimitsSpringSettings[i].mFrequency <= 0.0f) // If not soft limit
				{
					// Update world space positions (the bodies may have moved)
					Vec3 r1_plus_u, r2, u;
					GetPositionConstraintProperties(out r1_plus_u, out r2, out u);

					// Quaternion that rotates from body1's constraint space to world space
					Quat constraint_body1_to_world = mBody1.GetRotation() * mConstraintToBody1;

					// Calculate axis
					Vec3 translation_axis;
					switch (i)
					{
					case 0:							translation_axis = constraint_body1_to_world.RotateAxisX(); break;
					case 1:							translation_axis = constraint_body1_to_world.RotateAxisY(); break;
					default:	JPH.Assert(i == 2); translation_axis = constraint_body1_to_world.RotateAxisZ(); break;
					}

					// Determine position error
					float error = 0.0f;
					SixDOFConstraintSettings.EAxis axis = (SixDOFConstraintSettings.EAxis)(SixDOFConstraintSettings.EAxis.TranslationX + i);
					if (IsFixedAxis(axis))
						error = u.Dot(translation_axis) - mLimitMin[(int)axis];
					else if (!IsFreeAxis(axis))
					{
						float displacement = u.Dot(translation_axis);
						if (displacement <= mLimitMin[(int)axis])
							error = displacement - mLimitMin[(int)axis];
						else if (displacement >= mLimitMax[(int)axis])
							error = displacement - mLimitMax[(int)axis];
					}

					if (error != 0.0f)
					{
						// Setup axis constraint part and solve it
						mTranslationConstraintPart[i].CalculateConstraintProperties(mBody1, r1_plus_u, mBody2, r2, translation_axis);
						impulse |= mTranslationConstraintPart[i].SolvePositionConstraint(mBody1, mBody2, translation_axis, error, inBaumgarte);
					}
				}
		}

		return impulse;
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer inRenderer)
	{
		// Get constraint properties in world space
		RVec3 position1 = mBody1.GetCenterOfMassTransform() * mLocalSpacePosition1;
		Quat rotation1 = mBody1.GetRotation() * mConstraintToBody1;
		Quat rotation2 = mBody2.GetRotation() * mConstraintToBody2;

		// Draw constraint orientation
		inRenderer.DrawCoordinateSystem(RMat44.sRotationTranslation(rotation1, position1), mDrawConstraintSize);

		if ((IsRotationConstrained() || mRotationPositionMotorActive != 0) && !IsRotationFullyConstrained())
		{
			// Draw current swing and twist
			Quat q = GetRotationInConstraintSpace();
			Quat q_swing, q_twist;
			q.GetSwingTwist(out q_swing, out q_twist);
			inRenderer.DrawLine(position1, position1 + mDrawConstraintSize * (rotation1 * q_twist).RotateAxisY(), Color.sWhite);
			inRenderer.DrawLine(position1, position1 + mDrawConstraintSize * (rotation1 * q_swing).RotateAxisX(), Color.sWhite);
		}

		// Draw target rotation
		Quat m_swing, m_twist;
		mTargetOrientation.GetSwingTwist(out m_swing, out m_twist);
		if (IsPositionMotor(mMotorState[(int)SixDOFConstraintSettings.EAxis.RotationX]))
			inRenderer.DrawLine(position1, position1 + mDrawConstraintSize * (rotation1 * m_twist).RotateAxisY(), Color.sYellow);
		if (IsPositionMotor(mMotorState[(int)SixDOFConstraintSettings.EAxis.RotationY]) || IsPositionMotor(mMotorState[(int)SixDOFConstraintSettings.EAxis.RotationZ]))
			inRenderer.DrawLine(position1, position1 + mDrawConstraintSize * (rotation1 * m_swing).RotateAxisX(), Color.sYellow);

		// Draw target angular velocity
		Vec3 target_angular_velocity = Vec3.sZero();
		for (int i = 0; i < 3; ++i)
			if (IsVelocityMotor(mMotorState[(int)SixDOFConstraintSettings.EAxis.RotationX + i]))
				target_angular_velocity.SetComponent((uint)i, mTargetAngularVelocity[(uint)i]);
		if (target_angular_velocity != Vec3.sZero())
			inRenderer.DrawArrow(position1, position1 + rotation2 * target_angular_velocity, Color.sRed, 0.1f);
	}

	public override void DrawConstraintLimits(DebugRenderer inRenderer)
	{
		// Get matrix that transforms from constraint space to world space
		RMat44 constraint_body1_to_world = RMat44.sRotationTranslation(mBody1.GetRotation() * mConstraintToBody1, mBody1.GetCenterOfMassTransform() * mLocalSpacePosition1);

		// Draw limits
		if (mSwingTwistConstraintPart.GetSwingType() == ESwingType.Pyramid)
			inRenderer.DrawSwingPyramidLimits(constraint_body1_to_world, mLimitMin[(int)SixDOFConstraintSettings.EAxis.RotationY], mLimitMax[(int)SixDOFConstraintSettings.EAxis.RotationY], mLimitMin[(int)SixDOFConstraintSettings.EAxis.RotationZ], mLimitMax[(int)SixDOFConstraintSettings.EAxis.RotationZ], mDrawConstraintSize, Color.sGreen, DebugRenderer.ECastShadow.Off);
		else
			inRenderer.DrawSwingConeLimits(constraint_body1_to_world, mLimitMax[(int)SixDOFConstraintSettings.EAxis.RotationY], mLimitMax[(int)SixDOFConstraintSettings.EAxis.RotationZ], mDrawConstraintSize, Color.sGreen, DebugRenderer.ECastShadow.Off);
		inRenderer.DrawPie(constraint_body1_to_world.GetTranslation(), mDrawConstraintSize, constraint_body1_to_world.GetAxisX(), constraint_body1_to_world.GetAxisY(), mLimitMin[(int)SixDOFConstraintSettings.EAxis.RotationX], mLimitMax[(int)SixDOFConstraintSettings.EAxis.RotationX], Color.sPurple, DebugRenderer.ECastShadow.Off);
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder inStream)
	{
		base.SaveState(inStream);

		foreach (AxisConstraintPart c in mTranslationConstraintPart)
			c.SaveState(inStream);
		mPointConstraintPart.SaveState(inStream);
		mSwingTwistConstraintPart.SaveState(inStream);
		mRotationConstraintPart.SaveState(inStream);
		foreach (AxisConstraintPart c in mMotorTranslationConstraintPart)
			c.SaveState(inStream);
		foreach (AngleConstraintPart c in mMotorRotationConstraintPart)
			c.SaveState(inStream);

		inStream.WriteBytes(MemoryMarshal.AsBytes(mMotorState.AsSpan()));
		inStream.Write(mTargetVelocity);
		inStream.Write(mTargetAngularVelocity);
		inStream.Write(mTargetPosition);
		inStream.Write(mTargetOrientation);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		base.RestoreState(inStream);

		foreach (ref AxisConstraintPart c in mTranslationConstraintPart.AsSpan())
			c.RestoreState(inStream);
		mPointConstraintPart.RestoreState(inStream);
		mSwingTwistConstraintPart.RestoreState(inStream);
		mRotationConstraintPart.RestoreState(inStream);
		foreach (ref AxisConstraintPart c in mMotorTranslationConstraintPart.AsSpan())
			c.RestoreState(inStream);
		foreach (ref AngleConstraintPart c in mMotorRotationConstraintPart.AsSpan())
			c.RestoreState(inStream);

		inStream.ReadBytes(MemoryMarshal.AsBytes(mMotorState.AsSpan()));
		inStream.Read(ref mTargetVelocity);
		inStream.Read(ref mTargetAngularVelocity);
		inStream.Read(ref mTargetPosition);
		inStream.Read(ref mTargetOrientation);

		CacheTranslationMotorActive();
		CacheRotationMotorActive();
		CacheRotationPositionMotorActive();
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		SixDOFConstraintSettings settings = new();
		ToConstraintSettings(settings);
		settings.mSpace = EConstraintSpace.LocalToBodyCOM;
		settings.mPosition1 = (RVec3)(mLocalSpacePosition1);
		settings.mAxisX1 = mConstraintToBody1.RotateAxisX();
		settings.mAxisY1 = mConstraintToBody1.RotateAxisY();
		settings.mPosition2 = (RVec3)(mLocalSpacePosition2);
		settings.mAxisX2 = mConstraintToBody2.RotateAxisX();
		settings.mAxisY2 = mConstraintToBody2.RotateAxisY();
		settings.mSwingType = mSwingTwistConstraintPart.GetSwingType();
		mLimitMin.AsSpan().CopyTo(settings.mLimitMin);
		mLimitMax.AsSpan().CopyTo(settings.mLimitMax);
		mMaxFriction.AsSpan().CopyTo(settings.mMaxFriction);
		for (int i = 0; i < (int)SixDOFConstraintSettings.EAxis.Num; ++i)
			settings.mMotorSettings[i] = mMotorSettings[i];
		return settings;
	}

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix() { return Mat44.sRotationTranslation(mConstraintToBody1, mLocalSpacePosition1); }
	public override Mat44 GetConstraintToBody2Matrix() { return Mat44.sRotationTranslation(mConstraintToBody2, mLocalSpacePosition2); }

	/// <summary>
	/// Update the translation limits for this constraint
	/// </summary>
	public void SetTranslationLimits(Vec3Arg inLimitMin, Vec3Arg inLimitMax)
	{
		mLimitMin[(int)SixDOFConstraintSettings.EAxis.TranslationX] = inLimitMin.GetX();
		mLimitMin[(int)SixDOFConstraintSettings.EAxis.TranslationY] = inLimitMin.GetY();
		mLimitMin[(int)SixDOFConstraintSettings.EAxis.TranslationZ] = inLimitMin.GetZ();
		mLimitMax[(int)SixDOFConstraintSettings.EAxis.TranslationX] = inLimitMax.GetX();
		mLimitMax[(int)SixDOFConstraintSettings.EAxis.TranslationY] = inLimitMax.GetY();
		mLimitMax[(int)SixDOFConstraintSettings.EAxis.TranslationZ] = inLimitMax.GetZ();

		UpdateTranslationLimits();
		UpdateFixedFreeAxis();
	}

	/// <summary>
	/// Update the rotational limits for this constraint
	/// </summary>
	public void SetRotationLimits(Vec3Arg inLimitMin, Vec3Arg inLimitMax)
	{
		mLimitMin[(int)SixDOFConstraintSettings.EAxis.RotationX] = inLimitMin.GetX();
		mLimitMin[(int)SixDOFConstraintSettings.EAxis.RotationY] = inLimitMin.GetY();
		mLimitMin[(int)SixDOFConstraintSettings.EAxis.RotationZ] = inLimitMin.GetZ();
		mLimitMax[(int)SixDOFConstraintSettings.EAxis.RotationX] = inLimitMax.GetX();
		mLimitMax[(int)SixDOFConstraintSettings.EAxis.RotationY] = inLimitMax.GetY();
		mLimitMax[(int)SixDOFConstraintSettings.EAxis.RotationZ] = inLimitMax.GetZ();

		UpdateRotationLimits();
		UpdateFixedFreeAxis();
	}

	/// <summary>
	/// Get constraint Limits
	/// </summary>
	public float GetLimitsMin(SixDOFConstraintSettings.EAxis inAxis) { return mLimitMin[(int)inAxis]; }
	public float GetLimitsMax(SixDOFConstraintSettings.EAxis inAxis) { return mLimitMax[(int)inAxis]; }
	public Vec3 GetTranslationLimitsMin() { return Vec3.sLoadFloat3Unsafe(Unsafe.As<float, Float3>(ref mLimitMin[(int)SixDOFConstraintSettings.EAxis.TranslationX])); }
	public Vec3 GetTranslationLimitsMax() { return Vec3.sLoadFloat3Unsafe(Unsafe.As<float, Float3>(ref mLimitMax[(int)SixDOFConstraintSettings.EAxis.TranslationX])); }
	public Vec3 GetRotationLimitsMin() { return Vec3.sLoadFloat3Unsafe(Unsafe.As<float, Float3>(ref mLimitMin[(int)SixDOFConstraintSettings.EAxis.RotationX])); }
	public Vec3 GetRotationLimitsMax() { return Vec3.sLoadFloat3Unsafe(Unsafe.As<float, Float3>(ref mLimitMax[(int)SixDOFConstraintSettings.EAxis.RotationX])); }

	/// <summary>
	/// Check which axis are fixed/free
	/// </summary>
	public bool IsFixedAxis(SixDOFConstraintSettings.EAxis inAxis) { return (mFixedAxis & (1 << (int)inAxis)) != 0; }
	public bool IsFreeAxis(SixDOFConstraintSettings.EAxis inAxis) { return (mFreeAxis & (1 << (int)inAxis)) != 0; }

	/// <summary>
	/// Update the limits spring settings
	/// </summary>
	public ref readonly SpringSettings GetLimitsSpringSettings(SixDOFConstraintSettings.EAxis inAxis) { JPH.Assert(inAxis < SixDOFConstraintSettings.EAxis.NumTranslation); return ref mLimitsSpringSettings[(int)inAxis]; }
	public void SetLimitsSpringSettings(SixDOFConstraintSettings.EAxis inAxis, in SpringSettings inLimitsSpringSettings) { JPH.Assert(inAxis < SixDOFConstraintSettings.EAxis.NumTranslation); mLimitsSpringSettings[(int)inAxis] = inLimitsSpringSettings; CacheHasSpringLimits(); }

	/// <summary>
	/// Set the max friction for each axis
	/// </summary>
	public void SetMaxFriction(SixDOFConstraintSettings.EAxis inAxis, float inFriction)
	{
		mMaxFriction[(int)inAxis] = inFriction;

		if (inAxis >= SixDOFConstraintSettings.EAxis.TranslationX && inAxis <= SixDOFConstraintSettings.EAxis.TranslationZ)
			CacheTranslationMotorActive();
		else
			CacheRotationMotorActive();
	}
	public float GetMaxFriction(SixDOFConstraintSettings.EAxis inAxis) { return mMaxFriction[(int)inAxis]; }

	/// <summary>
	/// Get rotation of constraint in constraint space
	/// </summary>
	public Quat GetRotationInConstraintSpace()
	{
		// Let b1, b2 be the center of mass transform of body1 and body2 (For body1 this is mBody1->GetCenterOfMassTransform())
		// Let c1, c2 be the transform that takes a vector from constraint space to local space of body1 and body2 (For body1 this is Mat44::sRotationTranslation(mConstraintToBody1, mLocalSpacePosition1))
		// Let q be the rotation of the constraint in constraint space
		// b2 takes a vector from the local space of body2 to world space
		// To express this in terms of b1: b2 = b1 * c1 * q * c2^-1
		// c2^-1 goes from local body 2 space to constraint space
		// q rotates the constraint
		// c1 goes from constraint space to body 1 local space
		// b1 goes from body 1 local space to world space
		// So when the body rotations are given, q = (b1 * c1)^-1 * b2 c2
		// Or: q = (q1 * c1)^-1 * (q2 * c2) if we're only interested in rotations
		return (mBody1.GetRotation() * mConstraintToBody1).Conjugated() * mBody2.GetRotation() * mConstraintToBody2;
	}

	/// <summary>
	/// Motor settings
	/// </summary>
	public ref MotorSettings GetMotorSettings(SixDOFConstraintSettings.EAxis inAxis) { return ref mMotorSettings[(int)inAxis]; }
	// public const MotorSettings & GetMotorSettings(EAxis inAxis) const { return mMotorSettings[inAxis]; }

	/// <summary>
	/// Motor controls.
	/// Translation motors work in constraint space of body 1.
	/// Rotation motors work in constraint space of body 2 (!).
	/// </summary>
	public void SetMotorState(SixDOFConstraintSettings.EAxis inAxis, EMotorState inState)
	{
		JPH.Assert(inState == EMotorState.Off || mMotorSettings[(int)inAxis].IsValid());

		if (mMotorState[(int)inAxis] != inState)
		{
			mMotorState[(int)inAxis] = inState;

			// Ensure that warm starting next frame doesn't apply any impulses (motor parts are repurposed for different modes)
			if (inAxis >= SixDOFConstraintSettings.EAxis.TranslationX && inAxis <= SixDOFConstraintSettings.EAxis.TranslationZ)
			{
				mMotorTranslationConstraintPart[(int)inAxis - (int)SixDOFConstraintSettings.EAxis.TranslationX].Deactivate();

				CacheTranslationMotorActive();
			}
			else
			{
				JPH.Assert(inAxis >= SixDOFConstraintSettings.EAxis.RotationX && inAxis <= SixDOFConstraintSettings.EAxis.RotationZ);

				mMotorRotationConstraintPart[(int)inAxis - (int)SixDOFConstraintSettings.EAxis.RotationX].Deactivate();

				CacheRotationMotorActive();
				CacheRotationPositionMotorActive();
			}
		}
	}
	public EMotorState GetMotorState(SixDOFConstraintSettings.EAxis inAxis) { return mMotorState[(int)inAxis]; }

	/// <summary>
	/// Set the target velocity in body 1 constraint space
	/// </summary>
	public Vec3 GetTargetVelocityCS() { return mTargetVelocity; }
	public void SetTargetVelocityCS(Vec3Arg inVelocity) { mTargetVelocity = inVelocity; }

	/// <summary>
	/// Set the target angular velocity in body 2 constraint space (!)
	/// </summary>
	public void SetTargetAngularVelocityCS(Vec3Arg inAngularVelocity) { mTargetAngularVelocity = inAngularVelocity; }
	public Vec3 GetTargetAngularVelocityCS() { return mTargetAngularVelocity; }

	/// <summary>
	/// Set the target position in body 1 constraint space
	/// </summary>
	public Vec3 GetTargetPositionCS() { return mTargetPosition; }
	public void SetTargetPositionCS(Vec3Arg inPosition) { mTargetPosition = inPosition; }

	/// <summary>
	/// Set the target orientation in body 1 constraint space
	/// </summary>
	public void SetTargetOrientationCS(QuatArg inOrientation)
	{
		Quat q_swing, q_twist;
		inOrientation.GetSwingTwist(out q_swing, out q_twist);

		uint clamped_axis;
		mSwingTwistConstraintPart.ClampSwingTwist(ref q_swing, ref q_twist, out clamped_axis);

		if (clamped_axis != 0)
			mTargetOrientation = q_swing * q_twist;
		else
			mTargetOrientation = inOrientation;
	}
	public Quat GetTargetOrientationCS() { return mTargetOrientation; }

	/// <summary>
	/// Set the target orientation in body space (R2 = R1 * inOrientation, where R1 and R2 are the world space rotations for body 1 and 2).
	/// Solve: R2 * ConstraintToBody2 = R1 * ConstraintToBody1 * q (see SwingTwistConstraint::GetSwingTwist) and R2 = R1 * inOrientation for q.
	/// </summary>
	public void SetTargetOrientationBS(QuatArg inOrientation) { SetTargetOrientationCS(mConstraintToBody1.Conjugated() * inOrientation * mConstraintToBody2); }

	/// <summary>
	/// @name Get Lagrange multiplier from last physics update (the linear/angular impulse applied to satisfy the constraint)
	/// </summary>
	public Vec3 GetTotalLambdaPosition() { return IsTranslationFullyConstrained()? mPointConstraintPart.GetTotalLambda() : new Vec3(mTranslationConstraintPart[0].GetTotalLambda(), mTranslationConstraintPart[1].GetTotalLambda(), mTranslationConstraintPart[2].GetTotalLambda()); }
	public Vec3 GetTotalLambdaRotation() { return IsRotationFullyConstrained()? mRotationConstraintPart.GetTotalLambda() : new Vec3(mSwingTwistConstraintPart.GetTotalTwistLambda(), mSwingTwistConstraintPart.GetTotalSwingYLambda(), mSwingTwistConstraintPart.GetTotalSwingZLambda()); }
	public Vec3 GetTotalLambdaMotorTranslation() { return new Vec3(mMotorTranslationConstraintPart[0].GetTotalLambda(), mMotorTranslationConstraintPart[1].GetTotalLambda(), mMotorTranslationConstraintPart[2].GetTotalLambda()); }
	public Vec3 GetTotalLambdaMotorRotation() { return new Vec3(mMotorRotationConstraintPart[0].GetTotalLambda(), mMotorRotationConstraintPart[1].GetTotalLambda(), mMotorRotationConstraintPart[2].GetTotalLambda()); }

	// Calculate properties needed for the position constraint
	private void GetPositionConstraintProperties(out Vec3 outR1PlusU, out Vec3 outR2, out Vec3 outU)
	{
		RVec3 p1 = mBody1.GetCenterOfMassTransform() * mLocalSpacePosition1;
		RVec3 p2 = mBody2.GetCenterOfMassTransform() * mLocalSpacePosition2;
		outR1PlusU = (Vec3)(p2 - mBody1.GetCenterOfMassPosition()); // r1 + u = (p1 - x1) + (p2 - p1) = p2 - x1
		outR2 = (Vec3)(p2 - mBody2.GetCenterOfMassPosition());
		outU = (Vec3)(p2 - p1);
	}

	// Sanitize the translation limits
	private void UpdateTranslationLimits()
	{
		// Set to zero if the limits are inversed
		for (int i = (int)SixDOFConstraintSettings.EAxis.TranslationX; i <= (int)SixDOFConstraintSettings.EAxis.TranslationZ; ++i)
			if (mLimitMin[i] > mLimitMax[i])
				mLimitMin[i] = mLimitMax[i] = 0.0f;
	}

	// Propagate the rotation limits to the constraint part
	private void UpdateRotationLimits()
	{
		if (mSwingTwistConstraintPart.GetSwingType() == ESwingType.Cone)
		{
			// Cone swing upper limit needs to be positive
			mLimitMax[(int)SixDOFConstraintSettings.EAxis.RotationY] = (0.0f < mLimitMax[(int)SixDOFConstraintSettings.EAxis.RotationY] ? mLimitMax[(int)SixDOFConstraintSettings.EAxis.RotationY] : 0.0f);
			mLimitMax[(int)SixDOFConstraintSettings.EAxis.RotationZ] = (0.0f < mLimitMax[(int)SixDOFConstraintSettings.EAxis.RotationZ] ? mLimitMax[(int)SixDOFConstraintSettings.EAxis.RotationZ] : 0.0f);

			// Cone swing limits only support symmetric ranges
			mLimitMin[(int)SixDOFConstraintSettings.EAxis.RotationY] = -mLimitMax[(int)SixDOFConstraintSettings.EAxis.RotationY];
			mLimitMin[(int)SixDOFConstraintSettings.EAxis.RotationZ] = -mLimitMax[(int)SixDOFConstraintSettings.EAxis.RotationZ];
		}

		for (int i = (int)SixDOFConstraintSettings.EAxis.RotationX; i <= (int)SixDOFConstraintSettings.EAxis.RotationZ; ++i)
		{
			// Clamp to [-PI, PI] range
			mLimitMin[i] = Clamp(mLimitMin[i], -JPH_PI, JPH_PI);
			mLimitMax[i] = Clamp(mLimitMax[i], -JPH_PI, JPH_PI);

			// Set to zero if the limits are inversed
			if (mLimitMin[i] > mLimitMax[i])
				mLimitMin[i] = mLimitMax[i] = 0.0f;
		}

		// Pass limits on to constraint part
		mSwingTwistConstraintPart.SetLimits(mLimitMin[(int)SixDOFConstraintSettings.EAxis.RotationX], mLimitMax[(int)SixDOFConstraintSettings.EAxis.RotationX], mLimitMin[(int)SixDOFConstraintSettings.EAxis.RotationY], mLimitMax[(int)SixDOFConstraintSettings.EAxis.RotationY], mLimitMin[(int)SixDOFConstraintSettings.EAxis.RotationZ], mLimitMax[(int)SixDOFConstraintSettings.EAxis.RotationZ]);
	}

	// Update the cached state of which axis are free and which ones are fixed
	private void UpdateFixedFreeAxis()
	{
		uint8 old_free_axis = mFreeAxis;
		uint8 old_fixed_axis = mFixedAxis;

		// Cache which axis are fixed and which ones are free
		mFreeAxis = 0;
		mFixedAxis = 0;
		for (int a = 0; a < (int)SixDOFConstraintSettings.EAxis.Num; ++a)
		{
			float limit = a >= (int)SixDOFConstraintSettings.EAxis.RotationX? JPH_PI : FLT_MAX;

			if (mLimitMin[a] >= mLimitMax[a])
				mFixedAxis |= (uint8)(1 << a);
			else if (mLimitMin[a] <= -limit && mLimitMax[a] >= limit)
				mFreeAxis |= (uint8)(1 << a);
		}

		// On change we deactivate all constraints to reset warm starting
		if (old_free_axis != mFreeAxis || old_fixed_axis != mFixedAxis)
		{
			foreach (ref AxisConstraintPart c in mTranslationConstraintPart.AsSpan())
				c.Deactivate();
			mPointConstraintPart.Deactivate();
			mSwingTwistConstraintPart.Deactivate();
			mRotationConstraintPart.Deactivate();
			foreach (ref AxisConstraintPart c in mMotorTranslationConstraintPart.AsSpan())
				c.Deactivate();
			foreach (ref AngleConstraintPart c in mMotorRotationConstraintPart.AsSpan())
				c.Deactivate();
		}
	}

	// Cache the state of mTranslationMotorActive
	private void CacheTranslationMotorActive()
	{
		mTranslationMotorActive = mMotorState[(int)SixDOFConstraintSettings.EAxis.TranslationX] != EMotorState.Off
			|| mMotorState[(int)SixDOFConstraintSettings.EAxis.TranslationY] != EMotorState.Off
			|| mMotorState[(int)SixDOFConstraintSettings.EAxis.TranslationZ] != EMotorState.Off
			|| HasFriction(SixDOFConstraintSettings.EAxis.TranslationX)
			|| HasFriction(SixDOFConstraintSettings.EAxis.TranslationY)
			|| HasFriction(SixDOFConstraintSettings.EAxis.TranslationZ);
	}

	// Cache the state of mRotationMotorActive
	private void CacheRotationMotorActive()
	{
		mRotationMotorActive = mMotorState[(int)SixDOFConstraintSettings.EAxis.RotationX] != EMotorState.Off
			|| mMotorState[(int)SixDOFConstraintSettings.EAxis.RotationY] != EMotorState.Off
			|| mMotorState[(int)SixDOFConstraintSettings.EAxis.RotationZ] != EMotorState.Off
			|| HasFriction(SixDOFConstraintSettings.EAxis.RotationX)
			|| HasFriction(SixDOFConstraintSettings.EAxis.RotationY)
			|| HasFriction(SixDOFConstraintSettings.EAxis.RotationZ);
	}

	// Cache the state of mRotationPositionMotorActive
	private void CacheRotationPositionMotorActive()
	{
		mRotationPositionMotorActive = 0;
		for (int i = 0; i < 3; ++i)
			if (IsPositionMotor(mMotorState[(int)SixDOFConstraintSettings.EAxis.RotationX + i]))
				mRotationPositionMotorActive |= (uint8)(1 << i);
	}

	/// <summary>
	/// Cache the state of mHasSpringLimits
	/// </summary>
	private void CacheHasSpringLimits()
	{
		mHasSpringLimits = mLimitsSpringSettings[(int)SixDOFConstraintSettings.EAxis.TranslationX].mFrequency > 0.0f
			|| mLimitsSpringSettings[(int)SixDOFConstraintSettings.EAxis.TranslationY].mFrequency > 0.0f
			|| mLimitsSpringSettings[(int)SixDOFConstraintSettings.EAxis.TranslationZ].mFrequency > 0.0f;
	}

	// Constraint settings helper functions
	private bool IsTranslationConstrained() { return (mFreeAxis & 0b111) != 0b111; }
	private bool IsTranslationFullyConstrained() { return (mFixedAxis & 0b111) == 0b111 && !mHasSpringLimits; }
	private bool IsRotationConstrained() { return (mFreeAxis & 0b111000) != 0b111000; }
	private bool IsRotationFullyConstrained() { return (mFixedAxis & 0b111000) == 0b111000; }
	private bool HasFriction(SixDOFConstraintSettings.EAxis inAxis) { return !IsFixedAxis(inAxis) && mMaxFriction[(int)inAxis] > 0.0f; }

	// CONFIGURATION PROPERTIES FOLLOW

	// Local space constraint positions
	private Vec3 mLocalSpacePosition1;
	private Vec3 mLocalSpacePosition2;

	// Transforms from constraint space to body space
	private Quat mConstraintToBody1;
	private Quat mConstraintToBody2;

	// Limits
	private uint8 mFreeAxis = 0;												// Bitmask of free axis (bit 0 = TranslationX)
	private uint8 mFixedAxis = 0;												// Bitmask of fixed axis (bit 0 = TranslationX)
	private bool mTranslationMotorActive = false;							// If any of the translational frictions / motors are active
	private bool mRotationMotorActive = false;								// If any of the rotational frictions / motors are active
	private uint8 mRotationPositionMotorActive = 0;							// Bitmask of axis that have position motor active (bit 0 = RotationX)
	private bool mHasSpringLimits = false;									// If any of the limit springs have a non-zero frequency/stiffness
	private readonly float[] mLimitMin = new float[(int)SixDOFConstraintSettings.EAxis.Num];
	private readonly float[] mLimitMax = new float[(int)SixDOFConstraintSettings.EAxis.Num];
	private readonly SpringSettings[] mLimitsSpringSettings = new SpringSettings[(int)SixDOFConstraintSettings.EAxis.NumTranslation];

	// Motor settings for each axis
	private readonly MotorSettings[] mMotorSettings = Array.ConvertAll(new MotorSettings[(int)SixDOFConstraintSettings.EAxis.Num], _ => new MotorSettings());

	// Friction settings for each axis
	private readonly float[] mMaxFriction = new float[(int)SixDOFConstraintSettings.EAxis.Num];

	// Motor controls
	private readonly EMotorState[] mMotorState = new EMotorState[(int)SixDOFConstraintSettings.EAxis.Num] { EMotorState.Off, EMotorState.Off, EMotorState.Off, EMotorState.Off, EMotorState.Off, EMotorState.Off };
	private Vec3 mTargetVelocity = Vec3.sZero();
	private Vec3 mTargetAngularVelocity = Vec3.sZero();
	private Vec3 mTargetPosition = Vec3.sZero();
	private Quat mTargetOrientation = Quat.sIdentity();

	// RUN TIME PROPERTIES FOLLOW

	// Constraint space axis in world space
	private readonly Vec3[] mTranslationAxis = new Vec3[3];
	private readonly Vec3[] mRotationAxis = new Vec3[3];

	// Translation displacement (valid when translation axis has a range limit)
	private readonly float[] mDisplacement = new float[3];

	// Individual constraint parts for translation, or a combined point constraint part if all axis are fixed
	private readonly AxisConstraintPart[] mTranslationConstraintPart = new AxisConstraintPart[3];
	private PointConstraintPart mPointConstraintPart;

	// Individual constraint parts for rotation or a combined constraint part if rotation is fixed
	private SwingTwistConstraintPart mSwingTwistConstraintPart;
	private RotationEulerConstraintPart mRotationConstraintPart;

	// Motor or friction constraints
	private readonly AxisConstraintPart[] mMotorTranslationConstraintPart = new AxisConstraintPart[3];
	private readonly AngleConstraintPart[] mMotorRotationConstraintPart = new AngleConstraintPart[3];
}
