// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Swing twist constraint settings, used to create a swing twist constraint
/// All values in this structure are copied to the swing twist constraint and the settings object is no longer needed afterwards.
///
/// This image describes the limit settings:
/// @image html Docs/SwingTwistConstraint.png
/// </summary>
public sealed class SwingTwistConstraintSettings : TwoBodyConstraintSettings
{
	// See: ConstraintSettings::SaveBinaryState
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(mSpace);
		stream.Write(mPosition1);
		stream.Write(mTwistAxis1);
		stream.Write(mPlaneAxis1);
		stream.Write(mPosition2);
		stream.Write(mTwistAxis2);
		stream.Write(mPlaneAxis2);
		stream.Write(mSwingType);
		stream.Write(mNormalHalfConeAngle);
		stream.Write(mPlaneHalfConeAngle);
		stream.Write(mTwistMinAngle);
		stream.Write(mTwistMaxAngle);
		stream.Write(mMaxFrictionTorque);
		mSwingMotorSettings.SaveBinaryState(stream);
		mTwistMotorSettings.SaveBinaryState(stream);
	}

	/// <summary>
	/// Create an instance of this constraint
	/// </summary>
	public override TwoBodyConstraint Create(Body body1, Body body2) => new SwingTwistConstraint(body1, body2, this);

	/// <summary>
	/// This determines in which space the constraint is setup, all properties below should be in the specified space
	/// </summary>
	[Serialize(0)]
	public EConstraintSpace mSpace = EConstraintSpace.WorldSpace;

	/// <summary>
	/// @name Body 1 constraint reference frame (space determined by mSpace)
	/// </summary>
	[Serialize(1)]
	public RVec3 mPosition1 = RVec3.sZero();
	[Serialize(2)]
	public Vec3 mTwistAxis1 = Vec3.sAxisX();
	[Serialize(3)]
	public Vec3 mPlaneAxis1 = Vec3.sAxisY();

	/// <summary>
	/// @name Body 2 constraint reference frame (space determined by mSpace)
	/// </summary>
	[Serialize(4)]
	public RVec3 mPosition2 = RVec3.sZero();
	[Serialize(5)]
	public Vec3 mTwistAxis2 = Vec3.sAxisX();
	[Serialize(6)]
	public Vec3 mPlaneAxis2 = Vec3.sAxisY();

	/// <summary>
	/// The type of swing constraint that we want to use.
	/// </summary>
	[Serialize(7)]
	public ESwingType mSwingType = ESwingType.Cone;

	/// <summary>
	/// @name Swing rotation limits
	/// </summary>
	/// <summary>
	/// See image at Detailed Description. Angle in radians.
	/// </summary>
	[Serialize(8)]
	public float mNormalHalfConeAngle = 0.0f;
	/// <summary>
	/// See image at Detailed Description. Angle in radians.
	/// </summary>
	[Serialize(9)]
	public float mPlaneHalfConeAngle = 0.0f;

	/// <summary>
	/// @name Twist rotation limits
	/// </summary>
	/// <summary>
	/// See image at Detailed Description. Angle in radians. Should be \f$\in [-\pi, \pi]\f$.
	/// </summary>
	[Serialize(10)]
	public float mTwistMinAngle = 0.0f;
	/// <summary>
	/// See image at Detailed Description. Angle in radians. Should be \f$\in [-\pi, \pi]\f$.
	/// </summary>
	[Serialize(11)]
	public float mTwistMaxAngle = 0.0f;

	/// <summary>
	/// @name Friction
	/// </summary>
	/// <summary>
	/// Maximum amount of torque (N m) to apply as friction when the constraint is not powered by a motor
	/// </summary>
	[Serialize(12)]
	public float mMaxFrictionTorque = 0.0f;

	/// <summary>
	/// @name In case the constraint is powered, this determines the motor settings around the swing and twist axis
	/// </summary>
	[Serialize(13)]
	public MotorSettings mSwingMotorSettings = new();
	[Serialize(14)]
	public MotorSettings mTwistMotorSettings = new();

	// See: ConstraintSettings::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mSpace);
		stream.Read(ref mPosition1);
		stream.Read(ref mTwistAxis1);
		stream.Read(ref mPlaneAxis1);
		stream.Read(ref mPosition2);
		stream.Read(ref mTwistAxis2);
		stream.Read(ref mPlaneAxis2);
		stream.Read(ref mSwingType);
		stream.Read(ref mNormalHalfConeAngle);
		stream.Read(ref mPlaneHalfConeAngle);
		stream.Read(ref mTwistMinAngle);
		stream.Read(ref mTwistMaxAngle);
		stream.Read(ref mMaxFrictionTorque);
		mSwingMotorSettings.RestoreBinaryState(stream);
		mTwistMotorSettings.RestoreBinaryState(stream);
	}
}

/// <summary>
/// A swing twist constraint is a specialized constraint for humanoid ragdolls that allows limited rotation only
///
/// @see SwingTwistConstraintSettings for a description of the limits
/// </summary>
public sealed class SwingTwistConstraint : TwoBodyConstraint
{
	/// <summary>
	/// Construct swing twist constraint
	/// </summary>
	public SwingTwistConstraint(Body body1, Body body2, SwingTwistConstraintSettings settings) : base(body1, body2, settings)
	{
		mNormalHalfConeAngle = settings.mNormalHalfConeAngle;
		mPlaneHalfConeAngle = settings.mPlaneHalfConeAngle;
		mTwistMinAngle = settings.mTwistMinAngle;
		mTwistMaxAngle = settings.mTwistMaxAngle;
		mMaxFrictionTorque = settings.mMaxFrictionTorque;
		mSwingMotorSettings = settings.mSwingMotorSettings;
		mTwistMotorSettings = settings.mTwistMotorSettings;

		// Override swing type
		mSwingTwistConstraintPart.SetSwingType(settings.mSwingType);

		// Calculate rotation needed to go from constraint space to body1 local space
		Vec3 normal_axis1 = settings.mPlaneAxis1.Cross(settings.mTwistAxis1);
		Mat44 c_to_b1 = new(new Vec4(settings.mTwistAxis1, 0), new Vec4(normal_axis1, 0), new Vec4(settings.mPlaneAxis1, 0), new Vec4(0, 0, 0, 1));
		mConstraintToBody1 = c_to_b1.GetQuaternion();

		// Calculate rotation needed to go from constraint space to body2 local space
		Vec3 normal_axis2 = settings.mPlaneAxis2.Cross(settings.mTwistAxis2);
		Mat44 c_to_b2 = new(new Vec4(settings.mTwistAxis2, 0), new Vec4(normal_axis2, 0), new Vec4(settings.mPlaneAxis2, 0), new Vec4(0, 0, 0, 1));
		mConstraintToBody2 = c_to_b2.GetQuaternion();

		if (settings.mSpace == EConstraintSpace.WorldSpace)
		{
			// If all properties were specified in world space, take them to local space now
			mLocalSpacePosition1 = (Vec3)(body1.GetInverseCenterOfMassTransform() * settings.mPosition1);
			mConstraintToBody1 = body1.GetRotation().Conjugated() * mConstraintToBody1;

			mLocalSpacePosition2 = (Vec3)(body2.GetInverseCenterOfMassTransform() * settings.mPosition2);
			mConstraintToBody2 = body2.GetRotation().Conjugated() * mConstraintToBody2;
		}
		else
		{
			mLocalSpacePosition1 = (Vec3)settings.mPosition1;
			mLocalSpacePosition2 = (Vec3)settings.mPosition2;
		}

		UpdateLimits();
	}

	/// <summary>
	/// @name Generic interface of a constraint
	/// </summary>
	public override EConstraintSubType GetSubType() => EConstraintSubType.SwingTwist;

	public override void NotifyShapeChanged(in BodyID bodyID, Vec3Arg deltaCOM)
	{
		if (mBody1.GetID() == bodyID)
			mLocalSpacePosition1 -= deltaCOM;
		else if (mBody2.GetID() == bodyID)
			mLocalSpacePosition2 -= deltaCOM;
	}

	public override void SetupVelocityConstraint(float deltaTime)
	{
		// Setup point constraint
		Mat44 rotation1 = Mat44.sRotation(mBody1.GetRotation());
		Mat44 rotation2 = Mat44.sRotation(mBody2.GetRotation());
		mPointConstraintPart.CalculateConstraintProperties(mBody1, rotation1, mLocalSpacePosition1, mBody2, rotation2, mLocalSpacePosition2);

		// GetRotationInConstraintSpace written out since we reuse the sub expressions
		Quat constraint_body1_to_world = mBody1.GetRotation() * mConstraintToBody1;
		Quat constraint_body2_to_world = mBody2.GetRotation() * mConstraintToBody2;
		Quat q = constraint_body1_to_world.Conjugated() * constraint_body2_to_world;

		// Calculate constraint properties for the swing twist limit
		mSwingTwistConstraintPart.CalculateConstraintProperties(mBody1, mBody2, q, constraint_body1_to_world);

		if (mSwingMotorState != EMotorState.Off || mTwistMotorState != EMotorState.Off || mMaxFrictionTorque > 0.0f)
		{
			// Calculate rotation motor axis
			Mat44 ws_axis = Mat44.sRotation(constraint_body2_to_world);
			// Port: unrolled; in the loop the JIT rebuilt ws_axis (zeroed and stored it on the stack) for every iteration.
			MotorAxis(0) = ws_axis.GetColumn3(0);
			MotorAxis(1) = ws_axis.GetColumn3(1);
			MotorAxis(2) = ws_axis.GetColumn3(2);

			Vec3 rotation_error = new();
			if (IsPositionMotor(mSwingMotorState) || IsPositionMotor(mTwistMotorState))
			{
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

				// Approximate error angles
				// The imaginary part of a quaternion is rotation_axis * sin(angle / 2)
				// If angle is small, sin(x) = x so angle[i] ~ 2.0f * rotation_axis[i]
				// We'll be making small time steps, so if the angle is not small at least the sign will be correct and we'll move in the right direction
				rotation_error = -2.0f * diff.GetXYZ();
			}

			// Swing motor
			switch (mSwingMotorState)
			{
			case EMotorState.Off:
				if (mMaxFrictionTorque > 0.0f)
				{
					// Enable friction
					for (int i = 1; i < 3; ++i)
						MotorPart(i).CalculateConstraintProperties(mBody1, mBody2, MotorAxis(i), 0.0f);
				}
				else
				{
					// Disable friction
					for (int i = 0; i < 3; ++i)
						MotorPart(i).Deactivate();
				}
				break;

			case EMotorState.Velocity:
				// Use motor to create angular velocity around desired axis
				for (int i = 1; i < 3; ++i)
					MotorPart(i).CalculateConstraintProperties(mBody1, mBody2, MotorAxis(i), -mTargetAngularVelocity[(uint)i]);
				break;

			case EMotorState.Position:
				// Use motor to drive rotation error to zero
				if (mSwingMotorSettings.mSpringSettings.HasStiffness())
				{
					for (int i = 1; i < 3; ++i)
						MotorPart(i).CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, mBody1, mBody2, MotorAxis(i), 0.0f, rotation_error[(uint)i], mSwingMotorSettings.mSpringSettings);
				}
				else
				{
					for (int i = 1; i < 3; ++i)
						MotorPart(i).Deactivate();
				}
				break;

			case EMotorState.PositionAndVelocity:
				// Use motor to drive rotation error to zero
				if (mSwingMotorSettings.mSpringSettings.HasStiffnessOrDamping())
				{
					for (int i = 1; i < 3; ++i)
						MotorPart(i).CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, mBody1, mBody2, MotorAxis(i), -mTargetAngularVelocity[(uint)i], rotation_error[(uint)i], mSwingMotorSettings.mSpringSettings);
				}
				else
				{
					for (int i = 1; i < 3; ++i)
						MotorPart(i).Deactivate();
				}
				break;
			}

			// Twist motor
			switch (mTwistMotorState)
			{
			case EMotorState.Off:
				if (mMaxFrictionTorque > 0.0f)
				{
					// Enable friction
					MotorPart(0).CalculateConstraintProperties(mBody1, mBody2, MotorAxis(0), 0.0f);
				}
				else
				{
					// Disable friction
					MotorPart(0).Deactivate();
				}
				break;

			case EMotorState.Velocity:
				// Use motor to create angular velocity around desired axis
				MotorPart(0).CalculateConstraintProperties(mBody1, mBody2, MotorAxis(0), -mTargetAngularVelocity[0]);
				break;

			case EMotorState.Position:
				// Use motor to drive rotation error to zero
				if (mTwistMotorSettings.mSpringSettings.HasStiffness())
					MotorPart(0).CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, mBody1, mBody2, MotorAxis(0), 0.0f, rotation_error[0], mTwistMotorSettings.mSpringSettings);
				else
					MotorPart(0).Deactivate();
				break;

			case EMotorState.PositionAndVelocity:
				// Use motor to drive rotation error to zero
				if (mTwistMotorSettings.mSpringSettings.HasStiffnessOrDamping())
					MotorPart(0).CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, mBody1, mBody2, MotorAxis(0), -mTargetAngularVelocity[0], rotation_error[0], mTwistMotorSettings.mSpringSettings);
				else
					MotorPart(0).Deactivate();
				break;
			}
		}
		else
		{
			// Disable rotation motor
			for (int i = 0; i < 3; ++i)
				MotorPart(i).Deactivate();
		}
	}

	public override void ResetWarmStart()
	{
		for (int i = 0; i < 3; ++i)
			MotorPart(i).Deactivate();
		mSwingTwistConstraintPart.Deactivate();
		mPointConstraintPart.Deactivate();
	}

	public override void WarmStartVelocityConstraint(float warmStartImpulseRatio)
	{
		// Warm starting: Apply previous frame impulse
		for (int i = 0; i < 3; ++i)
			MotorPart(i).WarmStart(mBody1, mBody2, warmStartImpulseRatio);
		mSwingTwistConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);
		mPointConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);
	}

	public override bool SolveVelocityConstraint(float deltaTime)
	{
		bool impulse = false;

		// Solve twist rotation motor
		if (MotorPart(0).IsActive())
		{
			// Twist limits
			float min_twist_limit, max_twist_limit;
			if (mTwistMotorState == EMotorState.Off)
			{
				max_twist_limit = deltaTime * mMaxFrictionTorque;
				min_twist_limit = -max_twist_limit;
			}
			else
			{
				min_twist_limit = deltaTime * mTwistMotorSettings.mMinTorqueLimit;
				max_twist_limit = deltaTime * mTwistMotorSettings.mMaxTorqueLimit;
			}

			impulse |= MotorPart(0).SolveVelocityConstraint(mBody1, mBody2, MotorAxis(0), min_twist_limit, max_twist_limit);
		}

		// Solve swing rotation motor
		if (MotorPart(1).IsActive())
		{
			// Swing parts should turn on / off together
			JPH.Assert(MotorPart(2).IsActive());

			// Swing limits
			float min_swing_limit, max_swing_limit;
			if (mSwingMotorState == EMotorState.Off)
			{
				max_swing_limit = deltaTime * mMaxFrictionTorque;
				min_swing_limit = -max_swing_limit;
			}
			else
			{
				min_swing_limit = deltaTime * mSwingMotorSettings.mMinTorqueLimit;
				max_swing_limit = deltaTime * mSwingMotorSettings.mMaxTorqueLimit;
			}

			for (int i = 1; i < 3; ++i)
				impulse |= MotorPart(i).SolveVelocityConstraint(mBody1, mBody2, MotorAxis(i), min_swing_limit, max_swing_limit);
		}
		else
		{
			// Swing parts should turn on / off together
			JPH.Assert(!MotorPart(2).IsActive());
		}

		// Solve rotation limits
		impulse |= mSwingTwistConstraintPart.SolveVelocityConstraint(mBody1, mBody2);

		// Solve position constraint
		impulse |= mPointConstraintPart.SolveVelocityConstraint(mBody1, mBody2);

		return impulse;
	}

	public override bool SolvePositionConstraint(float deltaTime, float baumgarte)
	{
		bool impulse = false;

		// Solve rotation violations
		Quat q = GetRotationInConstraintSpace();
		impulse |= mSwingTwistConstraintPart.SolvePositionConstraint(mBody1, mBody2, q, mConstraintToBody1, mConstraintToBody2, baumgarte);

		// Solve position violations
		mPointConstraintPart.CalculateConstraintProperties(mBody1, Mat44.sRotation(mBody1.GetRotation()), mLocalSpacePosition1, mBody2, Mat44.sRotation(mBody2.GetRotation()), mLocalSpacePosition2);
		impulse |= mPointConstraintPart.SolvePositionConstraint(mBody1, mBody2, baumgarte);

		return impulse;
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer renderer)
	{
		// Get constraint properties in world space
		RMat44 transform1 = mBody1.GetCenterOfMassTransform();
		RVec3 position1 = transform1 * mLocalSpacePosition1;
		Quat rotation1 = mBody1.GetRotation() * mConstraintToBody1;
		Quat rotation2 = mBody2.GetRotation() * mConstraintToBody2;

		// Draw constraint orientation
		renderer.DrawCoordinateSystem(RMat44.sRotationTranslation(rotation1, position1), mDrawConstraintSize);

		// Draw current swing and twist
		Quat q = GetRotationInConstraintSpace();
		Quat q_swing, q_twist;
		q.GetSwingTwist(out q_swing, out q_twist);
		renderer.DrawLine(position1, position1 + mDrawConstraintSize * (rotation1 * q_twist).RotateAxisY(), Color.sWhite);
		renderer.DrawLine(position1, position1 + mDrawConstraintSize * (rotation1 * q_swing).RotateAxisX(), Color.sWhite);

		if (IsVelocityMotor(mSwingMotorState) || IsVelocityMotor(mTwistMotorState))
		{
			// Draw target angular velocity
			renderer.DrawArrow(position1, position1 + rotation2 * mTargetAngularVelocity, Color.sRed, 0.1f);
		}
		if (IsPositionMotor(mSwingMotorState) || IsPositionMotor(mTwistMotorState))
		{
			// Draw motor swing and twist
			Quat swing, twist;
			mTargetOrientation.GetSwingTwist(out swing, out twist);
			renderer.DrawLine(position1, position1 + mDrawConstraintSize * (rotation1 * twist).RotateAxisY(), Color.sYellow);
			renderer.DrawLine(position1, position1 + mDrawConstraintSize * (rotation1 * swing).RotateAxisX(), Color.sCyan);
		}
	}

	public override void DrawConstraintLimits(DebugRenderer renderer)
	{
		// Get matrix that transforms from constraint space to world space
		RMat44 constraint_to_world = RMat44.sRotationTranslation(mBody1.GetRotation() * mConstraintToBody1, mBody1.GetCenterOfMassTransform() * mLocalSpacePosition1);

		// Draw limits
		if (mSwingTwistConstraintPart.GetSwingType() == ESwingType.Pyramid)
			renderer.DrawSwingPyramidLimits(constraint_to_world, -mPlaneHalfConeAngle, mPlaneHalfConeAngle, -mNormalHalfConeAngle, mNormalHalfConeAngle, mDrawConstraintSize, Color.sGreen, DebugRenderer.ECastShadow.Off);
		else
			renderer.DrawSwingConeLimits(constraint_to_world, mPlaneHalfConeAngle, mNormalHalfConeAngle, mDrawConstraintSize, Color.sGreen, DebugRenderer.ECastShadow.Off);
		renderer.DrawPie(constraint_to_world.GetTranslation(), mDrawConstraintSize, constraint_to_world.GetAxisX(), constraint_to_world.GetAxisY(), mTwistMinAngle, mTwistMaxAngle, Color.sPurple, DebugRenderer.ECastShadow.Off);
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		mPointConstraintPart.SaveState(stream);
		mSwingTwistConstraintPart.SaveState(stream);
		foreach (AngleConstraintPart c in MotorParts())
			c.SaveState(stream);

		stream.Write(mSwingMotorState);
		stream.Write(mTwistMotorState);
		stream.Write(mTargetAngularVelocity);
		stream.Write(mTargetOrientation);
	}

	public override void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		mPointConstraintPart.RestoreState(stream);
		mSwingTwistConstraintPart.RestoreState(stream);
		foreach (ref AngleConstraintPart c in MotorParts())
			c.RestoreState(stream);

		stream.Read(ref mSwingMotorState);
		stream.Read(ref mTwistMotorState);
		stream.Read(ref mTargetAngularVelocity);
		stream.Read(ref mTargetOrientation);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		SwingTwistConstraintSettings settings = new();
		ToConstraintSettings(settings);
		settings.mSpace = EConstraintSpace.LocalToBodyCOM;
		settings.mPosition1 = (RVec3)mLocalSpacePosition1;
		settings.mTwistAxis1 = mConstraintToBody1.RotateAxisX();
		settings.mPlaneAxis1 = mConstraintToBody1.RotateAxisZ();
		settings.mPosition2 = (RVec3)mLocalSpacePosition2;
		settings.mTwistAxis2 = mConstraintToBody2.RotateAxisX();
		settings.mPlaneAxis2 = mConstraintToBody2.RotateAxisZ();
		settings.mSwingType = mSwingTwistConstraintPart.GetSwingType();
		settings.mNormalHalfConeAngle = mNormalHalfConeAngle;
		settings.mPlaneHalfConeAngle = mPlaneHalfConeAngle;
		settings.mTwistMinAngle = mTwistMinAngle;
		settings.mTwistMaxAngle = mTwistMaxAngle;
		settings.mMaxFrictionTorque = mMaxFrictionTorque;
		settings.mSwingMotorSettings = mSwingMotorSettings;
		settings.mTwistMotorSettings = mTwistMotorSettings;
		return settings;
	}

	/// <summary>
	/// @name Constraint reference frame
	/// </summary>
	public override Mat44 GetConstraintToBody1Matrix() => Mat44.sRotationTranslation(mConstraintToBody1, mLocalSpacePosition1);

	public override Mat44 GetConstraintToBody2Matrix() => Mat44.sRotationTranslation(mConstraintToBody2, mLocalSpacePosition2);

	public Vec3 GetLocalSpacePosition1() => mLocalSpacePosition1;

	public Vec3 GetLocalSpacePosition2() => mLocalSpacePosition2;

	public Quat GetConstraintToBody1() => mConstraintToBody1;

	public Quat GetConstraintToBody2() => mConstraintToBody2;

	/// <summary>
	/// @name Constraint limits
	/// </summary>
	public float GetNormalHalfConeAngle() => mNormalHalfConeAngle;

	public void SetNormalHalfConeAngle(float angle)
	{
		mNormalHalfConeAngle = angle;
		UpdateLimits();
	}

	public float GetPlaneHalfConeAngle() => mPlaneHalfConeAngle;

	public void SetPlaneHalfConeAngle(float angle)
	{
		mPlaneHalfConeAngle = angle;
		UpdateLimits();
	}

	public float GetTwistMinAngle() => mTwistMinAngle;

	public void SetTwistMinAngle(float angle)
	{
		mTwistMinAngle = angle;
		UpdateLimits();
	}

	public float GetTwistMaxAngle() => mTwistMaxAngle;

	public void SetTwistMaxAngle(float angle)
	{
		mTwistMaxAngle = angle;
		UpdateLimits();
	}

	/// <summary>
	/// @name Motor settings
	/// </summary>
	// const MotorSettings &GetSwingMotorSettings() const { return mSwingMotorSettings; }
	public ref MotorSettings GetSwingMotorSettings() => ref mSwingMotorSettings;

	// const MotorSettings &GetTwistMotorSettings() const { return mTwistMotorSettings; }
	public ref MotorSettings GetTwistMotorSettings() => ref mTwistMotorSettings;

	/// <summary>
	/// @name Friction control
	/// </summary>
	public void SetMaxFrictionTorque(float frictionTorque) => mMaxFrictionTorque = frictionTorque;

	public float GetMaxFrictionTorque() => mMaxFrictionTorque;

	/// <summary>
	/// @name Motor controls
	/// </summary>
	/// <summary>
	/// Controls if the motors are on or off
	/// </summary>
	public void SetSwingMotorState(EMotorState state)
	{
		JPH.Assert(state == EMotorState.Off || mSwingMotorSettings.IsValid());

		if (mSwingMotorState != state)
		{
			mSwingMotorState = state;

			// Ensure that warm starting next frame doesn't apply any impulses (motor parts are repurposed for different modes)
			for (int i = 0; i < 3; ++i)
				MotorPart(i).Deactivate();
		}
	}

	public EMotorState GetSwingMotorState() => mSwingMotorState;

	public void SetTwistMotorState(EMotorState state)
	{
		JPH.Assert(state == EMotorState.Off || mTwistMotorSettings.IsValid());

		if (mTwistMotorState != state)
		{
			mTwistMotorState = state;

			// Ensure that warm starting next frame doesn't apply any impulses (motor parts are repurposed for different modes)
			MotorPart(0).Deactivate();
		}
	}

	public EMotorState GetTwistMotorState() => mTwistMotorState;

	/// <summary>
	/// Set the target angular velocity of body 2 in constraint space of body 2
	/// </summary>
	public void SetTargetAngularVelocityCS(Vec3Arg angularVelocity) => mTargetAngularVelocity = angularVelocity;

	public Vec3 GetTargetAngularVelocityCS() => mTargetAngularVelocity;

	/// <summary>
	/// Set the target angular velocity of body 2 in body 2 space
	/// </summary>
	public void SetTargetAngularVelocityBS(Vec3Arg angularVelocity) => mTargetAngularVelocity = mConstraintToBody2.InverseRotate(angularVelocity);

	/// <summary>
	/// Set the target orientation in constraint space (drives constraint to: GetRotationInConstraintSpace() == inOrientation)
	/// </summary>
	public void SetTargetOrientationCS(QuatArg orientation)
	{
		Quat q_swing, q_twist;
		orientation.GetSwingTwist(out q_swing, out q_twist);

		uint clamped_axis;
		mSwingTwistConstraintPart.ClampSwingTwist(ref q_swing, ref q_twist, out clamped_axis);

		if (clamped_axis != 0)
			mTargetOrientation = q_swing * q_twist;
		else
			mTargetOrientation = orientation;
	}

	public Quat GetTargetOrientationCS() => mTargetOrientation;

	/// <summary>
	/// Set the target orientation in body space (R2 = R1 * inOrientation, where R1 and R2 are the world space rotations for body 1 and 2).
	/// Solve: R2 * ConstraintToBody2 = R1 * ConstraintToBody1 * q (see SwingTwistConstraint::GetSwingTwist) and R2 = R1 * inOrientation for q.
	/// </summary>
	public void SetTargetOrientationBS(QuatArg orientation) => SetTargetOrientationCS(mConstraintToBody1.Conjugated() * orientation * mConstraintToBody2);

	/// <summary>
	/// Get current rotation of constraint in constraint space.
	/// Solve: R2 * ConstraintToBody2 = R1 * ConstraintToBody1 * q for q.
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
		Quat constraint_body1_to_world = mBody1.GetRotation() * mConstraintToBody1;
		Quat constraint_body2_to_world = mBody2.GetRotation() * mConstraintToBody2;
		return constraint_body1_to_world.Conjugated() * constraint_body2_to_world;
	}

	/// <summary>
	/// @name Get Lagrange multiplier from last physics update (the linear/angular impulse applied to satisfy the constraint)
	/// </summary>
	public Vec3 GetTotalLambdaPosition() => mPointConstraintPart.GetTotalLambda();

	public float GetTotalLambdaTwist() => mSwingTwistConstraintPart.GetTotalTwistLambda();

	public float GetTotalLambdaSwingY() => mSwingTwistConstraintPart.GetTotalSwingYLambda();

	public float GetTotalLambdaSwingZ() => mSwingTwistConstraintPart.GetTotalSwingZLambda();

	public Vec3 GetTotalLambdaMotor() => new Vec3(MotorPart(0).GetTotalLambda(), MotorPart(1).GetTotalLambda(), MotorPart(2).GetTotalLambda());

	// Update the limits in the swing twist constraint part
	private void UpdateLimits() =>
		// Pass limits on to swing twist constraint part
		mSwingTwistConstraintPart.SetLimits(mTwistMinAngle, mTwistMaxAngle, -mPlaneHalfConeAngle, mPlaneHalfConeAngle, -mNormalHalfConeAngle, mNormalHalfConeAngle);

	// CONFIGURATION PROPERTIES FOLLOW

	// Local space constraint positions
	private Vec3 mLocalSpacePosition1;
	private Vec3 mLocalSpacePosition2;

	// Transforms from constraint space to body space
	private Quat mConstraintToBody1;
	private Quat mConstraintToBody2;

	// Limits
	private float mNormalHalfConeAngle;
	private float mPlaneHalfConeAngle;
	private float mTwistMinAngle;
	private float mTwistMaxAngle;

	// Friction
	private float mMaxFrictionTorque;

	// Motor controls
	private MotorSettings mSwingMotorSettings;
	private MotorSettings mTwistMotorSettings;
	private EMotorState mSwingMotorState = EMotorState.Off;
	private EMotorState mTwistMotorState = EMotorState.Off;
	private Vec3 mTargetAngularVelocity = Vec3.sZero();
	private Quat mTargetOrientation = Quat.sIdentity();

	// RUN TIME PROPERTIES FOLLOW

	// Port: the C++ members are arrays inside the constraint. Storage_3 keeps them inline, and these accessors index it without the
	// inline array indexer (a call to AsSpan and InlineArrayFirstElementRef under Native AOT) and without a bounds check; i is 0 to 2.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private ref AngleConstraintPart MotorPart(int index) => ref Unsafe.Add(ref Unsafe.As<Storage_3<AngleConstraintPart>, AngleConstraintPart>(ref mMotorConstraintPart), index);

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private Span<AngleConstraintPart> MotorParts() => MemoryMarshal.CreateSpan(ref MotorPart(0), 3);

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private ref Vec3 MotorAxis(int index) => ref Unsafe.Add(ref Unsafe.As<Storage_3<Vec3>, Vec3>(ref mWorldSpaceMotorAxis), index);

	// Rotation axis for motor constraint parts
	// Port: inline storage (Storage_3 holds the elements inside the constraint), as the C++ array member does; a managed array is a second object with bounds checks and a cache line apart.
	private Storage_3<Vec3> mWorldSpaceMotorAxis;

	// The constraint parts
	private PointConstraintPart mPointConstraintPart = new();
	private SwingTwistConstraintPart mSwingTwistConstraintPart = new();
	private Storage_3<AngleConstraintPart> mMotorConstraintPart;
}
