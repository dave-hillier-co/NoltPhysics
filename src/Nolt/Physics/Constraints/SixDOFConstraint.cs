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
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(mSpace);
		stream.Write(mPosition1);
		stream.Write(mAxisX1);
		stream.Write(mAxisY1);
		stream.Write(mPosition2);
		stream.Write(mAxisX2);
		stream.Write(mAxisY2);
		stream.WriteBytes(MemoryMarshal.AsBytes(mMaxFriction.AsSpan()));
		stream.Write(mSwingType);
		stream.WriteBytes(MemoryMarshal.AsBytes(mLimitMin.AsSpan()));
		stream.WriteBytes(MemoryMarshal.AsBytes(mLimitMax.AsSpan()));
		foreach (SpringSettings s in mLimitsSpringSettings)
			s.SaveBinaryState(stream);
		foreach (MotorSettings m in mMotorSettings)
			m.SaveBinaryState(stream);
	}

	/// <summary>
	/// Create an instance of this constraint
	/// </summary>
	public override TwoBodyConstraint Create(Body body1, Body body2) => new SixDOFConstraint(body1, body2, this);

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
	public void MakeFreeAxis(EAxis axis) { mLimitMin[(int)axis] = -FLT_MAX; mLimitMax[(int)axis] = FLT_MAX; }
	public bool IsFreeAxis(EAxis axis) => mLimitMin[(int)axis] == -FLT_MAX && mLimitMax[(int)axis] == FLT_MAX;

	/// <summary>
	/// Make axis fixed (fixed at value 0)
	/// </summary>
	public void MakeFixedAxis(EAxis axis) { mLimitMin[(int)axis] = FLT_MAX; mLimitMax[(int)axis] = -FLT_MAX; }
	public bool IsFixedAxis(EAxis axis) => mLimitMin[(int)axis] >= mLimitMax[(int)axis];

	/// <summary>
	/// Set a valid range for the constraint (if inMax &lt; inMin, the axis will become fixed)
	/// </summary>
	public void SetLimitedAxis(EAxis axis, float min, float max) { mLimitMin[(int)axis] = min; mLimitMax[(int)axis] = max; }

	/// <summary>
	/// Motor settings for each axis
	/// </summary>
	[Serialize(12)]
	public MotorSettings[] mMotorSettings = Array.ConvertAll(new MotorSettings[(int)EAxis.Num], _ => new MotorSettings());

	// See: ConstraintSettings::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mSpace);
		stream.Read(ref mPosition1);
		stream.Read(ref mAxisX1);
		stream.Read(ref mAxisY1);
		stream.Read(ref mPosition2);
		stream.Read(ref mAxisX2);
		stream.Read(ref mAxisY2);
		stream.ReadBytes(MemoryMarshal.AsBytes(mMaxFriction.AsSpan()));
		stream.Read(ref mSwingType);
		stream.ReadBytes(MemoryMarshal.AsBytes(mLimitMin.AsSpan()));
		stream.ReadBytes(MemoryMarshal.AsBytes(mLimitMax.AsSpan()));
		foreach (ref SpringSettings s in mLimitsSpringSettings.AsSpan())
			s.RestoreBinaryState(stream);
		foreach (ref MotorSettings m in mMotorSettings.AsSpan())
			m.RestoreBinaryState(stream);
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
	public SixDOFConstraint(Body body1, Body body2, SixDOFConstraintSettings settings) :
		base(body1, body2, settings)
	{
		// Override swing type
		_swingTwistConstraintPart.SetSwingType(settings.mSwingType);

		// Calculate rotation needed to go from constraint space to body1 local space
		Vec3 axisZ1 = settings.mAxisX1.Cross(settings.mAxisY1);
		Mat44 cToB1 = new(new Vec4(settings.mAxisX1, 0), new Vec4(settings.mAxisY1, 0), new Vec4(axisZ1, 0), new Vec4(0, 0, 0, 1));
		_constraintToBody1 = cToB1.GetQuaternion();

		// Calculate rotation needed to go from constraint space to body2 local space
		Vec3 axisZ2 = settings.mAxisX2.Cross(settings.mAxisY2);
		Mat44 cToB2 = new(new Vec4(settings.mAxisX2, 0), new Vec4(settings.mAxisY2, 0), new Vec4(axisZ2, 0), new Vec4(0, 0, 0, 1));
		_constraintToBody2 = cToB2.GetQuaternion();

		if (settings.mSpace == EConstraintSpace.WorldSpace)
		{
			// If all properties were specified in world space, take them to local space now
			_localSpacePosition1 = (Vec3)(body1.GetInverseCenterOfMassTransform() * settings.mPosition1);
			_constraintToBody1 = body1.GetRotation().Conjugated() * _constraintToBody1;

			_localSpacePosition2 = (Vec3)(body2.GetInverseCenterOfMassTransform() * settings.mPosition2);
			_constraintToBody2 = body2.GetRotation().Conjugated() * _constraintToBody2;
		}
		else
		{
			_localSpacePosition1 = (Vec3)(settings.mPosition1);
			_localSpacePosition2 = (Vec3)(settings.mPosition2);
		}

		// Copy translation and rotation limits
		settings.mLimitMin.AsSpan().CopyTo(_limitMin);
		settings.mLimitMax.AsSpan().CopyTo(_limitMax);
		settings.mLimitsSpringSettings.AsSpan().CopyTo(_limitsSpringSettings);
		UpdateTranslationLimits();
		UpdateRotationLimits();
		UpdateFixedFreeAxis();
		CacheHasSpringLimits();

		// Store friction settings
		settings.mMaxFriction.AsSpan().CopyTo(_maxFriction);

		// Store motor settings
		for (int i = 0; i < (int)SixDOFConstraintSettings.EAxis.Num; ++i)
			_motorSettings[i] = settings.mMotorSettings[i];

		// Cache if motors are active (motors are off initially, but we may have friction)
		CacheTranslationMotorActive();
		CacheRotationMotorActive();
	}

	/// <summary>
	/// Generic interface of a constraint
	/// </summary>
	public override EConstraintSubType GetSubType() => EConstraintSubType.SixDOF;

	public override void NotifyShapeChanged(in BodyID bodyID, Vec3Arg deltaCOM)
	{
		if (mBody1.GetID() == bodyID)
			_localSpacePosition1 -= deltaCOM;
		else if (mBody2.GetID() == bodyID)
			_localSpacePosition2 -= deltaCOM;
	}

	public override void SetupVelocityConstraint(float deltaTime)
	{
		// Get body rotations
		Quat rotation1 = mBody1.GetRotation();
		Quat rotation2 = mBody2.GetRotation();

		// Quaternion that rotates from body1's constraint space to world space
		Quat constraintBody1ToWorld = rotation1 * _constraintToBody1;

		// Store world space axis of constraint space
		Mat44 translationAxisMat = Mat44.sRotation(constraintBody1ToWorld);
		for (int i = 0; i < 3; ++i)
			_translationAxis[i] = translationAxisMat.GetColumn3((uint)i);

		if (IsTranslationFullyConstrained())
		{
			// All translation locked: Setup point constraint
			_pointConstraintPart.CalculateConstraintProperties(mBody1, Mat44.sRotation(rotation1), _localSpacePosition1, mBody2, Mat44.sRotation(rotation2), _localSpacePosition2);
		}
		else if (IsTranslationConstrained() || _translationMotorActive)
		{
			// Update world space positions (the bodies may have moved)
			Vec3 r1PlusU, r2, u;
			GetPositionConstraintProperties(out r1PlusU, out r2, out u);

			// Setup axis constraint parts
			for (int i = 0; i < 3; ++i)
			{
				SixDOFConstraintSettings.EAxis axis = (SixDOFConstraintSettings.EAxis)(SixDOFConstraintSettings.EAxis.TranslationX + i);

				Vec3 translationAxis = _translationAxis[i];

				// Calculate displacement along this axis
				float d = translationAxis.Dot(u);
				_displacement[i] = d; // Store for SolveVelocityConstraint

				// Setup limit constraint
				bool constraintActive = false;
				float constraintValue = 0.0f;
				if (IsFixedAxis(axis))
				{
					// When constraint is fixed it is always active
					constraintValue = d - _limitMin[i];
					constraintActive = true;
				}
				else if (!IsFreeAxis(axis))
				{
					// When constraint is limited, it is only active when outside of the allowed range
					if (d <= _limitMin[i])
					{
						constraintValue = d - _limitMin[i];
						constraintActive = true;
					}
					else if (d >= _limitMax[i])
					{
						constraintValue = d - _limitMax[i];
						constraintActive = true;
					}
				}

				if (constraintActive)
					_translationConstraintPart[i].CalculateConstraintPropertiesWithSettingsForLimit(deltaTime, mBody1, r1PlusU, mBody2, r2, translationAxis, 0.0f, constraintValue, _limitsSpringSettings[i]);
				else
					_translationConstraintPart[i].Deactivate();

				// Setup motor constraint
				switch (_motorState[i])
				{
				case EMotorState.Off:
					if (HasFriction(axis))
						_motorTranslationConstraintPart[i].CalculateConstraintProperties(mBody1, r1PlusU, mBody2, r2, translationAxis);
					else
						_motorTranslationConstraintPart[i].Deactivate();
					break;

				case EMotorState.Velocity:
					_motorTranslationConstraintPart[i].CalculateConstraintProperties(mBody1, r1PlusU, mBody2, r2, translationAxis, -_targetVelocity[(uint)i]);
					break;

				case EMotorState.Position:
					{
						SpringSettings springSettings = _motorSettings[i].mSpringSettings;
						if (springSettings.HasStiffness())
							_motorTranslationConstraintPart[i].CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, mBody1, r1PlusU, mBody2, r2, translationAxis, 0.0f, translationAxis.Dot(u) - _targetPosition[(uint)i], springSettings);
						else
							_motorTranslationConstraintPart[i].Deactivate();
						break;
					}

				case EMotorState.PositionAndVelocity:
					{
						SpringSettings springSettings = _motorSettings[i].mSpringSettings;
						if (springSettings.HasStiffnessOrDamping())
							_motorTranslationConstraintPart[i].CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, mBody1, r1PlusU, mBody2, r2, translationAxis, -_targetVelocity[(uint)i], translationAxis.Dot(u) - _targetPosition[(uint)i], springSettings);
						else
							_motorTranslationConstraintPart[i].Deactivate();
						break;
					}
				}
			}
		}

		// Setup rotation constraints
		if (IsRotationFullyConstrained())
		{
			// All rotation locked: Setup rotation constraint
			_rotationConstraintPart.CalculateConstraintProperties(mBody1, Mat44.sRotation(rotation1), mBody2, Mat44.sRotation(rotation2));
		}
		else if (IsRotationConstrained() || _rotationMotorActive)
		{
			// GetRotationInConstraintSpace without redoing the calculation of constraint_body1_to_world
			Quat constraintBody2ToWorld = rotation2 * _constraintToBody2;
			Quat q = constraintBody1ToWorld.Conjugated() * constraintBody2ToWorld;

			// Use swing twist constraint part
			if (IsRotationConstrained())
				_swingTwistConstraintPart.CalculateConstraintProperties(mBody1, mBody2, q, constraintBody1ToWorld);
			else
				_swingTwistConstraintPart.Deactivate();

			if (_rotationMotorActive)
			{
				// Calculate rotation motor axis
				Mat44 wsAxis = Mat44.sRotation(constraintBody2ToWorld);
				for (int i = 0; i < 3; ++i)
					_rotationAxis[i] = wsAxis.GetColumn3((uint)i);

				// Get target orientation along the shortest path from q
				Quat targetOrientation = q.Dot(_targetOrientation) > 0.0f? _targetOrientation : -_targetOrientation;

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
				Quat diff = q.Conjugated() * targetOrientation;

				// Project diff so that only rotation around axis that have a position motor are remaining
				Quat projectedDiff = _rotationPositionMotorActive switch
				{
					// Keep only rotation around X
					0b001 => diff.GetTwist(Vec3.sAxisX()),

					// Keep only rotation around Y
					0b010 => diff.GetTwist(Vec3.sAxisY()),

					// Keep only rotation around Z
					0b100 => diff.GetTwist(Vec3.sAxisZ()),

					// Remove rotation around Z
					// q = swing_xy * twist_z <=> swing_xy = q * twist_z^*
					0b011 => diff * diff.GetTwist(Vec3.sAxisZ()).Conjugated(),

					// Remove rotation around Y
					// q = swing_xz * twist_y <=> swing_xz = q * twist_y^*
					0b101 => diff * diff.GetTwist(Vec3.sAxisY()).Conjugated(),

					// Remove rotation around X
					// q = swing_yz * twist_x <=> swing_yz = q * twist_x^*
					0b110 => diff * diff.GetTwist(Vec3.sAxisX()).Conjugated(),

					// 0b111 and all motors off (handled here but the results are unused): keep entire rotation
					_ => diff,
				};

				// Approximate error angles
				// The imaginary part of a quaternion is rotation_axis * sin(angle / 2)
				// If angle is small, sin(x) = x so angle[i] ~ 2.0f * rotation_axis[i]
				// We'll be making small time steps, so if the angle is not small at least the sign will be correct and we'll move in the right direction
				Vec3 rotationError = -2.0f * projectedDiff.GetXYZ();

				// Setup motors
				for (int i = 0; i < 3; ++i)
				{
					SixDOFConstraintSettings.EAxis axis = (SixDOFConstraintSettings.EAxis)(SixDOFConstraintSettings.EAxis.RotationX + i);

					Vec3 rotationAxis = _rotationAxis[i];

					switch (_motorState[(int)axis])
					{
					case EMotorState.Off:
						if (HasFriction(axis))
							_motorRotationConstraintPart[i].CalculateConstraintProperties(mBody1, mBody2, rotationAxis);
						else
							_motorRotationConstraintPart[i].Deactivate();
						break;

					case EMotorState.Velocity:
						_motorRotationConstraintPart[i].CalculateConstraintProperties(mBody1, mBody2, rotationAxis, -_targetAngularVelocity[(uint)i]);
						break;

					case EMotorState.Position:
						{
							SpringSettings springSettings = _motorSettings[(int)axis].mSpringSettings;
							if (springSettings.HasStiffness())
								_motorRotationConstraintPart[i].CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, mBody1, mBody2, rotationAxis, 0.0f, rotationError[(uint)i], springSettings);
							else
								_motorRotationConstraintPart[i].Deactivate();
							break;
						}

					case EMotorState.PositionAndVelocity:
						{
							SpringSettings springSettings = _motorSettings[(int)axis].mSpringSettings;
							if (springSettings.HasStiffnessOrDamping())
								_motorRotationConstraintPart[i].CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, mBody1, mBody2, rotationAxis, -_targetAngularVelocity[(uint)i], rotationError[(uint)i], springSettings);
							else
								_motorRotationConstraintPart[i].Deactivate();
							break;
						}
					}
				}
			}
		}
	}

	public override void ResetWarmStart()
	{
		foreach (ref AxisConstraintPart c in _motorTranslationConstraintPart.AsSpan())
			c.Deactivate();
		foreach (ref AngleConstraintPart c in _motorRotationConstraintPart.AsSpan())
			c.Deactivate();
		_rotationConstraintPart.Deactivate();
		_swingTwistConstraintPart.Deactivate();
		_pointConstraintPart.Deactivate();
		foreach (ref AxisConstraintPart c in _translationConstraintPart.AsSpan())
			c.Deactivate();
	}

	public override void WarmStartVelocityConstraint(float warmStartImpulseRatio)
	{
		// Warm start translation motors
		if (_translationMotorActive)
			for (int i = 0; i < 3; ++i)
				if (_motorTranslationConstraintPart[i].IsActive())
					_motorTranslationConstraintPart[i].WarmStart(mBody1, mBody2, _translationAxis[i], warmStartImpulseRatio);

		// Warm start rotation motors
		if (_rotationMotorActive)
			foreach (ref AngleConstraintPart c in _motorRotationConstraintPart.AsSpan())
				if (c.IsActive())
					c.WarmStart(mBody1, mBody2, warmStartImpulseRatio);

		// Warm start rotation constraints
		if (IsRotationFullyConstrained())
			_rotationConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);
		else if (IsRotationConstrained())
			_swingTwistConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);

		// Warm start translation constraints
		if (IsTranslationFullyConstrained())
			_pointConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);
		else if (IsTranslationConstrained())
			for (int i = 0; i < 3; ++i)
				if (_translationConstraintPart[i].IsActive())
					_translationConstraintPart[i].WarmStart(mBody1, mBody2, _translationAxis[i], warmStartImpulseRatio);
	}

	public override bool SolveVelocityConstraint(float deltaTime)
	{
		bool impulse = false;

		// Solve translation motor
		if (_translationMotorActive)
			for (int i = 0; i < 3; ++i)
				if (_motorTranslationConstraintPart[i].IsActive())
					switch (_motorState[i])
					{
					case EMotorState.Off:
					{
						// Apply friction only
						float maxLambda = _maxFriction[i] * deltaTime;
						impulse |= _motorTranslationConstraintPart[i].SolveVelocityConstraint(mBody1, mBody2, _translationAxis[i], -maxLambda, maxLambda);
						break;
					}

					case EMotorState.Velocity:
					case EMotorState.Position:
					case EMotorState.PositionAndVelocity:
						// Drive motor
						impulse |= _motorTranslationConstraintPart[i].SolveVelocityConstraint(mBody1, mBody2, _translationAxis[i], deltaTime * _motorSettings[i].mMinForceLimit, deltaTime * _motorSettings[i].mMaxForceLimit);
						break;
					}

		// Solve rotation motor
		if (_rotationMotorActive)
			for (int i = 0; i < 3; ++i)
			{
				SixDOFConstraintSettings.EAxis axis = (SixDOFConstraintSettings.EAxis)(SixDOFConstraintSettings.EAxis.RotationX + i);
				if (_motorRotationConstraintPart[i].IsActive())
					switch (_motorState[(int)axis])
					{
					case EMotorState.Off:
					{
						// Apply friction only
						float maxLambda = _maxFriction[(int)axis] * deltaTime;
						impulse |= _motorRotationConstraintPart[i].SolveVelocityConstraint(mBody1, mBody2, _rotationAxis[i], -maxLambda, maxLambda);
						break;
					}

					case EMotorState.Velocity:
					case EMotorState.Position:
					case EMotorState.PositionAndVelocity:
						// Drive motor
						impulse |= _motorRotationConstraintPart[i].SolveVelocityConstraint(mBody1, mBody2, _rotationAxis[i], deltaTime * _motorSettings[(int)axis].mMinTorqueLimit, deltaTime * _motorSettings[(int)axis].mMaxTorqueLimit);
						break;
					}
			}

		// Solve rotation constraint
		if (IsRotationFullyConstrained())
			impulse |= _rotationConstraintPart.SolveVelocityConstraint(mBody1, mBody2);
		else if (IsRotationConstrained())
			impulse |= _swingTwistConstraintPart.SolveVelocityConstraint(mBody1, mBody2);

		// Solve position constraint
		if (IsTranslationFullyConstrained())
			impulse |= _pointConstraintPart.SolveVelocityConstraint(mBody1, mBody2);
		else if (IsTranslationConstrained())
			for (int i = 0; i < 3; ++i)
				if (_translationConstraintPart[i].IsActive())
				{
					// If the axis is not fixed it must be limited (or else the constraint would not be active)
					// Calculate the min and max constraint force based on on which side we're limited
					float limitMin = -FLT_MAX, limitMax = FLT_MAX;
					if (!IsFixedAxis((SixDOFConstraintSettings.EAxis)(SixDOFConstraintSettings.EAxis.TranslationX + i)))
					{
						JPH.Assert(!IsFreeAxis((SixDOFConstraintSettings.EAxis)(SixDOFConstraintSettings.EAxis.TranslationX + i)));
						if (_displacement[i] <= _limitMin[i])
							limitMin = 0;
						else if (_displacement[i] >= _limitMax[i])
							limitMax = 0;
					}

					impulse |= _translationConstraintPart[i].SolveVelocityConstraint(mBody1, mBody2, _translationAxis[i], limitMin, limitMax);
				}

		return impulse;
	}

	public override bool SolvePositionConstraint(float deltaTime, float baumgarte)
	{
		bool impulse = false;

		if (IsRotationFullyConstrained())
		{
			// Rotation locked: Solve rotation constraint

			// Inverse of initial rotation from body 1 to body 2 in body 1 space
			// Definition of initial orientation r0: q2 = q1 r0
			// Initial rotation (see: GetRotationInConstraintSpace): q2 = q1 c1 c2^-1
			// So: r0^-1 = (c1 c2^-1)^-1 = c2 * c1^-1
			Quat constraintToBody1 = _constraintToBody1 * Quat.sEulerAngles(GetRotationLimitsMin());
			Quat invInitialOrientation = _constraintToBody2 * constraintToBody1.Conjugated();

			// Solve rotation violations
			_rotationConstraintPart.CalculateConstraintProperties(mBody1, Mat44.sRotation(mBody1.GetRotation()), mBody2, Mat44.sRotation(mBody2.GetRotation()));
			impulse |= _rotationConstraintPart.SolvePositionConstraint(mBody1, mBody2, invInitialOrientation, baumgarte);
		}
		else if (IsRotationConstrained())
		{
			// Rotation partially constraint

			// Solve rotation violations
			Quat q = GetRotationInConstraintSpace();
			impulse |= _swingTwistConstraintPart.SolvePositionConstraint(mBody1, mBody2, q, _constraintToBody1, _constraintToBody2, baumgarte);
		}

		// Solve position violations
		if (IsTranslationFullyConstrained())
		{
			// Translation locked: Solve point constraint
			Vec3 localSpacePosition1 = _localSpacePosition1 + _constraintToBody1 * GetTranslationLimitsMin();
			_pointConstraintPart.CalculateConstraintProperties(mBody1, Mat44.sRotation(mBody1.GetRotation()), localSpacePosition1, mBody2, Mat44.sRotation(mBody2.GetRotation()), _localSpacePosition2);
			impulse |= _pointConstraintPart.SolvePositionConstraint(mBody1, mBody2, baumgarte);
		}
		else if (IsTranslationConstrained())
		{
			// Translation partially locked: Solve per axis
			for (int i = 0; i < 3; ++i)
				if (_limitsSpringSettings[i].mFrequency <= 0.0f) // If not soft limit
				{
					// Update world space positions (the bodies may have moved)
					Vec3 r1PlusU, r2, u;
					GetPositionConstraintProperties(out r1PlusU, out r2, out u);

					// Quaternion that rotates from body1's constraint space to world space
					Quat constraintBody1ToWorld = mBody1.GetRotation() * _constraintToBody1;

					// Calculate axis
					Vec3 translationAxis;
					switch (i)
					{
					case 0:							translationAxis = constraintBody1ToWorld.RotateAxisX(); break;
					case 1:							translationAxis = constraintBody1ToWorld.RotateAxisY(); break;
					default:	JPH.Assert(i == 2); translationAxis = constraintBody1ToWorld.RotateAxisZ(); break;
					}

					// Determine position error
					float error = 0.0f;
					SixDOFConstraintSettings.EAxis axis = (SixDOFConstraintSettings.EAxis)(SixDOFConstraintSettings.EAxis.TranslationX + i);
					if (IsFixedAxis(axis))
						error = u.Dot(translationAxis) - _limitMin[(int)axis];
					else if (!IsFreeAxis(axis))
					{
						float displacement = u.Dot(translationAxis);
						if (displacement <= _limitMin[(int)axis])
							error = displacement - _limitMin[(int)axis];
						else if (displacement >= _limitMax[(int)axis])
							error = displacement - _limitMax[(int)axis];
					}

					if (error != 0.0f)
					{
						// Setup axis constraint part and solve it
						_translationConstraintPart[i].CalculateConstraintProperties(mBody1, r1PlusU, mBody2, r2, translationAxis);
						impulse |= _translationConstraintPart[i].SolvePositionConstraint(mBody1, mBody2, translationAxis, error, baumgarte);
					}
				}
		}

		return impulse;
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer renderer)
	{
		// Get constraint properties in world space
		RVec3 position1 = mBody1.GetCenterOfMassTransform() * _localSpacePosition1;
		Quat rotation1 = mBody1.GetRotation() * _constraintToBody1;
		Quat rotation2 = mBody2.GetRotation() * _constraintToBody2;

		// Draw constraint orientation
		renderer.DrawCoordinateSystem(RMat44.sRotationTranslation(rotation1, position1), _drawConstraintSize);

		if ((IsRotationConstrained() || _rotationPositionMotorActive != 0) && !IsRotationFullyConstrained())
		{
			// Draw current swing and twist
			Quat q = GetRotationInConstraintSpace();
			Quat qSwing, qTwist;
			q.GetSwingTwist(out qSwing, out qTwist);
			renderer.DrawLine(position1, position1 + _drawConstraintSize * (rotation1 * qTwist).RotateAxisY(), Color.sWhite);
			renderer.DrawLine(position1, position1 + _drawConstraintSize * (rotation1 * qSwing).RotateAxisX(), Color.sWhite);
		}

		// Draw target rotation
		Quat mSwing, mTwist;
		_targetOrientation.GetSwingTwist(out mSwing, out mTwist);
		if (IsPositionMotor(_motorState[(int)SixDOFConstraintSettings.EAxis.RotationX]))
			renderer.DrawLine(position1, position1 + _drawConstraintSize * (rotation1 * mTwist).RotateAxisY(), Color.sYellow);
		if (IsPositionMotor(_motorState[(int)SixDOFConstraintSettings.EAxis.RotationY]) || IsPositionMotor(_motorState[(int)SixDOFConstraintSettings.EAxis.RotationZ]))
			renderer.DrawLine(position1, position1 + _drawConstraintSize * (rotation1 * mSwing).RotateAxisX(), Color.sYellow);

		// Draw target angular velocity
		Vec3 targetAngularVelocity = Vec3.sZero();
		for (int i = 0; i < 3; ++i)
			if (IsVelocityMotor(_motorState[(int)SixDOFConstraintSettings.EAxis.RotationX + i]))
				targetAngularVelocity.SetComponent((uint)i, _targetAngularVelocity[(uint)i]);
		if (targetAngularVelocity != Vec3.sZero())
			renderer.DrawArrow(position1, position1 + rotation2 * targetAngularVelocity, Color.sRed, 0.1f);
	}

	public override void DrawConstraintLimits(DebugRenderer renderer)
	{
		// Get matrix that transforms from constraint space to world space
		RMat44 constraintBody1ToWorld = RMat44.sRotationTranslation(mBody1.GetRotation() * _constraintToBody1, mBody1.GetCenterOfMassTransform() * _localSpacePosition1);

		// Draw limits
		if (_swingTwistConstraintPart.GetSwingType() == ESwingType.Pyramid)
			renderer.DrawSwingPyramidLimits(constraintBody1ToWorld, _limitMin[(int)SixDOFConstraintSettings.EAxis.RotationY], _limitMax[(int)SixDOFConstraintSettings.EAxis.RotationY], _limitMin[(int)SixDOFConstraintSettings.EAxis.RotationZ], _limitMax[(int)SixDOFConstraintSettings.EAxis.RotationZ], _drawConstraintSize, Color.sGreen, DebugRenderer.ECastShadow.Off);
		else
			renderer.DrawSwingConeLimits(constraintBody1ToWorld, _limitMax[(int)SixDOFConstraintSettings.EAxis.RotationY], _limitMax[(int)SixDOFConstraintSettings.EAxis.RotationZ], _drawConstraintSize, Color.sGreen, DebugRenderer.ECastShadow.Off);
		renderer.DrawPie(constraintBody1ToWorld.GetTranslation(), _drawConstraintSize, constraintBody1ToWorld.GetAxisX(), constraintBody1ToWorld.GetAxisY(), _limitMin[(int)SixDOFConstraintSettings.EAxis.RotationX], _limitMax[(int)SixDOFConstraintSettings.EAxis.RotationX], Color.sPurple, DebugRenderer.ECastShadow.Off);
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		foreach (AxisConstraintPart c in _translationConstraintPart)
			c.SaveState(stream);
		_pointConstraintPart.SaveState(stream);
		_swingTwistConstraintPart.SaveState(stream);
		_rotationConstraintPart.SaveState(stream);
		foreach (AxisConstraintPart c in _motorTranslationConstraintPart)
			c.SaveState(stream);
		foreach (AngleConstraintPart c in _motorRotationConstraintPart)
			c.SaveState(stream);

		stream.WriteBytes(MemoryMarshal.AsBytes(_motorState.AsSpan()));
		stream.Write(_targetVelocity);
		stream.Write(_targetAngularVelocity);
		stream.Write(_targetPosition);
		stream.Write(_targetOrientation);
	}

	public override void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		foreach (ref AxisConstraintPart c in _translationConstraintPart.AsSpan())
			c.RestoreState(stream);
		_pointConstraintPart.RestoreState(stream);
		_swingTwistConstraintPart.RestoreState(stream);
		_rotationConstraintPart.RestoreState(stream);
		foreach (ref AxisConstraintPart c in _motorTranslationConstraintPart.AsSpan())
			c.RestoreState(stream);
		foreach (ref AngleConstraintPart c in _motorRotationConstraintPart.AsSpan())
			c.RestoreState(stream);

		stream.ReadBytes(MemoryMarshal.AsBytes(_motorState.AsSpan()));
		stream.Read(ref _targetVelocity);
		stream.Read(ref _targetAngularVelocity);
		stream.Read(ref _targetPosition);
		stream.Read(ref _targetOrientation);

		CacheTranslationMotorActive();
		CacheRotationMotorActive();
		CacheRotationPositionMotorActive();
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		SixDOFConstraintSettings settings = new();
		ToConstraintSettings(settings);
		settings.mSpace = EConstraintSpace.LocalToBodyCOM;
		settings.mPosition1 = (RVec3)(_localSpacePosition1);
		settings.mAxisX1 = _constraintToBody1.RotateAxisX();
		settings.mAxisY1 = _constraintToBody1.RotateAxisY();
		settings.mPosition2 = (RVec3)(_localSpacePosition2);
		settings.mAxisX2 = _constraintToBody2.RotateAxisX();
		settings.mAxisY2 = _constraintToBody2.RotateAxisY();
		settings.mSwingType = _swingTwistConstraintPart.GetSwingType();
		_limitMin.AsSpan().CopyTo(settings.mLimitMin);
		_limitMax.AsSpan().CopyTo(settings.mLimitMax);
		_maxFriction.AsSpan().CopyTo(settings.mMaxFriction);
		for (int i = 0; i < (int)SixDOFConstraintSettings.EAxis.Num; ++i)
			settings.mMotorSettings[i] = _motorSettings[i];
		return settings;
	}

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix() => Mat44.sRotationTranslation(_constraintToBody1, _localSpacePosition1);
	public override Mat44 GetConstraintToBody2Matrix() => Mat44.sRotationTranslation(_constraintToBody2, _localSpacePosition2);

	/// <summary>
	/// Update the translation limits for this constraint
	/// </summary>
	public void SetTranslationLimits(Vec3Arg limitMin, Vec3Arg limitMax)
	{
		_limitMin[(int)SixDOFConstraintSettings.EAxis.TranslationX] = limitMin.GetX();
		_limitMin[(int)SixDOFConstraintSettings.EAxis.TranslationY] = limitMin.GetY();
		_limitMin[(int)SixDOFConstraintSettings.EAxis.TranslationZ] = limitMin.GetZ();
		_limitMax[(int)SixDOFConstraintSettings.EAxis.TranslationX] = limitMax.GetX();
		_limitMax[(int)SixDOFConstraintSettings.EAxis.TranslationY] = limitMax.GetY();
		_limitMax[(int)SixDOFConstraintSettings.EAxis.TranslationZ] = limitMax.GetZ();

		UpdateTranslationLimits();
		UpdateFixedFreeAxis();
	}

	/// <summary>
	/// Update the rotational limits for this constraint
	/// </summary>
	public void SetRotationLimits(Vec3Arg limitMin, Vec3Arg limitMax)
	{
		_limitMin[(int)SixDOFConstraintSettings.EAxis.RotationX] = limitMin.GetX();
		_limitMin[(int)SixDOFConstraintSettings.EAxis.RotationY] = limitMin.GetY();
		_limitMin[(int)SixDOFConstraintSettings.EAxis.RotationZ] = limitMin.GetZ();
		_limitMax[(int)SixDOFConstraintSettings.EAxis.RotationX] = limitMax.GetX();
		_limitMax[(int)SixDOFConstraintSettings.EAxis.RotationY] = limitMax.GetY();
		_limitMax[(int)SixDOFConstraintSettings.EAxis.RotationZ] = limitMax.GetZ();

		UpdateRotationLimits();
		UpdateFixedFreeAxis();
	}

	/// <summary>
	/// Get constraint Limits
	/// </summary>
	public float GetLimitsMin(SixDOFConstraintSettings.EAxis axis) => _limitMin[(int)axis];
	public float GetLimitsMax(SixDOFConstraintSettings.EAxis axis) => _limitMax[(int)axis];
	public Vec3 GetTranslationLimitsMin() => Vec3.sLoadFloat3Unsafe(Unsafe.As<float, Float3>(ref _limitMin[(int)SixDOFConstraintSettings.EAxis.TranslationX]));
	public Vec3 GetTranslationLimitsMax() => Vec3.sLoadFloat3Unsafe(Unsafe.As<float, Float3>(ref _limitMax[(int)SixDOFConstraintSettings.EAxis.TranslationX]));
	public Vec3 GetRotationLimitsMin() => Vec3.sLoadFloat3Unsafe(Unsafe.As<float, Float3>(ref _limitMin[(int)SixDOFConstraintSettings.EAxis.RotationX]));
	public Vec3 GetRotationLimitsMax() => Vec3.sLoadFloat3Unsafe(Unsafe.As<float, Float3>(ref _limitMax[(int)SixDOFConstraintSettings.EAxis.RotationX]));

	/// <summary>
	/// Check which axis are fixed/free
	/// </summary>
	public bool IsFixedAxis(SixDOFConstraintSettings.EAxis axis) => (_fixedAxis & (1 << (int)axis)) != 0;
	public bool IsFreeAxis(SixDOFConstraintSettings.EAxis axis) => (_freeAxis & (1 << (int)axis)) != 0;

	/// <summary>
	/// Update the limits spring settings
	/// </summary>
	public ref readonly SpringSettings GetLimitsSpringSettings(SixDOFConstraintSettings.EAxis axis) { JPH.Assert(axis < SixDOFConstraintSettings.EAxis.NumTranslation); return ref _limitsSpringSettings[(int)axis]; }
	public void SetLimitsSpringSettings(SixDOFConstraintSettings.EAxis axis, in SpringSettings limitsSpringSettings) { JPH.Assert(axis < SixDOFConstraintSettings.EAxis.NumTranslation); _limitsSpringSettings[(int)axis] = limitsSpringSettings; CacheHasSpringLimits(); }

	/// <summary>
	/// Set the max friction for each axis
	/// </summary>
	public void SetMaxFriction(SixDOFConstraintSettings.EAxis axis, float friction)
	{
		_maxFriction[(int)axis] = friction;

		if (axis >= SixDOFConstraintSettings.EAxis.TranslationX && axis <= SixDOFConstraintSettings.EAxis.TranslationZ)
			CacheTranslationMotorActive();
		else
			CacheRotationMotorActive();
	}
	public float GetMaxFriction(SixDOFConstraintSettings.EAxis axis) => _maxFriction[(int)axis];

	/// <summary>
	/// Get rotation of constraint in constraint space
	/// </summary>
	public Quat GetRotationInConstraintSpace() =>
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
		(mBody1.GetRotation() * _constraintToBody1).Conjugated() * mBody2.GetRotation() * _constraintToBody2;

	/// <summary>
	/// Motor settings
	/// </summary>
	public ref MotorSettings GetMotorSettings(SixDOFConstraintSettings.EAxis axis) => ref _motorSettings[(int)axis];
	// public const MotorSettings & GetMotorSettings(EAxis inAxis) const { return mMotorSettings[inAxis]; }

	/// <summary>
	/// Motor controls.
	/// Translation motors work in constraint space of body 1.
	/// Rotation motors work in constraint space of body 2 (!).
	/// </summary>
	public void SetMotorState(SixDOFConstraintSettings.EAxis axis, EMotorState state)
	{
		JPH.Assert(state == EMotorState.Off || _motorSettings[(int)axis].IsValid());

		if (_motorState[(int)axis] != state)
		{
			_motorState[(int)axis] = state;

			// Ensure that warm starting next frame doesn't apply any impulses (motor parts are repurposed for different modes)
			if (axis >= SixDOFConstraintSettings.EAxis.TranslationX && axis <= SixDOFConstraintSettings.EAxis.TranslationZ)
			{
				_motorTranslationConstraintPart[(int)axis - (int)SixDOFConstraintSettings.EAxis.TranslationX].Deactivate();

				CacheTranslationMotorActive();
			}
			else
			{
				JPH.Assert(axis >= SixDOFConstraintSettings.EAxis.RotationX && axis <= SixDOFConstraintSettings.EAxis.RotationZ);

				_motorRotationConstraintPart[(int)axis - (int)SixDOFConstraintSettings.EAxis.RotationX].Deactivate();

				CacheRotationMotorActive();
				CacheRotationPositionMotorActive();
			}
		}
	}
	public EMotorState GetMotorState(SixDOFConstraintSettings.EAxis axis) => _motorState[(int)axis];

	/// <summary>
	/// Set the target velocity in body 1 constraint space
	/// </summary>
	public Vec3 GetTargetVelocityCS() => _targetVelocity;
	public void SetTargetVelocityCS(Vec3Arg velocity) => _targetVelocity = velocity;

	/// <summary>
	/// Set the target angular velocity in body 2 constraint space (!)
	/// </summary>
	public void SetTargetAngularVelocityCS(Vec3Arg angularVelocity) => _targetAngularVelocity = angularVelocity;
	public Vec3 GetTargetAngularVelocityCS() => _targetAngularVelocity;

	/// <summary>
	/// Set the target position in body 1 constraint space
	/// </summary>
	public Vec3 GetTargetPositionCS() => _targetPosition;
	public void SetTargetPositionCS(Vec3Arg position) => _targetPosition = position;

	/// <summary>
	/// Set the target orientation in body 1 constraint space
	/// </summary>
	public void SetTargetOrientationCS(QuatArg orientation)
	{
		Quat qSwing, qTwist;
		orientation.GetSwingTwist(out qSwing, out qTwist);

		uint clampedAxis;
		_swingTwistConstraintPart.ClampSwingTwist(ref qSwing, ref qTwist, out clampedAxis);

		if (clampedAxis != 0)
			_targetOrientation = qSwing * qTwist;
		else
			_targetOrientation = orientation;
	}
	public Quat GetTargetOrientationCS() => _targetOrientation;

	/// <summary>
	/// Set the target orientation in body space (R2 = R1 * inOrientation, where R1 and R2 are the world space rotations for body 1 and 2).
	/// Solve: R2 * ConstraintToBody2 = R1 * ConstraintToBody1 * q (see SwingTwistConstraint::GetSwingTwist) and R2 = R1 * inOrientation for q.
	/// </summary>
	public void SetTargetOrientationBS(QuatArg orientation) => SetTargetOrientationCS(_constraintToBody1.Conjugated() * orientation * _constraintToBody2);

	/// <summary>
	/// @name Get Lagrange multiplier from last physics update (the linear/angular impulse applied to satisfy the constraint)
	/// </summary>
	public Vec3 GetTotalLambdaPosition() => IsTranslationFullyConstrained() ? _pointConstraintPart.GetTotalLambda() : new Vec3(_translationConstraintPart[0].GetTotalLambda(), _translationConstraintPart[1].GetTotalLambda(), _translationConstraintPart[2].GetTotalLambda());
	public Vec3 GetTotalLambdaRotation() => IsRotationFullyConstrained() ? _rotationConstraintPart.GetTotalLambda() : new Vec3(_swingTwistConstraintPart.GetTotalTwistLambda(), _swingTwistConstraintPart.GetTotalSwingYLambda(), _swingTwistConstraintPart.GetTotalSwingZLambda());
	public Vec3 GetTotalLambdaMotorTranslation() => new Vec3(_motorTranslationConstraintPart[0].GetTotalLambda(), _motorTranslationConstraintPart[1].GetTotalLambda(), _motorTranslationConstraintPart[2].GetTotalLambda());
	public Vec3 GetTotalLambdaMotorRotation() => new Vec3(_motorRotationConstraintPart[0].GetTotalLambda(), _motorRotationConstraintPart[1].GetTotalLambda(), _motorRotationConstraintPart[2].GetTotalLambda());

	// Calculate properties needed for the position constraint
	private void GetPositionConstraintProperties(out Vec3 r1PlusU, out Vec3 r2, out Vec3 u)
	{
		RVec3 p1 = mBody1.GetCenterOfMassTransform() * _localSpacePosition1;
		RVec3 p2 = mBody2.GetCenterOfMassTransform() * _localSpacePosition2;
		r1PlusU = (Vec3)(p2 - mBody1.GetCenterOfMassPosition()); // r1 + u = (p1 - x1) + (p2 - p1) = p2 - x1
		r2 = (Vec3)(p2 - mBody2.GetCenterOfMassPosition());
		u = (Vec3)(p2 - p1);
	}

	// Sanitize the translation limits
	private void UpdateTranslationLimits()
	{
		// Set to zero if the limits are inversed
		for (int i = (int)SixDOFConstraintSettings.EAxis.TranslationX; i <= (int)SixDOFConstraintSettings.EAxis.TranslationZ; ++i)
			if (_limitMin[i] > _limitMax[i])
				_limitMin[i] = _limitMax[i] = 0.0f;
	}

	// Propagate the rotation limits to the constraint part
	private void UpdateRotationLimits()
	{
		if (_swingTwistConstraintPart.GetSwingType() == ESwingType.Cone)
		{
			// Cone swing upper limit needs to be positive
			_limitMax[(int)SixDOFConstraintSettings.EAxis.RotationY] = (0.0f < _limitMax[(int)SixDOFConstraintSettings.EAxis.RotationY] ? _limitMax[(int)SixDOFConstraintSettings.EAxis.RotationY] : 0.0f);
			_limitMax[(int)SixDOFConstraintSettings.EAxis.RotationZ] = (0.0f < _limitMax[(int)SixDOFConstraintSettings.EAxis.RotationZ] ? _limitMax[(int)SixDOFConstraintSettings.EAxis.RotationZ] : 0.0f);

			// Cone swing limits only support symmetric ranges
			_limitMin[(int)SixDOFConstraintSettings.EAxis.RotationY] = -_limitMax[(int)SixDOFConstraintSettings.EAxis.RotationY];
			_limitMin[(int)SixDOFConstraintSettings.EAxis.RotationZ] = -_limitMax[(int)SixDOFConstraintSettings.EAxis.RotationZ];
		}

		for (int i = (int)SixDOFConstraintSettings.EAxis.RotationX; i <= (int)SixDOFConstraintSettings.EAxis.RotationZ; ++i)
		{
			// Clamp to [-PI, PI] range
			_limitMin[i] = Clamp(_limitMin[i], -JPH_PI, JPH_PI);
			_limitMax[i] = Clamp(_limitMax[i], -JPH_PI, JPH_PI);

			// Set to zero if the limits are inversed
			if (_limitMin[i] > _limitMax[i])
				_limitMin[i] = _limitMax[i] = 0.0f;
		}

		// Pass limits on to constraint part
		_swingTwistConstraintPart.SetLimits(_limitMin[(int)SixDOFConstraintSettings.EAxis.RotationX], _limitMax[(int)SixDOFConstraintSettings.EAxis.RotationX], _limitMin[(int)SixDOFConstraintSettings.EAxis.RotationY], _limitMax[(int)SixDOFConstraintSettings.EAxis.RotationY], _limitMin[(int)SixDOFConstraintSettings.EAxis.RotationZ], _limitMax[(int)SixDOFConstraintSettings.EAxis.RotationZ]);
	}

	// Update the cached state of which axis are free and which ones are fixed
	private void UpdateFixedFreeAxis()
	{
		uint8 oldFreeAxis = _freeAxis;
		uint8 oldFixedAxis = _fixedAxis;

		// Cache which axis are fixed and which ones are free
		_freeAxis = 0;
		_fixedAxis = 0;
		for (int a = 0; a < (int)SixDOFConstraintSettings.EAxis.Num; ++a)
		{
			float limit = a >= (int)SixDOFConstraintSettings.EAxis.RotationX? JPH_PI : FLT_MAX;

			if (_limitMin[a] >= _limitMax[a])
				_fixedAxis |= (uint8)(1 << a);
			else if (_limitMin[a] <= -limit && _limitMax[a] >= limit)
				_freeAxis |= (uint8)(1 << a);
		}

		// On change we deactivate all constraints to reset warm starting
		if (oldFreeAxis != _freeAxis || oldFixedAxis != _fixedAxis)
		{
			foreach (ref AxisConstraintPart c in _translationConstraintPart.AsSpan())
				c.Deactivate();
			_pointConstraintPart.Deactivate();
			_swingTwistConstraintPart.Deactivate();
			_rotationConstraintPart.Deactivate();
			foreach (ref AxisConstraintPart c in _motorTranslationConstraintPart.AsSpan())
				c.Deactivate();
			foreach (ref AngleConstraintPart c in _motorRotationConstraintPart.AsSpan())
				c.Deactivate();
		}
	}

	// Cache the state of mTranslationMotorActive
	private void CacheTranslationMotorActive()
	{
		_translationMotorActive = _motorState[(int)SixDOFConstraintSettings.EAxis.TranslationX] != EMotorState.Off
			|| _motorState[(int)SixDOFConstraintSettings.EAxis.TranslationY] != EMotorState.Off
			|| _motorState[(int)SixDOFConstraintSettings.EAxis.TranslationZ] != EMotorState.Off
			|| HasFriction(SixDOFConstraintSettings.EAxis.TranslationX)
			|| HasFriction(SixDOFConstraintSettings.EAxis.TranslationY)
			|| HasFriction(SixDOFConstraintSettings.EAxis.TranslationZ);
	}

	// Cache the state of mRotationMotorActive
	private void CacheRotationMotorActive()
	{
		_rotationMotorActive = _motorState[(int)SixDOFConstraintSettings.EAxis.RotationX] != EMotorState.Off
			|| _motorState[(int)SixDOFConstraintSettings.EAxis.RotationY] != EMotorState.Off
			|| _motorState[(int)SixDOFConstraintSettings.EAxis.RotationZ] != EMotorState.Off
			|| HasFriction(SixDOFConstraintSettings.EAxis.RotationX)
			|| HasFriction(SixDOFConstraintSettings.EAxis.RotationY)
			|| HasFriction(SixDOFConstraintSettings.EAxis.RotationZ);
	}

	// Cache the state of mRotationPositionMotorActive
	private void CacheRotationPositionMotorActive()
	{
		_rotationPositionMotorActive = 0;
		for (int i = 0; i < 3; ++i)
			if (IsPositionMotor(_motorState[(int)SixDOFConstraintSettings.EAxis.RotationX + i]))
				_rotationPositionMotorActive |= (uint8)(1 << i);
	}

	/// <summary>
	/// Cache the state of mHasSpringLimits
	/// </summary>
	private void CacheHasSpringLimits()
	{
		_hasSpringLimits = _limitsSpringSettings[(int)SixDOFConstraintSettings.EAxis.TranslationX].mFrequency > 0.0f
			|| _limitsSpringSettings[(int)SixDOFConstraintSettings.EAxis.TranslationY].mFrequency > 0.0f
			|| _limitsSpringSettings[(int)SixDOFConstraintSettings.EAxis.TranslationZ].mFrequency > 0.0f;
	}

	// Constraint settings helper functions
	private bool IsTranslationConstrained() => (_freeAxis & 0b111) != 0b111;
	private bool IsTranslationFullyConstrained() => (_fixedAxis & 0b111) == 0b111 && !_hasSpringLimits;
	private bool IsRotationConstrained() => (_freeAxis & 0b111000) != 0b111000;
	private bool IsRotationFullyConstrained() => (_fixedAxis & 0b111000) == 0b111000;
	private bool HasFriction(SixDOFConstraintSettings.EAxis axis) => !IsFixedAxis(axis) && _maxFriction[(int)axis] > 0.0f;

	// CONFIGURATION PROPERTIES FOLLOW

	// Local space constraint positions
	private Vec3 _localSpacePosition1;
	private Vec3 _localSpacePosition2;

	// Transforms from constraint space to body space
	private Quat _constraintToBody1;
	private Quat _constraintToBody2;

	// Limits
	private uint8 _freeAxis = 0;												// Bitmask of free axis (bit 0 = TranslationX)
	private uint8 _fixedAxis = 0;												// Bitmask of fixed axis (bit 0 = TranslationX)
	private bool _translationMotorActive = false;							// If any of the translational frictions / motors are active
	private bool _rotationMotorActive = false;								// If any of the rotational frictions / motors are active
	private uint8 _rotationPositionMotorActive = 0;							// Bitmask of axis that have position motor active (bit 0 = RotationX)
	private bool _hasSpringLimits = false;									// If any of the limit springs have a non-zero frequency/stiffness
	private readonly float[] _limitMin = new float[(int)SixDOFConstraintSettings.EAxis.Num];
	private readonly float[] _limitMax = new float[(int)SixDOFConstraintSettings.EAxis.Num];
	private readonly SpringSettings[] _limitsSpringSettings = new SpringSettings[(int)SixDOFConstraintSettings.EAxis.NumTranslation];

	// Motor settings for each axis
	private readonly MotorSettings[] _motorSettings = Array.ConvertAll(new MotorSettings[(int)SixDOFConstraintSettings.EAxis.Num], _ => new MotorSettings());

	// Friction settings for each axis
	private readonly float[] _maxFriction = new float[(int)SixDOFConstraintSettings.EAxis.Num];

	// Motor controls
	private readonly EMotorState[] _motorState = new EMotorState[(int)SixDOFConstraintSettings.EAxis.Num] { EMotorState.Off, EMotorState.Off, EMotorState.Off, EMotorState.Off, EMotorState.Off, EMotorState.Off };
	private Vec3 _targetVelocity = Vec3.sZero();
	private Vec3 _targetAngularVelocity = Vec3.sZero();
	private Vec3 _targetPosition = Vec3.sZero();
	private Quat _targetOrientation = Quat.sIdentity();

	// RUN TIME PROPERTIES FOLLOW

	// Constraint space axis in world space
	private readonly Vec3[] _translationAxis = new Vec3[3];
	private readonly Vec3[] _rotationAxis = new Vec3[3];

	// Translation displacement (valid when translation axis has a range limit)
	private readonly float[] _displacement = new float[3];

	// Individual constraint parts for translation, or a combined point constraint part if all axis are fixed
	private readonly AxisConstraintPart[] _translationConstraintPart = new AxisConstraintPart[3];
	private PointConstraintPart _pointConstraintPart;

	// Individual constraint parts for rotation or a combined constraint part if rotation is fixed
	private SwingTwistConstraintPart _swingTwistConstraintPart;
	private RotationEulerConstraintPart _rotationConstraintPart;

	// Motor or friction constraints
	private readonly AxisConstraintPart[] _motorTranslationConstraintPart = new AxisConstraintPart[3];
	private readonly AngleConstraintPart[] _motorRotationConstraintPart = new AngleConstraintPart[3];
}
