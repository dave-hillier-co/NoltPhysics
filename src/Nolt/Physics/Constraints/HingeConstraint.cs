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
		_maxFrictionTorque = settings.mMaxFrictionTorque;
		_motorSettings = settings.mMotorSettings;

		// Store limits
		JPH.Assert(settings.mLimitsMin != settings.mLimitsMax || settings.mLimitsSpringSettings.mFrequency > 0.0f, "Better use a fixed constraint in this case");
		SetLimits(settings.mLimitsMin, settings.mLimitsMax);

		// Store inverse of initial rotation from body 1 to body 2 in body 1 space
		_invInitialOrientation = RotationEulerConstraintPart.sGetInvInitialOrientationXZ(settings.mNormalAxis1, settings.mHingeAxis1, settings.mNormalAxis2, settings.mHingeAxis2);

		if (settings.mSpace == EConstraintSpace.WorldSpace)
		{
			// If all properties were specified in world space, take them to local space now
			RMat44 invTransform1 = body1.GetInverseCenterOfMassTransform();
			_localSpacePosition1 = (Vec3)(invTransform1 * settings.mPoint1);
			_localSpaceHingeAxis1 = invTransform1.Multiply3x3(settings.mHingeAxis1).Normalized();
			_localSpaceNormalAxis1 = invTransform1.Multiply3x3(settings.mNormalAxis1).Normalized();

			RMat44 invTransform2 = body2.GetInverseCenterOfMassTransform();
			_localSpacePosition2 = (Vec3)(invTransform2 * settings.mPoint2);
			_localSpaceHingeAxis2 = invTransform2.Multiply3x3(settings.mHingeAxis2).Normalized();
			_localSpaceNormalAxis2 = invTransform2.Multiply3x3(settings.mNormalAxis2).Normalized();

			// Constraints were specified in world space, so we should have replaced c1 with q10^-1 c1 and c2 with q20^-1 c2
			// => r0^-1 = (q20^-1 c2) (q10^-1 c1)^1 = q20^-1 (c2 c1^-1) q10
			_invInitialOrientation = body2.GetRotation().Conjugated() * _invInitialOrientation * body1.GetRotation();
		}
		else
		{
			_localSpacePosition1 = (Vec3)settings.mPoint1;
			_localSpaceHingeAxis1 = settings.mHingeAxis1;
			_localSpaceNormalAxis1 = settings.mNormalAxis1;

			_localSpacePosition2 = (Vec3)settings.mPoint2;
			_localSpaceHingeAxis2 = settings.mHingeAxis2;
			_localSpaceNormalAxis2 = settings.mNormalAxis2;
		}

		// Store spring settings
		SetLimitsSpringSettings(settings.mLimitsSpringSettings);
	}

	// Generic interface of a constraint
	public override EConstraintSubType GetSubType() => EConstraintSubType.Hinge;

	public override void NotifyShapeChanged(in BodyID bodyID, Vec3Arg deltaCOM)
	{
		if (mBody1.GetID() == bodyID)
			_localSpacePosition1 -= deltaCOM;
		else if (mBody2.GetID() == bodyID)
			_localSpacePosition2 -= deltaCOM;
	}

	public override void SetupVelocityConstraint(float deltaTime)
	{
		// Cache constraint values that are valid until the bodies move
		Mat44 rotation1 = Mat44.sRotation(mBody1.GetRotation());
		Mat44 rotation2 = Mat44.sRotation(mBody2.GetRotation());
		_pointConstraintPart.CalculateConstraintProperties(mBody1, rotation1, _localSpacePosition1, mBody2, rotation2, _localSpacePosition2);
		_rotationConstraintPart.CalculateConstraintProperties(mBody1, rotation1, rotation1.Multiply3x3(_localSpaceHingeAxis1), mBody2, rotation2, rotation2.Multiply3x3(_localSpaceHingeAxis2));
		CalculateA1AndTheta();
		CalculateRotationLimitsConstraintProperties(deltaTime);
		CalculateMotorConstraintProperties(deltaTime);
	}

	public override void ResetWarmStart()
	{
		_motorConstraintPart.Deactivate();
		_pointConstraintPart.Deactivate();
		_rotationConstraintPart.Deactivate();
		_rotationLimitsConstraintPart.Deactivate();
	}

	public override void WarmStartVelocityConstraint(float warmStartImpulseRatio)
	{
		// Warm starting: Apply previous frame impulse
		_motorConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);
		_pointConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);
		_rotationConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);
		_rotationLimitsConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);
	}

	public override bool SolveVelocityConstraint(float deltaTime)
	{
		// Solve motor
		bool motor = false;
		if (_motorConstraintPart.IsActive())
		{
			switch (_motorState)
			{
			case EMotorState.Off:
				{
					float maxLambda = _maxFrictionTorque * deltaTime;
					motor = _motorConstraintPart.SolveVelocityConstraint(mBody1, mBody2, _a1, -maxLambda, maxLambda);
					break;
				}

			case EMotorState.Velocity:
			case EMotorState.Position:
			case EMotorState.PositionAndVelocity:
				motor = _motorConstraintPart.SolveVelocityConstraint(mBody1, mBody2, _a1, deltaTime * _motorSettings.mMinTorqueLimit, deltaTime * _motorSettings.mMaxTorqueLimit);
				break;
			}
		}

		// Solve point constraint
		bool pos = _pointConstraintPart.SolveVelocityConstraint(mBody1, mBody2);

		// Solve rotation constraint
		bool rot = _rotationConstraintPart.SolveVelocityConstraint(mBody1, mBody2);

		// Solve rotation limits
		bool limit = false;
		if (_rotationLimitsConstraintPart.IsActive())
		{
			float minLambda, maxLambda;
			if (_limitsMin == _limitsMax)
			{
				minLambda = -FLT_MAX;
				maxLambda = FLT_MAX;
			}
			else if (IsMinLimitClosest())
			{
				minLambda = 0.0f;
				maxLambda = FLT_MAX;
			}
			else
			{
				minLambda = -FLT_MAX;
				maxLambda = 0.0f;
			}
			limit = _rotationLimitsConstraintPart.SolveVelocityConstraint(mBody1, mBody2, _a1, minLambda, maxLambda);
		}

		return motor || pos || rot || limit;
	}

	public override bool SolvePositionConstraint(float deltaTime, float baumgarte)
	{
		// Motor operates on velocities only, don't call SolvePositionConstraint

		// Solve point constraint
		_pointConstraintPart.CalculateConstraintProperties(mBody1, Mat44.sRotation(mBody1.GetRotation()), _localSpacePosition1, mBody2, Mat44.sRotation(mBody2.GetRotation()), _localSpacePosition2);
		bool pos = _pointConstraintPart.SolvePositionConstraint(mBody1, mBody2, baumgarte);

		// Solve rotation constraint
		Mat44 rotation1 = Mat44.sRotation(mBody1.GetRotation()); // Note that previous call to GetRotation() is out of date since the rotation has changed
		Mat44 rotation2 = Mat44.sRotation(mBody2.GetRotation());
		_rotationConstraintPart.CalculateConstraintProperties(mBody1, rotation1, rotation1.Multiply3x3(_localSpaceHingeAxis1), mBody2, rotation2, rotation2.Multiply3x3(_localSpaceHingeAxis2));
		bool rot = _rotationConstraintPart.SolvePositionConstraint(mBody1, mBody2, baumgarte);

		// Solve rotation limits
		bool limit = false;
		if (_hasLimits && _limitsSpringSettings.mFrequency <= 0.0f)
		{
			CalculateA1AndTheta();
			CalculateRotationLimitsConstraintProperties(deltaTime);
			if (_rotationLimitsConstraintPart.IsActive())
				limit = _rotationLimitsConstraintPart.SolvePositionConstraint(mBody1, mBody2, GetSmallestAngleToLimit(), baumgarte);
		}

		return pos || rot || limit;
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer renderer)
	{
		RMat44 transform1 = mBody1.GetCenterOfMassTransform();
		RMat44 transform2 = mBody2.GetCenterOfMassTransform();

		// Draw constraint
		RVec3 constraintPos1 = transform1 * _localSpacePosition1;
		renderer.DrawMarker(constraintPos1, Color.sRed, 0.1f);
		renderer.DrawLine(constraintPos1, transform1 * (_localSpacePosition1 + _drawConstraintSize * _localSpaceHingeAxis1), Color.sRed);

		RVec3 constraintPos2 = transform2 * _localSpacePosition2;
		renderer.DrawMarker(constraintPos2, Color.sGreen, 0.1f);
		renderer.DrawLine(constraintPos2, transform2 * (_localSpacePosition2 + _drawConstraintSize * _localSpaceHingeAxis2), Color.sGreen);
		renderer.DrawLine(constraintPos2, transform2 * (_localSpacePosition2 + _drawConstraintSize * _localSpaceNormalAxis2), Color.sWhite);
	}

	public override void DrawConstraintLimits(DebugRenderer renderer)
	{
		if (_hasLimits && _limitsMax > _limitsMin)
		{
			// Get constraint properties in world space
			RMat44 transform1 = mBody1.GetCenterOfMassTransform();
			RVec3 position1 = transform1 * _localSpacePosition1;
			Vec3 hingeAxis1 = transform1.Multiply3x3(_localSpaceHingeAxis1);
			Vec3 normalAxis1 = transform1.Multiply3x3(_localSpaceNormalAxis1);

			renderer.DrawPie(position1, _drawConstraintSize, hingeAxis1, normalAxis1, _limitsMin, _limitsMax, Color.sPurple, DebugRenderer.ECastShadow.Off);
		}
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		_motorConstraintPart.SaveState(stream);
		_rotationConstraintPart.SaveState(stream);
		_pointConstraintPart.SaveState(stream);
		_rotationLimitsConstraintPart.SaveState(stream);

		stream.Write(_motorState);
		stream.Write(_targetAngularVelocity);
		stream.Write(_targetAngle);
	}

	public override void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		_motorConstraintPart.RestoreState(stream);
		_rotationConstraintPart.RestoreState(stream);
		_pointConstraintPart.RestoreState(stream);
		_rotationLimitsConstraintPart.RestoreState(stream);

		stream.Read(ref _motorState);
		stream.Read(ref _targetAngularVelocity);
		stream.Read(ref _targetAngle);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		HingeConstraintSettings settings = new();
		ToConstraintSettings(settings);
		settings.mSpace = EConstraintSpace.LocalToBodyCOM;
		settings.mPoint1 = (RVec3)_localSpacePosition1;
		settings.mHingeAxis1 = _localSpaceHingeAxis1;
		settings.mNormalAxis1 = _localSpaceNormalAxis1;
		settings.mPoint2 = (RVec3)_localSpacePosition2;
		settings.mHingeAxis2 = _localSpaceHingeAxis2;
		settings.mNormalAxis2 = _localSpaceNormalAxis2;
		settings.mLimitsMin = _limitsMin;
		settings.mLimitsMax = _limitsMax;
		settings.mLimitsSpringSettings = _limitsSpringSettings;
		settings.mMaxFrictionTorque = _maxFrictionTorque;
		settings.mMotorSettings = _motorSettings;
		return settings;
	}

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix() => new Mat44(new Vec4(_localSpaceHingeAxis1, 0), new Vec4(_localSpaceNormalAxis1, 0), new Vec4(_localSpaceHingeAxis1.Cross(_localSpaceNormalAxis1), 0), new Vec4(_localSpacePosition1, 1));

	public override Mat44 GetConstraintToBody2Matrix() => new Mat44(new Vec4(_localSpaceHingeAxis2, 0), new Vec4(_localSpaceNormalAxis2, 0), new Vec4(_localSpaceHingeAxis2.Cross(_localSpaceNormalAxis2), 0), new Vec4(_localSpacePosition2, 1));

	/// <summary>
	/// Get the attachment point for body 1 relative to body 1 COM (transform by Body::GetCenterOfMassTransform to take to world space)
	/// </summary>
	public Vec3 GetLocalSpacePoint1() => _localSpacePosition1;

	/// <summary>
	/// Get the attachment point for body 2 relative to body 2 COM (transform by Body::GetCenterOfMassTransform to take to world space)
	/// </summary>
	public Vec3 GetLocalSpacePoint2() => _localSpacePosition2;

	// Local space hinge directions (transform direction by Body::GetCenterOfMassTransform to take to world space)
	public Vec3 GetLocalSpaceHingeAxis1() => _localSpaceHingeAxis1;

	public Vec3 GetLocalSpaceHingeAxis2() => _localSpaceHingeAxis2;

	// Local space normal directions (transform direction by Body::GetCenterOfMassTransform to take to world space)
	public Vec3 GetLocalSpaceNormalAxis1() => _localSpaceNormalAxis1;

	public Vec3 GetLocalSpaceNormalAxis2() => _localSpaceNormalAxis2;

	/// <summary>
	/// Get the current rotation angle from the rest position
	/// </summary>
	public float GetCurrentAngle()
	{
		// See: CalculateA1AndTheta
		Quat rotation1 = mBody1.GetRotation();
		Quat diff = mBody2.GetRotation() * _invInitialOrientation * rotation1.Conjugated();
		return diff.GetRotationAngle(rotation1 * _localSpaceHingeAxis1);
	}

	// Friction control
	public void SetMaxFrictionTorque(float frictionTorque) => _maxFrictionTorque = frictionTorque;

	public float GetMaxFrictionTorque() => _maxFrictionTorque;

	// Motor settings
	public ref MotorSettings GetMotorSettings() => ref _motorSettings;

	// const MotorSettings & GetMotorSettings() const { return mMotorSettings; }
	// public ref readonly MotorSettings GetMotorSettings()
	// {
	// 	return ref mMotorSettings;
	// }

	// Motor controls
	public void SetMotorState(EMotorState state)
	{
		JPH.Assert(state == EMotorState.Off || _motorSettings.IsValid());
		_motorState = state;
	}

	public EMotorState GetMotorState() => _motorState;

	public void SetTargetAngularVelocity(float angularVelocity) => _targetAngularVelocity = angularVelocity; // rad/s

	public float GetTargetAngularVelocity() => _targetAngularVelocity;

	public void SetTargetAngle(float angle) => _targetAngle = _hasLimits ? Clamp(angle, _limitsMin, _limitsMax) : angle; // rad

	public float GetTargetAngle() => _targetAngle;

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
		Quat rh1 = orientation * _invInitialOrientation;
		SetTargetAngle(rh1.GetRotationAngle(_localSpaceHingeAxis1));
	}

	/// <summary>
	/// Update the rotation limits of the hinge, value in radians (see HingeConstraintSettings)
	/// </summary>
	public void SetLimits(float limitsMin, float limitsMax)
	{
		JPH.Assert(limitsMin <= 0.0f && limitsMin >= -JPH_PI);
		JPH.Assert(limitsMax >= 0.0f && limitsMax <= JPH_PI);
		_limitsMin = limitsMin;
		_limitsMax = limitsMax;
		_hasLimits = _limitsMin > -JPH_PI || _limitsMax < JPH_PI;
	}

	public float GetLimitsMin() => _limitsMin;

	public float GetLimitsMax() => _limitsMax;

	public bool HasLimits() => _hasLimits;

	/// <summary>
	/// Update the limits spring settings
	/// </summary>
	public ref SpringSettings GetLimitsSpringSettings() => ref _limitsSpringSettings;

	// const SpringSettings & GetLimitsSpringSettings() const { return mLimitsSpringSettings; }
	// public ref readonly SpringSettings GetLimitsSpringSettings()
	// {
	// 	return ref mLimitsSpringSettings;
	// }

	public void SetLimitsSpringSettings(in SpringSettings limitsSpringSettings) => _limitsSpringSettings = limitsSpringSettings;

	/// <summary>
	/// @name Get Lagrange multiplier from last physics update (the linear/angular impulse applied to satisfy the constraint)
	/// </summary>
	public Vec3 GetTotalLambdaPosition() => _pointConstraintPart.GetTotalLambda();

	public Vector_2 GetTotalLambdaRotation() => _rotationConstraintPart.GetTotalLambda();

	public float GetTotalLambdaRotationLimits() => _rotationLimitsConstraintPart.GetTotalLambda();

	public float GetTotalLambdaMotor() => _motorConstraintPart.GetTotalLambda();

	// Internal helper function to calculate the values below
	private void CalculateA1AndTheta()
	{
		if (_hasLimits || _motorState != EMotorState.Off || _maxFrictionTorque > 0.0f)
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
			Quat diff = mBody2.GetRotation() * _invInitialOrientation * rotation1.Conjugated();

			// Calculate hinge axis in world space
			_a1 = rotation1 * _localSpaceHingeAxis1;

			// Get rotation angle around the hinge axis
			_theta = diff.GetRotationAngle(_a1);
		}
	}

	private void CalculateRotationLimitsConstraintProperties(float deltaTime)
	{
		// Apply constraint if outside of limits
		if (_hasLimits && (_theta <= _limitsMin || _theta >= _limitsMax))
			_rotationLimitsConstraintPart.CalculateConstraintPropertiesWithSettingsForLimit(deltaTime, mBody1, mBody2, _a1, 0.0f, GetSmallestAngleToLimit(), _limitsSpringSettings);
		else
			_rotationLimitsConstraintPart.Deactivate();
	}

	private void CalculateMotorConstraintProperties(float deltaTime)
	{
		switch (_motorState)
		{
		case EMotorState.Off:
			if (_maxFrictionTorque > 0.0f)
				_motorConstraintPart.CalculateConstraintProperties(mBody1, mBody2, _a1);
			else
				_motorConstraintPart.Deactivate();
			break;

		case EMotorState.Velocity:
			_motorConstraintPart.CalculateConstraintProperties(mBody1, mBody2, _a1, -_targetAngularVelocity);
			break;

		case EMotorState.Position:
			if (_motorSettings.mSpringSettings.HasStiffness())
				_motorConstraintPart.CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, mBody1, mBody2, _a1, 0.0f, CenterAngleAroundZero(_theta - _targetAngle), _motorSettings.mSpringSettings);
			else
				_motorConstraintPart.Deactivate();
			break;

		case EMotorState.PositionAndVelocity:
			if (_motorSettings.mSpringSettings.HasStiffnessOrDamping())
				_motorConstraintPart.CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, mBody1, mBody2, _a1, -_targetAngularVelocity, CenterAngleAroundZero(_theta - _targetAngle), _motorSettings.mSpringSettings);
			else
				_motorConstraintPart.Deactivate();
			break;
		}
	}

	private float GetSmallestAngleToLimit()
	{
		float distToMin = CenterAngleAroundZero(_theta - _limitsMin);
		float distToMax = CenterAngleAroundZero(_theta - _limitsMax);
		return MathF.Abs(distToMin) < MathF.Abs(distToMax) ? distToMin : distToMax;
	}

	private bool IsMinLimitClosest()
	{
		float distToMin = CenterAngleAroundZero(_theta - _limitsMin);
		float distToMax = CenterAngleAroundZero(_theta - _limitsMax);
		return MathF.Abs(distToMin) < MathF.Abs(distToMax);
	}

	// CONFIGURATION PROPERTIES FOLLOW

	// Local space constraint positions
	private Vec3 _localSpacePosition1 = new();
	private Vec3 _localSpacePosition2 = new();

	// Local space hinge directions
	private Vec3 _localSpaceHingeAxis1 = new();
	private Vec3 _localSpaceHingeAxis2 = new();

	// Local space normal direction (direction relative to which to draw constraint limits)
	private Vec3 _localSpaceNormalAxis1 = new();
	private Vec3 _localSpaceNormalAxis2 = new();

	// Inverse of initial relative orientation between bodies (which defines hinge angle = 0)
	private Quat _invInitialOrientation = new();

	// Hinge limits
	private bool _hasLimits;
	private float _limitsMin;
	private float _limitsMax;

	// Soft constraint limits
	private SpringSettings _limitsSpringSettings = new();

	// Friction
	private float _maxFrictionTorque;

	// Motor controls
	private MotorSettings _motorSettings = new();
	private EMotorState _motorState = EMotorState.Off;
	private float _targetAngularVelocity = 0.0f;
	private float _targetAngle = 0.0f;

	// RUN TIME PROPERTIES FOLLOW

	// Current rotation around the hinge axis
	private float _theta = 0.0f;

	// World space hinge axis for body 1
	private Vec3 _a1 = new();

	// The constraint parts
	private PointConstraintPart _pointConstraintPart = new();
	private HingeRotationConstraintPart _rotationConstraintPart = new();
	private AngleConstraintPart _rotationLimitsConstraintPart = new();
	private AngleConstraintPart _motorConstraintPart = new();
}
