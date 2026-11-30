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
		_maxFrictionForce = settings.mMaxFrictionForce;
		_motorSettings = settings.mMotorSettings;

		// Store inverse of initial rotation from body 1 to body 2 in body 1 space
		_invInitialOrientation = RotationEulerConstraintPart.sGetInvInitialOrientationXY(settings.mSliderAxis1, settings.mNormalAxis1, settings.mSliderAxis2, settings.mNormalAxis2);

		if (settings.mSpace == EConstraintSpace.WorldSpace)
		{
			RMat44 invTransform1 = body1.GetInverseCenterOfMassTransform();
			RMat44 invTransform2 = body2.GetInverseCenterOfMassTransform();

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
					Real invM1 = (Real)body1.GetMotionPropertiesUnchecked().GetInverseMassUnchecked();
					Real invM2 = (Real)body2.GetMotionPropertiesUnchecked().GetInverseMassUnchecked();
					Real totalInvMass = invM1 + invM2;
					if (totalInvMass != (Real)0.0)
						anchor = (invM1 * body1.GetCenterOfMassPosition() + invM2 * body2.GetCenterOfMassPosition()) / totalInvMass;
					else
						anchor = body1.GetCenterOfMassPosition();
				}

				// Store local positions
				_localSpacePosition1 = (Vec3)(invTransform1 * anchor);
				_localSpacePosition2 = (Vec3)(invTransform2 * anchor);
			}
			else
			{
				// Store local positions
				_localSpacePosition1 = (Vec3)(invTransform1 * settings.mPoint1);
				_localSpacePosition2 = (Vec3)(invTransform2 * settings.mPoint2);
			}

			// If all properties were specified in world space, take them to local space now
			_localSpaceSliderAxis1 = invTransform1.Multiply3x3(settings.mSliderAxis1).Normalized();
			_localSpaceNormal1 = invTransform1.Multiply3x3(settings.mNormalAxis1).Normalized();

			// Constraints were specified in world space, so we should have replaced c1 with q10^-1 c1 and c2 with q20^-1 c2
			// => r0^-1 = (q20^-1 c2) (q10^-1 c1)^1 = q20^-1 (c2 c1^-1) q10
			_invInitialOrientation = body2.GetRotation().Conjugated() * _invInitialOrientation * body1.GetRotation();
		}
		else
		{
			// Store local positions
			_localSpacePosition1 = (Vec3)settings.mPoint1;
			_localSpacePosition2 = (Vec3)settings.mPoint2;

			// Store local space axis
			_localSpaceSliderAxis1 = settings.mSliderAxis1;
			_localSpaceNormal1 = settings.mNormalAxis1;
		}

		// Calculate 2nd local space normal
		_localSpaceNormal2 = _localSpaceSliderAxis1.Cross(_localSpaceNormal1);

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
			_localSpacePosition1 -= deltaCOM;
		else if (mBody2.GetID() == bodyID)
			_localSpacePosition2 -= deltaCOM;
	}

	public override void SetupVelocityConstraint(float deltaTime)
	{
		// Calculate constraint properties that are constant while bodies don't move
		Mat44 rotation1 = Mat44.sRotation(mBody1.GetRotation());
		Mat44 rotation2 = Mat44.sRotation(mBody2.GetRotation());
		CalculateR1R2U(rotation1, rotation2);
		CalculatePositionConstraintProperties(rotation1, rotation2);
		_rotationConstraintPart.CalculateConstraintProperties(mBody1, rotation1, mBody2, rotation2);
		CalculateSlidingAxisAndPosition(rotation1);
		CalculatePositionLimitsConstraintProperties(deltaTime);
		CalculateMotorConstraintProperties(deltaTime);
	}

	public override void ResetWarmStart()
	{
		_motorConstraintPart.Deactivate();
		_positionConstraintPart.Deactivate();
		_rotationConstraintPart.Deactivate();
		_positionLimitsConstraintPart.Deactivate();
	}

	public override void WarmStartVelocityConstraint(float warmStartImpulseRatio)
	{
		// Warm starting: Apply previous frame impulse
		_motorConstraintPart.WarmStart(mBody1, mBody2, _worldSpaceSliderAxis, warmStartImpulseRatio);
		_positionConstraintPart.WarmStart(mBody1, mBody2, _n1, _n2, warmStartImpulseRatio);
		_rotationConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);
		_positionLimitsConstraintPart.WarmStart(mBody1, mBody2, _worldSpaceSliderAxis, warmStartImpulseRatio);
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
					float maxLambda = _maxFrictionForce * deltaTime;
					motor = _motorConstraintPart.SolveVelocityConstraint(mBody1, mBody2, _worldSpaceSliderAxis, -maxLambda, maxLambda);
					break;
				}

			case EMotorState.Velocity:
			case EMotorState.Position:
			case EMotorState.PositionAndVelocity:
				motor = _motorConstraintPart.SolveVelocityConstraint(mBody1, mBody2, _worldSpaceSliderAxis, deltaTime * _motorSettings.mMinForceLimit, deltaTime * _motorSettings.mMaxForceLimit);
				break;
			}
		}

		// Solve position constraint along 2 axis
		bool pos = _positionConstraintPart.SolveVelocityConstraint(mBody1, mBody2, _n1, _n2);

		// Solve rotation constraint
		bool rot = _rotationConstraintPart.SolveVelocityConstraint(mBody1, mBody2);

		// Solve limits along slider axis
		bool limit = false;
		if (_positionLimitsConstraintPart.IsActive())
		{
			float minLambda, maxLambda;
			if (_limitsMin == _limitsMax)
			{
				minLambda = -FLT_MAX;
				maxLambda = FLT_MAX;
			}
			else if (_d <= _limitsMin)
			{
				minLambda = 0.0f;
				maxLambda = FLT_MAX;
			}
			else
			{
				minLambda = -FLT_MAX;
				maxLambda = 0.0f;
			}
			limit = _positionLimitsConstraintPart.SolveVelocityConstraint(mBody1, mBody2, _worldSpaceSliderAxis, minLambda, maxLambda);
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
		bool pos = _positionConstraintPart.SolvePositionConstraint(mBody1, mBody2, _u, _n1, _n2, baumgarte);

		// Solve rotation constraint
		_rotationConstraintPart.CalculateConstraintProperties(mBody1, Mat44.sRotation(mBody1.GetRotation()), mBody2, Mat44.sRotation(mBody2.GetRotation()));
		bool rot = _rotationConstraintPart.SolvePositionConstraint(mBody1, mBody2, _invInitialOrientation, baumgarte);

		// Solve limits along slider axis
		bool limit = false;
		if (_hasLimits && _limitsSpringSettings.mFrequency <= 0.0f)
		{
			rotation1 = Mat44.sRotation(mBody1.GetRotation());
			rotation2 = Mat44.sRotation(mBody2.GetRotation());
			CalculateR1R2U(rotation1, rotation2);
			CalculateSlidingAxisAndPosition(rotation1);
			CalculatePositionLimitsConstraintProperties(deltaTime);
			if (_positionLimitsConstraintPart.IsActive())
			{
				if (_d <= _limitsMin)
					limit = _positionLimitsConstraintPart.SolvePositionConstraint(mBody1, mBody2, _worldSpaceSliderAxis, _d - _limitsMin, baumgarte);
				else
				{
					JPH.Assert(_d >= _limitsMax);
					limit = _positionLimitsConstraintPart.SolvePositionConstraint(mBody1, mBody2, _worldSpaceSliderAxis, _d - _limitsMax, baumgarte);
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
		Vec3 sliderAxis = transform1.Multiply3x3(_localSpaceSliderAxis1);
		RVec3 position1 = transform1 * _localSpacePosition1;
		RVec3 position2 = transform2 * _localSpacePosition2;

		// Draw constraint
		renderer.DrawMarker(position1, Color.sRed, 0.1f);
		renderer.DrawMarker(position2, Color.sGreen, 0.1f);
		renderer.DrawLine(position1, position2, Color.sGreen);

		// Draw motor
		if (IsPositionMotor(_motorState))
			renderer.DrawMarker(position1 + _targetPosition * sliderAxis, Color.sYellow, 1.0f);

		if (IsVelocityMotor(_motorState))
		{
			Vec3 curVel = (mBody2.GetLinearVelocity() - mBody1.GetLinearVelocity()).Dot(sliderAxis) * sliderAxis;
			renderer.DrawLine(position2, position2 + curVel, Color.sBlue);
			renderer.DrawArrow(position2 + curVel, position2 + _targetVelocity * sliderAxis, Color.sRed, 0.1f);
		}
	}

	public override void DrawConstraintLimits(DebugRenderer renderer)
	{
		if (_hasLimits)
		{
			RMat44 transform1 = mBody1.GetCenterOfMassTransform();
			RMat44 transform2 = mBody2.GetCenterOfMassTransform();

			// Transform the local positions into world space
			Vec3 sliderAxis = transform1.Multiply3x3(_localSpaceSliderAxis1);
			RVec3 position1 = transform1 * _localSpacePosition1;
			RVec3 position2 = transform2 * _localSpacePosition2;

			// Calculate the limits in world space
			RVec3 limitsMin = position1 + _limitsMin * sliderAxis;
			RVec3 limitsMax = position1 + _limitsMax * sliderAxis;

			renderer.DrawLine(limitsMin, position1, Color.sWhite);
			renderer.DrawLine(position2, limitsMax, Color.sWhite);

			renderer.DrawMarker(limitsMin, Color.sWhite, 0.1f);
			renderer.DrawMarker(limitsMax, Color.sWhite, 0.1f);
		}
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		_motorConstraintPart.SaveState(stream);
		_positionConstraintPart.SaveState(stream);
		_rotationConstraintPart.SaveState(stream);
		_positionLimitsConstraintPart.SaveState(stream);

		stream.Write(_motorState);
		stream.Write(_targetVelocity);
		stream.Write(_targetPosition);
	}

	public override void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		_motorConstraintPart.RestoreState(stream);
		_positionConstraintPart.RestoreState(stream);
		_rotationConstraintPart.RestoreState(stream);
		_positionLimitsConstraintPart.RestoreState(stream);

		stream.Read(ref _motorState);
		stream.Read(ref _targetVelocity);
		stream.Read(ref _targetPosition);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		SliderConstraintSettings settings = new();
		ToConstraintSettings(settings);
		settings.mSpace = EConstraintSpace.LocalToBodyCOM;
		settings.mPoint1 = (RVec3)_localSpacePosition1;
		settings.mSliderAxis1 = _localSpaceSliderAxis1;
		settings.mNormalAxis1 = _localSpaceNormal1;
		settings.mPoint2 = (RVec3)_localSpacePosition2;
		Mat44 invInitialRotation = Mat44.sRotation(_invInitialOrientation);
		settings.mSliderAxis2 = invInitialRotation.Multiply3x3(_localSpaceSliderAxis1);
		settings.mNormalAxis2 = invInitialRotation.Multiply3x3(_localSpaceNormal1);
		settings.mLimitsMin = _limitsMin;
		settings.mLimitsMax = _limitsMax;
		settings.mLimitsSpringSettings = _limitsSpringSettings;
		settings.mMaxFrictionForce = _maxFrictionForce;
		settings.mMotorSettings = _motorSettings;
		return settings;
	}

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix() => new Mat44(new Vec4(_localSpaceSliderAxis1, 0), new Vec4(_localSpaceNormal1, 0), new Vec4(_localSpaceNormal2, 0), new Vec4(_localSpacePosition1, 1));

	public override Mat44 GetConstraintToBody2Matrix()
	{
		Mat44 mat = Mat44.sRotation(_invInitialOrientation).Multiply3x3(new Mat44(new Vec4(_localSpaceSliderAxis1, 0), new Vec4(_localSpaceNormal1, 0), new Vec4(_localSpaceNormal2, 0), new Vec4(0, 0, 0, 1)));
		mat.SetTranslation(_localSpacePosition2);
		return mat;
	}

	/// <summary>
	/// Get the current distance from the rest position
	/// </summary>
	public float GetCurrentPosition()
	{
		// See: CalculateR1R2U and CalculateSlidingAxisAndPosition
		Vec3 r1 = mBody1.GetRotation() * _localSpacePosition1;
		Vec3 r2 = mBody2.GetRotation() * _localSpacePosition2;
		Vec3 u = (Vec3)(mBody2.GetCenterOfMassPosition() - mBody1.GetCenterOfMassPosition()) + r2 - r1;
		return u.Dot(mBody1.GetRotation() * _localSpaceSliderAxis1);
	}

	/// <summary>
	/// Friction control
	/// </summary>
	public void SetMaxFrictionForce(float frictionForce) => _maxFrictionForce = frictionForce;

	public float GetMaxFrictionForce() => _maxFrictionForce;

	/// <summary>
	/// Motor settings
	/// </summary>
	public ref MotorSettings GetMotorSettings() => ref _motorSettings;

	// public ref readonly MotorSettings GetMotorSettings() { return ref mMotorSettings; }

	// Motor controls
	public void SetMotorState(EMotorState state)
	{
		JPH.Assert(state == EMotorState.Off || _motorSettings.IsValid());
		_motorState = state;
	}

	public EMotorState GetMotorState() => _motorState;

	public void SetTargetVelocity(float velocity) => _targetVelocity = velocity;

	public float GetTargetVelocity() => _targetVelocity;

	public void SetTargetPosition(float position) => _targetPosition = _hasLimits ? Clamp(position, _limitsMin, _limitsMax) : position;

	public float GetTargetPosition() => _targetPosition;

	/// <summary>
	/// Update the limits of the slider constraint (see SliderConstraintSettings)
	/// </summary>
	public void SetLimits(float limitsMin, float limitsMax)
	{
		JPH.Assert(limitsMin <= 0.0f);
		JPH.Assert(limitsMax >= 0.0f);
		_limitsMin = limitsMin;
		_limitsMax = limitsMax;
		_hasLimits = _limitsMin != -FLT_MAX || _limitsMax != FLT_MAX;
	}

	public float GetLimitsMin() => _limitsMin;

	public float GetLimitsMax() => _limitsMax;

	public bool HasLimits() => _hasLimits;

	/// <summary>
	/// Update the limits spring settings
	/// </summary>
	public ref SpringSettings GetLimitsSpringSettings() => ref _limitsSpringSettings;

	// public ref readonly SpringSettings GetLimitsSpringSettings() { return ref mLimitsSpringSettings; }

	public void SetLimitsSpringSettings(in SpringSettings limitsSpringSettings) => _limitsSpringSettings = limitsSpringSettings;

	/// <summary>
	/// @name Get Lagrange multiplier from last physics update (the linear/angular impulse applied to satisfy the constraint)
	/// </summary>
	public Vector_2 GetTotalLambdaPosition() => _positionConstraintPart.GetTotalLambda();

	public float GetTotalLambdaPositionLimits() => _positionLimitsConstraintPart.GetTotalLambda();

	public Vec3 GetTotalLambdaRotation() => _rotationConstraintPart.GetTotalLambda();

	public float GetTotalLambdaMotor() => _motorConstraintPart.GetTotalLambda();

	// Internal helper function to calculate the values below
	private void CalculateR1R2U(Mat44Arg rotation1, Mat44Arg rotation2)
	{
		// Calculate points relative to body
		_r1 = rotation1 * _localSpacePosition1;
		_r2 = rotation2 * _localSpacePosition2;

		// Calculate X2 + R2 - X1 - R1
		_u = (Vec3)(mBody2.GetCenterOfMassPosition() - mBody1.GetCenterOfMassPosition()) + _r2 - _r1;
	}

	private void CalculateSlidingAxisAndPosition(Mat44Arg rotation1)
	{
		if (_hasLimits || _motorState != EMotorState.Off || _maxFrictionForce > 0.0f)
		{
			// Calculate world space slider axis
			_worldSpaceSliderAxis = rotation1 * _localSpaceSliderAxis1;

			// Calculate slide distance along axis
			_d = _u.Dot(_worldSpaceSliderAxis);
		}
	}

	private void CalculatePositionConstraintProperties(Mat44Arg rotation1, Mat44Arg rotation2)
	{
		// Calculate world space normals
		_n1 = rotation1 * _localSpaceNormal1;
		_n2 = rotation1 * _localSpaceNormal2;

		_positionConstraintPart.CalculateConstraintProperties(mBody1, rotation1, _r1 + _u, mBody2, rotation2, _r2, _n1, _n2);
	}

	private void CalculatePositionLimitsConstraintProperties(float deltaTime)
	{
		// Check if distance is within limits
		bool belowMin = _d <= _limitsMin;
		if (_hasLimits && (belowMin || _d >= _limitsMax))
			_positionLimitsConstraintPart.CalculateConstraintPropertiesWithSettingsForLimit(deltaTime, mBody1, _r1 + _u, mBody2, _r2, _worldSpaceSliderAxis, 0.0f, _d - (belowMin ? _limitsMin : _limitsMax), _limitsSpringSettings);
		else
			_positionLimitsConstraintPart.Deactivate();
	}

	private void CalculateMotorConstraintProperties(float deltaTime)
	{
		switch (_motorState)
		{
		case EMotorState.Off:
			if (_maxFrictionForce > 0.0f)
				_motorConstraintPart.CalculateConstraintProperties(mBody1, _r1 + _u, mBody2, _r2, _worldSpaceSliderAxis);
			else
				_motorConstraintPart.Deactivate();
			break;

		case EMotorState.Velocity:
			_motorConstraintPart.CalculateConstraintProperties(mBody1, _r1 + _u, mBody2, _r2, _worldSpaceSliderAxis, -_targetVelocity);
			break;

		case EMotorState.Position:
			if (_motorSettings.mSpringSettings.HasStiffness())
				_motorConstraintPart.CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, mBody1, _r1 + _u, mBody2, _r2, _worldSpaceSliderAxis, 0.0f, _d - _targetPosition, _motorSettings.mSpringSettings);
			else
				_motorConstraintPart.Deactivate();
			break;

		case EMotorState.PositionAndVelocity:
			if (_motorSettings.mSpringSettings.HasStiffnessOrDamping())
				_motorConstraintPart.CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, mBody1, _r1 + _u, mBody2, _r2, _worldSpaceSliderAxis, -_targetVelocity, _d - _targetPosition, _motorSettings.mSpringSettings);
			else
				_motorConstraintPart.Deactivate();
			break;
		}
	}

	// CONFIGURATION PROPERTIES FOLLOW

	// Local space constraint positions
	private Vec3 _localSpacePosition1;
	private Vec3 _localSpacePosition2;

	// Local space sliding direction
	private Vec3 _localSpaceSliderAxis1;

	// Local space normals to the sliding direction (in body 1 space)
	private Vec3 _localSpaceNormal1;
	private Vec3 _localSpaceNormal2;

	// Inverse of initial rotation from body 1 to body 2 in body 1 space
	private Quat _invInitialOrientation;

	// Slider limits
	private bool _hasLimits;
	private float _limitsMin;
	private float _limitsMax;

	// Soft constraint limits
	private SpringSettings _limitsSpringSettings;

	// Friction
	private float _maxFrictionForce;

	// Motor controls
	private MotorSettings _motorSettings = new();
	private EMotorState _motorState = EMotorState.Off;
	private float _targetVelocity = 0.0f;
	private float _targetPosition = 0.0f;

	// RUN TIME PROPERTIES FOLLOW

	// Positions where the point constraint acts on (middle point between center of masses)
	private Vec3 _r1;
	private Vec3 _r2;

	// X2 + R2 - X1 - R1
	private Vec3 _u;

	// World space sliding direction
	private Vec3 _worldSpaceSliderAxis;

	// Normals to the slider axis
	private Vec3 _n1;
	private Vec3 _n2;

	// Distance along the slide axis
	private float _d = 0.0f;

	// The constraint parts
	private DualAxisConstraintPart _positionConstraintPart;
	private RotationEulerConstraintPart _rotationConstraintPart;
	private AxisConstraintPart _positionLimitsConstraintPart;
	private AxisConstraintPart _motorConstraintPart;
}
