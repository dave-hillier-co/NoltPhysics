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

		stream.Write(Space);
		stream.Write(AutoDetectPoint);
		stream.Write(Point1);
		stream.Write(SliderAxis1);
		stream.Write(NormalAxis1);
		stream.Write(Point2);
		stream.Write(SliderAxis2);
		stream.Write(NormalAxis2);
		stream.Write(LimitsMin);
		stream.Write(LimitsMax);
		stream.Write(MaxFrictionForce);
		LimitsSpringSettings.SaveBinaryState(stream);
		MotorSettings.SaveBinaryState(stream);
	}

	/// <summary>
	/// Create an instance of this constraint.
	/// Note that the rotation constraint will be solved from body 1. This means that if body 1 and body 2 have different masses / inertias (kinematic body = infinite mass / inertia), body 1 should be the heaviest body.
	/// </summary>
	public override TwoBodyConstraint Create(Body body1, Body body2) => new SliderConstraint(body1, body2, this);

	/// <summary>
	/// Simple way of setting the slider and normal axis in world space (assumes the bodies are already oriented correctly when the constraint is created)
	/// </summary>
	public void SetSliderAxis(Vec3 sliderAxis)
	{
		JPH.Assert(Space == ConstraintSpace.WorldSpace);

		SliderAxis1 = SliderAxis2 = sliderAxis;
		NormalAxis1 = NormalAxis2 = sliderAxis.GetNormalizedPerpendicular();
	}

	/// <summary>
	/// This determines in which space the constraint is setup, all properties below should be in the specified space
	/// </summary>
	[Serialize(0, "mSpace")]
	public ConstraintSpace Space = ConstraintSpace.WorldSpace;

	/// <summary>
	/// When mSpace is WorldSpace mPoint1 and mPoint2 can be automatically calculated based on the positions of the bodies when the constraint is created (the current relative position/orientation is chosen as the '0' position). Set this to false if you want to supply the attachment points yourself.
	/// </summary>
	[Serialize(1, "mAutoDetectPoint")]
	public bool AutoDetectPoint = false;

	/// <summary>
	/// Body 1 constraint reference frame (space determined by mSpace).
	/// Slider axis is the axis along which movement is possible (direction), normal axis is a perpendicular vector to define the frame.
	/// </summary>
	[Serialize(2, "mPoint1")]
	public RVec3 Point1 = RVec3.Zero();
	[Serialize(3, "mSliderAxis1")]
	public Vec3 SliderAxis1 = Vec3.AxisX();
	[Serialize(4, "mNormalAxis1")]
	public Vec3 NormalAxis1 = Vec3.AxisY();

	/// <summary>
	/// Body 2 constraint reference frame (space determined by mSpace)
	/// </summary>
	[Serialize(5, "mPoint2")]
	public RVec3 Point2 = RVec3.Zero();
	[Serialize(6, "mSliderAxis2")]
	public Vec3 SliderAxis2 = Vec3.AxisX();
	[Serialize(7, "mNormalAxis2")]
	public Vec3 NormalAxis2 = Vec3.AxisY();

	/// <summary>
	/// When the bodies move so that mPoint1 coincides with mPoint2 the slider position is defined to be 0, movement will be limited between [mLimitsMin, mLimitsMax] where mLimitsMin e [-inf, 0] and mLimitsMax e [0, inf]
	/// </summary>
	[Serialize(8, "mLimitsMin")]
	public float LimitsMin = -FLT_MAX;
	[Serialize(9, "mLimitsMax")]
	public float LimitsMax = FLT_MAX;

	/// <summary>
	/// When enabled, this makes the limits soft. When the constraint exceeds the limits, a spring force will pull it back.
	/// </summary>
	[SerializeMember(10, nameof(SpringSettings.Mode), "mSpringMode")]
	[SerializeMember(11, nameof(SpringSettings.Frequency), "mFrequency")]
	[SerializeMember(12, nameof(SpringSettings.Damping), "mDamping")]
	public SpringSettings LimitsSpringSettings;

	/// <summary>
	/// Maximum amount of friction force to apply (N) when not driven by a motor.
	/// </summary>
	[Serialize(13, "mMaxFrictionForce")]
	public float MaxFrictionForce = 0.0f;

	/// <summary>
	/// In case the constraint is powered, this determines the motor settings around the sliding axis
	/// </summary>
	[Serialize(14, "mMotorSettings")]
	public MotorSettings MotorSettings = new();

	// See: ConstraintSettings::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref Space);
		stream.Read(ref AutoDetectPoint);
		stream.Read(ref Point1);
		stream.Read(ref SliderAxis1);
		stream.Read(ref NormalAxis1);
		stream.Read(ref Point2);
		stream.Read(ref SliderAxis2);
		stream.Read(ref NormalAxis2);
		stream.Read(ref LimitsMin);
		stream.Read(ref LimitsMax);
		stream.Read(ref MaxFrictionForce);
		LimitsSpringSettings.RestoreBinaryState(stream);
		MotorSettings.RestoreBinaryState(stream);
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
		_maxFrictionForce = settings.MaxFrictionForce;
		_motorSettings = settings.MotorSettings;

		// Store inverse of initial rotation from body 1 to body 2 in body 1 space
		_invInitialOrientation = RotationEulerConstraintPart.GetInvInitialOrientationXY(settings.SliderAxis1, settings.NormalAxis1, settings.SliderAxis2, settings.NormalAxis2);

		if (settings.Space == ConstraintSpace.WorldSpace)
		{
			RMat44 invTransform1 = body1.GetInverseCenterOfMassTransform();
			RMat44 invTransform2 = body2.GetInverseCenterOfMassTransform();

			if (settings.AutoDetectPoint)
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
				_localSpacePosition1 = (Vec3)(invTransform1 * settings.Point1);
				_localSpacePosition2 = (Vec3)(invTransform2 * settings.Point2);
			}

			// If all properties were specified in world space, take them to local space now
			_localSpaceSliderAxis1 = invTransform1.Multiply3x3(settings.SliderAxis1).Normalized();
			_localSpaceNormal1 = invTransform1.Multiply3x3(settings.NormalAxis1).Normalized();

			// Constraints were specified in world space, so we should have replaced c1 with q10^-1 c1 and c2 with q20^-1 c2
			// => r0^-1 = (q20^-1 c2) (q10^-1 c1)^1 = q20^-1 (c2 c1^-1) q10
			_invInitialOrientation = body2.GetRotation().Conjugated() * _invInitialOrientation * body1.GetRotation();
		}
		else
		{
			// Store local positions
			_localSpacePosition1 = (Vec3)settings.Point1;
			_localSpacePosition2 = (Vec3)settings.Point2;

			// Store local space axis
			_localSpaceSliderAxis1 = settings.SliderAxis1;
			_localSpaceNormal1 = settings.NormalAxis1;
		}

		// Calculate 2nd local space normal
		_localSpaceNormal2 = _localSpaceSliderAxis1.Cross(_localSpaceNormal1);

		// Store limits
		JPH.Assert(settings.LimitsMin != settings.LimitsMax || settings.LimitsSpringSettings.Frequency > 0.0f, "Better use a fixed constraint");
		SetLimits(settings.LimitsMin, settings.LimitsMax);

		// Store spring settings
		SetLimitsSpringSettings(settings.LimitsSpringSettings);
	}

	// Generic interface of a constraint
	public override ConstraintSubType GetSubType() => ConstraintSubType.Slider;

	public override void NotifyShapeChanged(in BodyID bodyID, Vec3 deltaCOM)
	{
		if (Body1.GetID() == bodyID)
			_localSpacePosition1 -= deltaCOM;
		else if (Body2.GetID() == bodyID)
			_localSpacePosition2 -= deltaCOM;
	}

	public override void SetupVelocityConstraint(float deltaTime)
	{
		// Calculate constraint properties that are constant while bodies don't move
		Mat44 rotation1 = Mat44.Rotation(Body1.GetRotation());
		Mat44 rotation2 = Mat44.Rotation(Body2.GetRotation());
		CalculateR1R2U(rotation1, rotation2);
		CalculatePositionConstraintProperties(rotation1, rotation2);
		_rotationConstraintPart.CalculateConstraintProperties(Body1, rotation1, Body2, rotation2);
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
		_motorConstraintPart.WarmStart(Body1, Body2, _worldSpaceSliderAxis, warmStartImpulseRatio);
		_positionConstraintPart.WarmStart(Body1, Body2, _n1, _n2, warmStartImpulseRatio);
		_rotationConstraintPart.WarmStart(Body1, Body2, warmStartImpulseRatio);
		_positionLimitsConstraintPart.WarmStart(Body1, Body2, _worldSpaceSliderAxis, warmStartImpulseRatio);
	}

	public override bool SolveVelocityConstraint(float deltaTime)
	{
		// Solve motor
		bool motor = false;
		if (_motorConstraintPart.IsActive())
		{
			switch (_motorState)
			{
			case MotorState.Off:
				{
					float maxLambda = _maxFrictionForce * deltaTime;
					motor = _motorConstraintPart.SolveVelocityConstraint(Body1, Body2, _worldSpaceSliderAxis, -maxLambda, maxLambda);
					break;
				}

			case MotorState.Velocity:
			case MotorState.Position:
			case MotorState.PositionAndVelocity:
				motor = _motorConstraintPart.SolveVelocityConstraint(Body1, Body2, _worldSpaceSliderAxis, deltaTime * _motorSettings.MinForceLimit, deltaTime * _motorSettings.MaxForceLimit);
				break;
			}
		}

		// Solve position constraint along 2 axis
		bool pos = _positionConstraintPart.SolveVelocityConstraint(Body1, Body2, _n1, _n2);

		// Solve rotation constraint
		bool rot = _rotationConstraintPart.SolveVelocityConstraint(Body1, Body2);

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
			limit = _positionLimitsConstraintPart.SolveVelocityConstraint(Body1, Body2, _worldSpaceSliderAxis, minLambda, maxLambda);
		}

		return motor || pos || rot || limit;
	}

	public override bool SolvePositionConstraint(float deltaTime, float baumgarte)
	{
		// Motor operates on velocities only, don't call SolvePositionConstraint

		// Solve position constraint along 2 axis
		Mat44 rotation1 = Mat44.Rotation(Body1.GetRotation());
		Mat44 rotation2 = Mat44.Rotation(Body2.GetRotation());
		CalculateR1R2U(rotation1, rotation2);
		CalculatePositionConstraintProperties(rotation1, rotation2);
		bool pos = _positionConstraintPart.SolvePositionConstraint(Body1, Body2, _u, _n1, _n2, baumgarte);

		// Solve rotation constraint
		_rotationConstraintPart.CalculateConstraintProperties(Body1, Mat44.Rotation(Body1.GetRotation()), Body2, Mat44.Rotation(Body2.GetRotation()));
		bool rot = _rotationConstraintPart.SolvePositionConstraint(Body1, Body2, _invInitialOrientation, baumgarte);

		// Solve limits along slider axis
		bool limit = false;
		if (_hasLimits && _limitsSpringSettings.Frequency <= 0.0f)
		{
			rotation1 = Mat44.Rotation(Body1.GetRotation());
			rotation2 = Mat44.Rotation(Body2.GetRotation());
			CalculateR1R2U(rotation1, rotation2);
			CalculateSlidingAxisAndPosition(rotation1);
			CalculatePositionLimitsConstraintProperties(deltaTime);
			if (_positionLimitsConstraintPart.IsActive())
			{
				if (_d <= _limitsMin)
					limit = _positionLimitsConstraintPart.SolvePositionConstraint(Body1, Body2, _worldSpaceSliderAxis, _d - _limitsMin, baumgarte);
				else
				{
					JPH.Assert(_d >= _limitsMax);
					limit = _positionLimitsConstraintPart.SolvePositionConstraint(Body1, Body2, _worldSpaceSliderAxis, _d - _limitsMax, baumgarte);
				}
			}
		}

		return pos || rot || limit;
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer renderer)
	{
		RMat44 transform1 = Body1.GetCenterOfMassTransform();
		RMat44 transform2 = Body2.GetCenterOfMassTransform();

		// Transform the local positions into world space
		Vec3 sliderAxis = transform1.Multiply3x3(_localSpaceSliderAxis1);
		RVec3 position1 = transform1 * _localSpacePosition1;
		RVec3 position2 = transform2 * _localSpacePosition2;

		// Draw constraint
		renderer.DrawMarker(position1, Color.Red, 0.1f);
		renderer.DrawMarker(position2, Color.Green, 0.1f);
		renderer.DrawLine(position1, position2, Color.Green);

		// Draw motor
		if (IsPositionMotor(_motorState))
			renderer.DrawMarker(position1 + _targetPosition * sliderAxis, Color.Yellow, 1.0f);

		if (IsVelocityMotor(_motorState))
		{
			Vec3 curVel = (Body2.GetLinearVelocity() - Body1.GetLinearVelocity()).Dot(sliderAxis) * sliderAxis;
			renderer.DrawLine(position2, position2 + curVel, Color.Blue);
			renderer.DrawArrow(position2 + curVel, position2 + _targetVelocity * sliderAxis, Color.Red, 0.1f);
		}
	}

	public override void DrawConstraintLimits(DebugRenderer renderer)
	{
		if (_hasLimits)
		{
			RMat44 transform1 = Body1.GetCenterOfMassTransform();
			RMat44 transform2 = Body2.GetCenterOfMassTransform();

			// Transform the local positions into world space
			Vec3 sliderAxis = transform1.Multiply3x3(_localSpaceSliderAxis1);
			RVec3 position1 = transform1 * _localSpacePosition1;
			RVec3 position2 = transform2 * _localSpacePosition2;

			// Calculate the limits in world space
			RVec3 limitsMin = position1 + _limitsMin * sliderAxis;
			RVec3 limitsMax = position1 + _limitsMax * sliderAxis;

			renderer.DrawLine(limitsMin, position1, Color.White);
			renderer.DrawLine(position2, limitsMax, Color.White);

			renderer.DrawMarker(limitsMin, Color.White, 0.1f);
			renderer.DrawMarker(limitsMax, Color.White, 0.1f);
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
		settings.Space = ConstraintSpace.LocalToBodyCOM;
		settings.Point1 = (RVec3)_localSpacePosition1;
		settings.SliderAxis1 = _localSpaceSliderAxis1;
		settings.NormalAxis1 = _localSpaceNormal1;
		settings.Point2 = (RVec3)_localSpacePosition2;
		Mat44 invInitialRotation = Mat44.Rotation(_invInitialOrientation);
		settings.SliderAxis2 = invInitialRotation.Multiply3x3(_localSpaceSliderAxis1);
		settings.NormalAxis2 = invInitialRotation.Multiply3x3(_localSpaceNormal1);
		settings.LimitsMin = _limitsMin;
		settings.LimitsMax = _limitsMax;
		settings.LimitsSpringSettings = _limitsSpringSettings;
		settings.MaxFrictionForce = _maxFrictionForce;
		settings.MotorSettings = _motorSettings;
		return settings;
	}

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix() => new Mat44(new Vec4(_localSpaceSliderAxis1, 0), new Vec4(_localSpaceNormal1, 0), new Vec4(_localSpaceNormal2, 0), new Vec4(_localSpacePosition1, 1));

	public override Mat44 GetConstraintToBody2Matrix()
	{
		Mat44 mat = Mat44.Rotation(_invInitialOrientation).Multiply3x3(new Mat44(new Vec4(_localSpaceSliderAxis1, 0), new Vec4(_localSpaceNormal1, 0), new Vec4(_localSpaceNormal2, 0), new Vec4(0, 0, 0, 1)));
		mat.SetTranslation(_localSpacePosition2);
		return mat;
	}

	/// <summary>
	/// Get the current distance from the rest position
	/// </summary>
	public float GetCurrentPosition()
	{
		// See: CalculateR1R2U and CalculateSlidingAxisAndPosition
		Vec3 r1 = Body1.GetRotation() * _localSpacePosition1;
		Vec3 r2 = Body2.GetRotation() * _localSpacePosition2;
		Vec3 u = (Vec3)(Body2.GetCenterOfMassPosition() - Body1.GetCenterOfMassPosition()) + r2 - r1;
		return u.Dot(Body1.GetRotation() * _localSpaceSliderAxis1);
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
	public void SetMotorState(MotorState state)
	{
		JPH.Assert(state == MotorState.Off || _motorSettings.IsValid());
		_motorState = state;
	}

	public MotorState GetMotorState() => _motorState;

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
	private void CalculateR1R2U(Mat44 rotation1, Mat44 rotation2)
	{
		// Calculate points relative to body
		_r1 = rotation1 * _localSpacePosition1;
		_r2 = rotation2 * _localSpacePosition2;

		// Calculate X2 + R2 - X1 - R1
		_u = (Vec3)(Body2.GetCenterOfMassPosition() - Body1.GetCenterOfMassPosition()) + _r2 - _r1;
	}

	private void CalculateSlidingAxisAndPosition(Mat44 rotation1)
	{
		if (_hasLimits || _motorState != MotorState.Off || _maxFrictionForce > 0.0f)
		{
			// Calculate world space slider axis
			_worldSpaceSliderAxis = rotation1 * _localSpaceSliderAxis1;

			// Calculate slide distance along axis
			_d = _u.Dot(_worldSpaceSliderAxis);
		}
	}

	private void CalculatePositionConstraintProperties(Mat44 rotation1, Mat44 rotation2)
	{
		// Calculate world space normals
		_n1 = rotation1 * _localSpaceNormal1;
		_n2 = rotation1 * _localSpaceNormal2;

		_positionConstraintPart.CalculateConstraintProperties(Body1, rotation1, _r1 + _u, Body2, rotation2, _r2, _n1, _n2);
	}

	private void CalculatePositionLimitsConstraintProperties(float deltaTime)
	{
		// Check if distance is within limits
		bool belowMin = _d <= _limitsMin;
		if (_hasLimits && (belowMin || _d >= _limitsMax))
			_positionLimitsConstraintPart.CalculateConstraintPropertiesWithSettingsForLimit(deltaTime, Body1, _r1 + _u, Body2, _r2, _worldSpaceSliderAxis, 0.0f, _d - (belowMin ? _limitsMin : _limitsMax), _limitsSpringSettings);
		else
			_positionLimitsConstraintPart.Deactivate();
	}

	private void CalculateMotorConstraintProperties(float deltaTime)
	{
		switch (_motorState)
		{
		case MotorState.Off:
			if (_maxFrictionForce > 0.0f)
				_motorConstraintPart.CalculateConstraintProperties(Body1, _r1 + _u, Body2, _r2, _worldSpaceSliderAxis);
			else
				_motorConstraintPart.Deactivate();
			break;

		case MotorState.Velocity:
			_motorConstraintPart.CalculateConstraintProperties(Body1, _r1 + _u, Body2, _r2, _worldSpaceSliderAxis, -_targetVelocity);
			break;

		case MotorState.Position:
			if (_motorSettings.SpringSettings.HasStiffness())
				_motorConstraintPart.CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, Body1, _r1 + _u, Body2, _r2, _worldSpaceSliderAxis, 0.0f, _d - _targetPosition, _motorSettings.SpringSettings);
			else
				_motorConstraintPart.Deactivate();
			break;

		case MotorState.PositionAndVelocity:
			if (_motorSettings.SpringSettings.HasStiffnessOrDamping())
				_motorConstraintPart.CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, Body1, _r1 + _u, Body2, _r2, _worldSpaceSliderAxis, -_targetVelocity, _d - _targetPosition, _motorSettings.SpringSettings);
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
	private MotorState _motorState = MotorState.Off;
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
