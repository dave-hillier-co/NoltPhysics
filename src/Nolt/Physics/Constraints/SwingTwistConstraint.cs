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

		stream.Write(Space);
		stream.Write(Position1);
		stream.Write(TwistAxis1);
		stream.Write(PlaneAxis1);
		stream.Write(Position2);
		stream.Write(TwistAxis2);
		stream.Write(PlaneAxis2);
		stream.Write(SwingType);
		stream.Write(NormalHalfConeAngle);
		stream.Write(PlaneHalfConeAngle);
		stream.Write(TwistMinAngle);
		stream.Write(TwistMaxAngle);
		stream.Write(MaxFrictionTorque);
		SwingMotorSettings.SaveBinaryState(stream);
		TwistMotorSettings.SaveBinaryState(stream);
	}

	/// <summary>
	/// Create an instance of this constraint
	/// </summary>
	public override TwoBodyConstraint Create(Body body1, Body body2) => new SwingTwistConstraint(body1, body2, this);

	/// <summary>
	/// This determines in which space the constraint is setup, all properties below should be in the specified space
	/// </summary>
	[Serialize(0, "mSpace")]
	public ConstraintSpace Space = ConstraintSpace.WorldSpace;

	/// <summary>
	/// @name Body 1 constraint reference frame (space determined by mSpace)
	/// </summary>
	[Serialize(1, "mPosition1")]
	public RVec3 Position1 = RVec3.Zero();
	[Serialize(2, "mTwistAxis1")]
	public Vec3 TwistAxis1 = Vec3.AxisX();
	[Serialize(3, "mPlaneAxis1")]
	public Vec3 PlaneAxis1 = Vec3.AxisY();

	/// <summary>
	/// @name Body 2 constraint reference frame (space determined by mSpace)
	/// </summary>
	[Serialize(4, "mPosition2")]
	public RVec3 Position2 = RVec3.Zero();
	[Serialize(5, "mTwistAxis2")]
	public Vec3 TwistAxis2 = Vec3.AxisX();
	[Serialize(6, "mPlaneAxis2")]
	public Vec3 PlaneAxis2 = Vec3.AxisY();

	/// <summary>
	/// The type of swing constraint that we want to use.
	/// </summary>
	[Serialize(7, "mSwingType")]
	public SwingType SwingType = SwingType.Cone;

	/// <summary>
	/// @name Swing rotation limits
	/// </summary>
	/// <summary>
	/// See image at Detailed Description. Angle in radians.
	/// </summary>
	[Serialize(8, "mNormalHalfConeAngle")]
	public float NormalHalfConeAngle = 0.0f;
	/// <summary>
	/// See image at Detailed Description. Angle in radians.
	/// </summary>
	[Serialize(9, "mPlaneHalfConeAngle")]
	public float PlaneHalfConeAngle = 0.0f;

	/// <summary>
	/// @name Twist rotation limits
	/// </summary>
	/// <summary>
	/// See image at Detailed Description. Angle in radians. Should be \f$\in [-\pi, \pi]\f$.
	/// </summary>
	[Serialize(10, "mTwistMinAngle")]
	public float TwistMinAngle = 0.0f;
	/// <summary>
	/// See image at Detailed Description. Angle in radians. Should be \f$\in [-\pi, \pi]\f$.
	/// </summary>
	[Serialize(11, "mTwistMaxAngle")]
	public float TwistMaxAngle = 0.0f;

	/// <summary>
	/// @name Friction
	/// </summary>
	/// <summary>
	/// Maximum amount of torque (N m) to apply as friction when the constraint is not powered by a motor
	/// </summary>
	[Serialize(12, "mMaxFrictionTorque")]
	public float MaxFrictionTorque = 0.0f;

	/// <summary>
	/// @name In case the constraint is powered, this determines the motor settings around the swing and twist axis
	/// </summary>
	[Serialize(13, "mSwingMotorSettings")]
	public MotorSettings SwingMotorSettings = new();
	[Serialize(14, "mTwistMotorSettings")]
	public MotorSettings TwistMotorSettings = new();

	// See: ConstraintSettings::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref Space);
		stream.Read(ref Position1);
		stream.Read(ref TwistAxis1);
		stream.Read(ref PlaneAxis1);
		stream.Read(ref Position2);
		stream.Read(ref TwistAxis2);
		stream.Read(ref PlaneAxis2);
		stream.Read(ref SwingType);
		stream.Read(ref NormalHalfConeAngle);
		stream.Read(ref PlaneHalfConeAngle);
		stream.Read(ref TwistMinAngle);
		stream.Read(ref TwistMaxAngle);
		stream.Read(ref MaxFrictionTorque);
		SwingMotorSettings.RestoreBinaryState(stream);
		TwistMotorSettings.RestoreBinaryState(stream);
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
		_normalHalfConeAngle = settings.NormalHalfConeAngle;
		_planeHalfConeAngle = settings.PlaneHalfConeAngle;
		_twistMinAngle = settings.TwistMinAngle;
		_twistMaxAngle = settings.TwistMaxAngle;
		_maxFrictionTorque = settings.MaxFrictionTorque;
		_swingMotorSettings = settings.SwingMotorSettings;
		_twistMotorSettings = settings.TwistMotorSettings;

		// Override swing type
		_swingTwistConstraintPart.SetSwingType(settings.SwingType);

		// Calculate rotation needed to go from constraint space to body1 local space
		Vec3 normalAxis1 = settings.PlaneAxis1.Cross(settings.TwistAxis1);
		Mat44 cToB1 = new(new Vec4(settings.TwistAxis1, 0), new Vec4(normalAxis1, 0), new Vec4(settings.PlaneAxis1, 0), new Vec4(0, 0, 0, 1));
		_constraintToBody1 = cToB1.GetQuaternion();

		// Calculate rotation needed to go from constraint space to body2 local space
		Vec3 normalAxis2 = settings.PlaneAxis2.Cross(settings.TwistAxis2);
		Mat44 cToB2 = new(new Vec4(settings.TwistAxis2, 0), new Vec4(normalAxis2, 0), new Vec4(settings.PlaneAxis2, 0), new Vec4(0, 0, 0, 1));
		_constraintToBody2 = cToB2.GetQuaternion();

		if (settings.Space == ConstraintSpace.WorldSpace)
		{
			// If all properties were specified in world space, take them to local space now
			_localSpacePosition1 = (Vec3)(body1.GetInverseCenterOfMassTransform() * settings.Position1);
			_constraintToBody1 = body1.GetRotation().Conjugated() * _constraintToBody1;

			_localSpacePosition2 = (Vec3)(body2.GetInverseCenterOfMassTransform() * settings.Position2);
			_constraintToBody2 = body2.GetRotation().Conjugated() * _constraintToBody2;
		}
		else
		{
			_localSpacePosition1 = (Vec3)settings.Position1;
			_localSpacePosition2 = (Vec3)settings.Position2;
		}

		UpdateLimits();
	}

	/// <summary>
	/// @name Generic interface of a constraint
	/// </summary>
	public override ConstraintSubType GetSubType() => ConstraintSubType.SwingTwist;

	public override void NotifyShapeChanged(in BodyID bodyID, Vec3 deltaCOM)
	{
		if (Body1.GetID() == bodyID)
			_localSpacePosition1 -= deltaCOM;
		else if (Body2.GetID() == bodyID)
			_localSpacePosition2 -= deltaCOM;
	}

	public override void SetupVelocityConstraint(float deltaTime)
	{
		// Setup point constraint
		Mat44 rotation1 = Mat44.Rotation(Body1.GetRotation());
		Mat44 rotation2 = Mat44.Rotation(Body2.GetRotation());
		_pointConstraintPart.CalculateConstraintProperties(Body1, rotation1, _localSpacePosition1, Body2, rotation2, _localSpacePosition2);

		// GetRotationInConstraintSpace written out since we reuse the sub expressions
		Quat constraintBody1ToWorld = Body1.GetRotation() * _constraintToBody1;
		Quat constraintBody2ToWorld = Body2.GetRotation() * _constraintToBody2;
		Quat q = constraintBody1ToWorld.Conjugated() * constraintBody2ToWorld;

		// Calculate constraint properties for the swing twist limit
		_swingTwistConstraintPart.CalculateConstraintProperties(Body1, Body2, q, constraintBody1ToWorld);

		if (_swingMotorState != MotorState.Off || _twistMotorState != MotorState.Off || _maxFrictionTorque > 0.0f)
		{
			// Calculate rotation motor axis
			Mat44 wsAxis = Mat44.Rotation(constraintBody2ToWorld);
			// Port: unrolled; in the loop the JIT rebuilt ws_axis (zeroed and stored it on the stack) for every iteration.
			MotorAxis(0) = wsAxis.GetColumn3(0);
			MotorAxis(1) = wsAxis.GetColumn3(1);
			MotorAxis(2) = wsAxis.GetColumn3(2);

			Vec3 rotationError = new();
			if (IsPositionMotor(_swingMotorState) || IsPositionMotor(_twistMotorState))
			{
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

				// Approximate error angles
				// The imaginary part of a quaternion is rotation_axis * sin(angle / 2)
				// If angle is small, sin(x) = x so angle[i] ~ 2.0f * rotation_axis[i]
				// We'll be making small time steps, so if the angle is not small at least the sign will be correct and we'll move in the right direction
				rotationError = -2.0f * diff.GetXYZ();
			}

			// Swing motor
			switch (_swingMotorState)
			{
			case MotorState.Off:
				if (_maxFrictionTorque > 0.0f)
				{
					// Enable friction
					for (int i = 1; i < 3; ++i)
						MotorPart(i).CalculateConstraintProperties(Body1, Body2, MotorAxis(i), 0.0f);
				}
				else
				{
					// Disable friction
					for (int i = 0; i < 3; ++i)
						MotorPart(i).Deactivate();
				}
				break;

			case MotorState.Velocity:
				// Use motor to create angular velocity around desired axis
				for (int i = 1; i < 3; ++i)
					MotorPart(i).CalculateConstraintProperties(Body1, Body2, MotorAxis(i), -_targetAngularVelocity[(uint)i]);
				break;

			case MotorState.Position:
				// Use motor to drive rotation error to zero
				if (_swingMotorSettings.SpringSettings.HasStiffness())
				{
					for (int i = 1; i < 3; ++i)
						MotorPart(i).CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, Body1, Body2, MotorAxis(i), 0.0f, rotationError[(uint)i], _swingMotorSettings.SpringSettings);
				}
				else
				{
					for (int i = 1; i < 3; ++i)
						MotorPart(i).Deactivate();
				}
				break;

			case MotorState.PositionAndVelocity:
				// Use motor to drive rotation error to zero
				if (_swingMotorSettings.SpringSettings.HasStiffnessOrDamping())
				{
					for (int i = 1; i < 3; ++i)
						MotorPart(i).CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, Body1, Body2, MotorAxis(i), -_targetAngularVelocity[(uint)i], rotationError[(uint)i], _swingMotorSettings.SpringSettings);
				}
				else
				{
					for (int i = 1; i < 3; ++i)
						MotorPart(i).Deactivate();
				}
				break;
			}

			// Twist motor
			switch (_twistMotorState)
			{
			case MotorState.Off:
				if (_maxFrictionTorque > 0.0f)
				{
					// Enable friction
					MotorPart(0).CalculateConstraintProperties(Body1, Body2, MotorAxis(0), 0.0f);
				}
				else
				{
					// Disable friction
					MotorPart(0).Deactivate();
				}
				break;

			case MotorState.Velocity:
				// Use motor to create angular velocity around desired axis
				MotorPart(0).CalculateConstraintProperties(Body1, Body2, MotorAxis(0), -_targetAngularVelocity[0]);
				break;

			case MotorState.Position:
				// Use motor to drive rotation error to zero
				if (_twistMotorSettings.SpringSettings.HasStiffness())
					MotorPart(0).CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, Body1, Body2, MotorAxis(0), 0.0f, rotationError[0], _twistMotorSettings.SpringSettings);
				else
					MotorPart(0).Deactivate();
				break;

			case MotorState.PositionAndVelocity:
				// Use motor to drive rotation error to zero
				if (_twistMotorSettings.SpringSettings.HasStiffnessOrDamping())
					MotorPart(0).CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, Body1, Body2, MotorAxis(0), -_targetAngularVelocity[0], rotationError[0], _twistMotorSettings.SpringSettings);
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
		_swingTwistConstraintPart.Deactivate();
		_pointConstraintPart.Deactivate();
	}

	public override void WarmStartVelocityConstraint(float warmStartImpulseRatio)
	{
		// Warm starting: Apply previous frame impulse
		for (int i = 0; i < 3; ++i)
			MotorPart(i).WarmStart(Body1, Body2, warmStartImpulseRatio);
		_swingTwistConstraintPart.WarmStart(Body1, Body2, warmStartImpulseRatio);
		_pointConstraintPart.WarmStart(Body1, Body2, warmStartImpulseRatio);
	}

	public override bool SolveVelocityConstraint(float deltaTime)
	{
		bool impulse = false;

		// Solve twist rotation motor
		if (MotorPart(0).IsActive())
		{
			// Twist limits
			float minTwistLimit, maxTwistLimit;
			if (_twistMotorState == MotorState.Off)
			{
				maxTwistLimit = deltaTime * _maxFrictionTorque;
				minTwistLimit = -maxTwistLimit;
			}
			else
			{
				minTwistLimit = deltaTime * _twistMotorSettings.MinTorqueLimit;
				maxTwistLimit = deltaTime * _twistMotorSettings.MaxTorqueLimit;
			}

			impulse |= MotorPart(0).SolveVelocityConstraint(Body1, Body2, MotorAxis(0), minTwistLimit, maxTwistLimit);
		}

		// Solve swing rotation motor
		if (MotorPart(1).IsActive())
		{
			// Swing parts should turn on / off together
			JPH.Assert(MotorPart(2).IsActive());

			// Swing limits
			float minSwingLimit, maxSwingLimit;
			if (_swingMotorState == MotorState.Off)
			{
				maxSwingLimit = deltaTime * _maxFrictionTorque;
				minSwingLimit = -maxSwingLimit;
			}
			else
			{
				minSwingLimit = deltaTime * _swingMotorSettings.MinTorqueLimit;
				maxSwingLimit = deltaTime * _swingMotorSettings.MaxTorqueLimit;
			}

			for (int i = 1; i < 3; ++i)
				impulse |= MotorPart(i).SolveVelocityConstraint(Body1, Body2, MotorAxis(i), minSwingLimit, maxSwingLimit);
		}
		else
		{
			// Swing parts should turn on / off together
			JPH.Assert(!MotorPart(2).IsActive());
		}

		// Solve rotation limits
		impulse |= _swingTwistConstraintPart.SolveVelocityConstraint(Body1, Body2);

		// Solve position constraint
		impulse |= _pointConstraintPart.SolveVelocityConstraint(Body1, Body2);

		return impulse;
	}

	public override bool SolvePositionConstraint(float deltaTime, float baumgarte)
	{
		bool impulse = false;

		// Solve rotation violations
		Quat q = GetRotationInConstraintSpace();
		impulse |= _swingTwistConstraintPart.SolvePositionConstraint(Body1, Body2, q, _constraintToBody1, _constraintToBody2, baumgarte);

		// Solve position violations
		_pointConstraintPart.CalculateConstraintProperties(Body1, Mat44.Rotation(Body1.GetRotation()), _localSpacePosition1, Body2, Mat44.Rotation(Body2.GetRotation()), _localSpacePosition2);
		impulse |= _pointConstraintPart.SolvePositionConstraint(Body1, Body2, baumgarte);

		return impulse;
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer renderer)
	{
		// Get constraint properties in world space
		RMat44 transform1 = Body1.GetCenterOfMassTransform();
		RVec3 position1 = transform1 * _localSpacePosition1;
		Quat rotation1 = Body1.GetRotation() * _constraintToBody1;
		Quat rotation2 = Body2.GetRotation() * _constraintToBody2;

		// Draw constraint orientation
		renderer.DrawCoordinateSystem(RMat44.RotationTranslation(rotation1, position1), _drawConstraintSize);

		// Draw current swing and twist
		Quat q = GetRotationInConstraintSpace();
		Quat qSwing, qTwist;
		q.GetSwingTwist(out qSwing, out qTwist);
		renderer.DrawLine(position1, position1 + _drawConstraintSize * (rotation1 * qTwist).RotateAxisY(), Color.White);
		renderer.DrawLine(position1, position1 + _drawConstraintSize * (rotation1 * qSwing).RotateAxisX(), Color.White);

		if (IsVelocityMotor(_swingMotorState) || IsVelocityMotor(_twistMotorState))
		{
			// Draw target angular velocity
			renderer.DrawArrow(position1, position1 + rotation2 * _targetAngularVelocity, Color.Red, 0.1f);
		}
		if (IsPositionMotor(_swingMotorState) || IsPositionMotor(_twistMotorState))
		{
			// Draw motor swing and twist
			Quat swing, twist;
			_targetOrientation.GetSwingTwist(out swing, out twist);
			renderer.DrawLine(position1, position1 + _drawConstraintSize * (rotation1 * twist).RotateAxisY(), Color.Yellow);
			renderer.DrawLine(position1, position1 + _drawConstraintSize * (rotation1 * swing).RotateAxisX(), Color.Cyan);
		}
	}

	public override void DrawConstraintLimits(DebugRenderer renderer)
	{
		// Get matrix that transforms from constraint space to world space
		RMat44 constraintToWorld = RMat44.RotationTranslation(Body1.GetRotation() * _constraintToBody1, Body1.GetCenterOfMassTransform() * _localSpacePosition1);

		// Draw limits
		if (_swingTwistConstraintPart.GetSwingType() == SwingType.Pyramid)
			renderer.DrawSwingPyramidLimits(constraintToWorld, -_planeHalfConeAngle, _planeHalfConeAngle, -_normalHalfConeAngle, _normalHalfConeAngle, _drawConstraintSize, Color.Green, DebugRenderer.CastShadow.Off);
		else
			renderer.DrawSwingConeLimits(constraintToWorld, _planeHalfConeAngle, _normalHalfConeAngle, _drawConstraintSize, Color.Green, DebugRenderer.CastShadow.Off);
		renderer.DrawPie(constraintToWorld.GetTranslation(), _drawConstraintSize, constraintToWorld.GetAxisX(), constraintToWorld.GetAxisY(), _twistMinAngle, _twistMaxAngle, Color.Purple, DebugRenderer.CastShadow.Off);
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		_pointConstraintPart.SaveState(stream);
		_swingTwistConstraintPart.SaveState(stream);
		foreach (AngleConstraintPart c in MotorParts())
			c.SaveState(stream);

		stream.Write(_swingMotorState);
		stream.Write(_twistMotorState);
		stream.Write(_targetAngularVelocity);
		stream.Write(_targetOrientation);
	}

	public override void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		_pointConstraintPart.RestoreState(stream);
		_swingTwistConstraintPart.RestoreState(stream);
		foreach (ref AngleConstraintPart c in MotorParts())
			c.RestoreState(stream);

		stream.Read(ref _swingMotorState);
		stream.Read(ref _twistMotorState);
		stream.Read(ref _targetAngularVelocity);
		stream.Read(ref _targetOrientation);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		SwingTwistConstraintSettings settings = new();
		ToConstraintSettings(settings);
		settings.Space = ConstraintSpace.LocalToBodyCOM;
		settings.Position1 = (RVec3)_localSpacePosition1;
		settings.TwistAxis1 = _constraintToBody1.RotateAxisX();
		settings.PlaneAxis1 = _constraintToBody1.RotateAxisZ();
		settings.Position2 = (RVec3)_localSpacePosition2;
		settings.TwistAxis2 = _constraintToBody2.RotateAxisX();
		settings.PlaneAxis2 = _constraintToBody2.RotateAxisZ();
		settings.SwingType = _swingTwistConstraintPart.GetSwingType();
		settings.NormalHalfConeAngle = _normalHalfConeAngle;
		settings.PlaneHalfConeAngle = _planeHalfConeAngle;
		settings.TwistMinAngle = _twistMinAngle;
		settings.TwistMaxAngle = _twistMaxAngle;
		settings.MaxFrictionTorque = _maxFrictionTorque;
		settings.SwingMotorSettings = _swingMotorSettings;
		settings.TwistMotorSettings = _twistMotorSettings;
		return settings;
	}

	/// <summary>
	/// @name Constraint reference frame
	/// </summary>
	public override Mat44 GetConstraintToBody1Matrix() => Mat44.RotationTranslation(_constraintToBody1, _localSpacePosition1);

	public override Mat44 GetConstraintToBody2Matrix() => Mat44.RotationTranslation(_constraintToBody2, _localSpacePosition2);

	public Vec3 GetLocalSpacePosition1() => _localSpacePosition1;

	public Vec3 GetLocalSpacePosition2() => _localSpacePosition2;

	public Quat GetConstraintToBody1() => _constraintToBody1;

	public Quat GetConstraintToBody2() => _constraintToBody2;

	/// <summary>
	/// @name Constraint limits
	/// </summary>
	public float GetNormalHalfConeAngle() => _normalHalfConeAngle;

	public void SetNormalHalfConeAngle(float angle)
	{
		_normalHalfConeAngle = angle;
		UpdateLimits();
	}

	public float GetPlaneHalfConeAngle() => _planeHalfConeAngle;

	public void SetPlaneHalfConeAngle(float angle)
	{
		_planeHalfConeAngle = angle;
		UpdateLimits();
	}

	public float GetTwistMinAngle() => _twistMinAngle;

	public void SetTwistMinAngle(float angle)
	{
		_twistMinAngle = angle;
		UpdateLimits();
	}

	public float GetTwistMaxAngle() => _twistMaxAngle;

	public void SetTwistMaxAngle(float angle)
	{
		_twistMaxAngle = angle;
		UpdateLimits();
	}

	/// <summary>
	/// @name Motor settings
	/// </summary>
	// const MotorSettings &GetSwingMotorSettings() const { return mSwingMotorSettings; }
	public ref MotorSettings GetSwingMotorSettings() => ref _swingMotorSettings;

	// const MotorSettings &GetTwistMotorSettings() const { return mTwistMotorSettings; }
	public ref MotorSettings GetTwistMotorSettings() => ref _twistMotorSettings;

	/// <summary>
	/// @name Friction control
	/// </summary>
	public void SetMaxFrictionTorque(float frictionTorque) => _maxFrictionTorque = frictionTorque;

	public float GetMaxFrictionTorque() => _maxFrictionTorque;

	/// <summary>
	/// @name Motor controls
	/// </summary>
	/// <summary>
	/// Controls if the motors are on or off
	/// </summary>
	public void SetSwingMotorState(MotorState state)
	{
		JPH.Assert(state == MotorState.Off || _swingMotorSettings.IsValid());

		if (_swingMotorState != state)
		{
			_swingMotorState = state;

			// Ensure that warm starting next frame doesn't apply any impulses (motor parts are repurposed for different modes)
			for (int i = 0; i < 3; ++i)
				MotorPart(i).Deactivate();
		}
	}

	public MotorState GetSwingMotorState() => _swingMotorState;

	public void SetTwistMotorState(MotorState state)
	{
		JPH.Assert(state == MotorState.Off || _twistMotorSettings.IsValid());

		if (_twistMotorState != state)
		{
			_twistMotorState = state;

			// Ensure that warm starting next frame doesn't apply any impulses (motor parts are repurposed for different modes)
			MotorPart(0).Deactivate();
		}
	}

	public MotorState GetTwistMotorState() => _twistMotorState;

	/// <summary>
	/// Set the target angular velocity of body 2 in constraint space of body 2
	/// </summary>
	public void SetTargetAngularVelocityCS(Vec3 angularVelocity) => _targetAngularVelocity = angularVelocity;

	public Vec3 GetTargetAngularVelocityCS() => _targetAngularVelocity;

	/// <summary>
	/// Set the target angular velocity of body 2 in body 2 space
	/// </summary>
	public void SetTargetAngularVelocityBS(Vec3 angularVelocity) => _targetAngularVelocity = _constraintToBody2.InverseRotate(angularVelocity);

	/// <summary>
	/// Set the target orientation in constraint space (drives constraint to: GetRotationInConstraintSpace() == inOrientation)
	/// </summary>
	public void SetTargetOrientationCS(Quat orientation)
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
	public void SetTargetOrientationBS(Quat orientation) => SetTargetOrientationCS(_constraintToBody1.Conjugated() * orientation * _constraintToBody2);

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
		Quat constraintBody1ToWorld = Body1.GetRotation() * _constraintToBody1;
		Quat constraintBody2ToWorld = Body2.GetRotation() * _constraintToBody2;
		return constraintBody1ToWorld.Conjugated() * constraintBody2ToWorld;
	}

	/// <summary>
	/// @name Get Lagrange multiplier from last physics update (the linear/angular impulse applied to satisfy the constraint)
	/// </summary>
	public Vec3 GetTotalLambdaPosition() => _pointConstraintPart.GetTotalLambda();

	public float GetTotalLambdaTwist() => _swingTwistConstraintPart.GetTotalTwistLambda();

	public float GetTotalLambdaSwingY() => _swingTwistConstraintPart.GetTotalSwingYLambda();

	public float GetTotalLambdaSwingZ() => _swingTwistConstraintPart.GetTotalSwingZLambda();

	public Vec3 GetTotalLambdaMotor() => new Vec3(MotorPart(0).GetTotalLambda(), MotorPart(1).GetTotalLambda(), MotorPart(2).GetTotalLambda());

	// Update the limits in the swing twist constraint part
	private void UpdateLimits() =>
		// Pass limits on to swing twist constraint part
		_swingTwistConstraintPart.SetLimits(_twistMinAngle, _twistMaxAngle, -_planeHalfConeAngle, _planeHalfConeAngle, -_normalHalfConeAngle, _normalHalfConeAngle);

	// CONFIGURATION PROPERTIES FOLLOW

	// Local space constraint positions
	private Vec3 _localSpacePosition1;
	private Vec3 _localSpacePosition2;

	// Transforms from constraint space to body space
	private Quat _constraintToBody1;
	private Quat _constraintToBody2;

	// Limits
	private float _normalHalfConeAngle;
	private float _planeHalfConeAngle;
	private float _twistMinAngle;
	private float _twistMaxAngle;

	// Friction
	private float _maxFrictionTorque;

	// Motor controls
	private MotorSettings _swingMotorSettings;
	private MotorSettings _twistMotorSettings;
	private MotorState _swingMotorState = MotorState.Off;
	private MotorState _twistMotorState = MotorState.Off;
	private Vec3 _targetAngularVelocity = Vec3.Zero();
	private Quat _targetOrientation = Quat.Identity();

	// RUN TIME PROPERTIES FOLLOW

	// Port: the C++ members are arrays inside the constraint. Storage_3 keeps them inline, and these accessors index it without the
	// inline array indexer (a call to AsSpan and InlineArrayFirstElementRef under Native AOT) and without a bounds check; i is 0 to 2.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private ref AngleConstraintPart MotorPart(int index) => ref Unsafe.Add(ref Unsafe.As<Storage_3<AngleConstraintPart>, AngleConstraintPart>(ref _motorConstraintPart), index);

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private Span<AngleConstraintPart> MotorParts() => MemoryMarshal.CreateSpan(ref MotorPart(0), 3);

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private ref Vec3 MotorAxis(int index) => ref Unsafe.Add(ref Unsafe.As<Storage_3<Vec3>, Vec3>(ref _worldSpaceMotorAxis), index);

	// Rotation axis for motor constraint parts
	// Port: inline storage (Storage_3 holds the elements inside the constraint), as the C++ array member does; a managed array is a second object with bounds checks and a cache line apart.
	private Storage_3<Vec3> _worldSpaceMotorAxis;

	// The constraint parts
	private PointConstraintPart _pointConstraintPart = new();
	private SwingTwistConstraintPart _swingTwistConstraintPart = new();
	private Storage_3<AngleConstraintPart> _motorConstraintPart;
}
