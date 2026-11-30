// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Fixed constraint settings, used to create a fixed constraint
/// </summary>
public sealed class FixedConstraintSettings : TwoBodyConstraintSettings
{
	// See: ConstraintSettings::SaveBinaryState
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(Space);
		stream.Write(AutoDetectPoint);
		stream.Write(Point1);
		stream.Write(AxisX1);
		stream.Write(AxisY1);
		stream.Write(Point2);
		stream.Write(AxisX2);
		stream.Write(AxisY2);
	}

	/// <summary>
	/// Create an instance of this constraint
	/// </summary>
	public override TwoBodyConstraint Create(Body body1, Body body2) => new FixedConstraint(body1, body2, this);

	/// <summary>
	/// This determines in which space the constraint is setup, all properties below should be in the specified space
	/// </summary>
	[Serialize(0, "mSpace")]
	public ConstraintSpace Space = ConstraintSpace.WorldSpace;

	/// <summary>
	/// When mSpace is WorldSpace mPoint1 and mPoint2 can be automatically calculated based on the positions of the bodies when the constraint is created (they will be fixated in their current relative position/orientation). Set this to false if you want to supply the attachment points yourself.
	/// </summary>
	[Serialize(1, "mAutoDetectPoint")]
	public bool AutoDetectPoint = false;

	/// <summary>
	/// Body 1 constraint reference frame (space determined by mSpace)
	/// </summary>
	[Serialize(2, "mPoint1")]
	public RVec3 Point1 = RVec3.Zero();
	[Serialize(3, "mAxisX1")]
	public Vec3 AxisX1 = Vec3.AxisX();
	[Serialize(4, "mAxisY1")]
	public Vec3 AxisY1 = Vec3.AxisY();

	/// <summary>
	/// Body 2 constraint reference frame (space determined by mSpace)
	/// </summary>
	[Serialize(5, "mPoint2")]
	public RVec3 Point2 = RVec3.Zero();
	[Serialize(6, "mAxisX2")]
	public Vec3 AxisX2 = Vec3.AxisX();
	[Serialize(7, "mAxisY2")]
	public Vec3 AxisY2 = Vec3.AxisY();

	// See: ConstraintSettings::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref Space);
		stream.Read(ref AutoDetectPoint);
		stream.Read(ref Point1);
		stream.Read(ref AxisX1);
		stream.Read(ref AxisY1);
		stream.Read(ref Point2);
		stream.Read(ref AxisX2);
		stream.Read(ref AxisY2);
	}
}

/// <summary>
/// A fixed constraint welds two bodies together removing all degrees of freedom between them.
/// This variant uses Euler angles for the rotation constraint.
/// </summary>
public sealed class FixedConstraint : TwoBodyConstraint
{
	/// <summary>
	/// Constructor
	/// </summary>
	public FixedConstraint(Body body1, Body body2, FixedConstraintSettings settings) :
		base(body1, body2, settings)
	{
		// Store inverse of initial rotation from body 1 to body 2 in body 1 space
		_invInitialOrientation = RotationEulerConstraintPart.GetInvInitialOrientationXY(settings.AxisX1, settings.AxisY1, settings.AxisX2, settings.AxisY2);

		if (settings.Space == ConstraintSpace.WorldSpace)
		{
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
						anchor = (invM1 * body1.GetCenterOfMassPosition() + invM2 * body2.GetCenterOfMassPosition()) / (invM1 + invM2);
					else
						anchor = body1.GetCenterOfMassPosition();
				}

				// Store local positions
				_localSpacePosition1 = (Vec3)(body1.GetInverseCenterOfMassTransform() * anchor);
				_localSpacePosition2 = (Vec3)(body2.GetInverseCenterOfMassTransform() * anchor);
			}
			else
			{
				// Store local positions
				_localSpacePosition1 = (Vec3)(body1.GetInverseCenterOfMassTransform() * settings.Point1);
				_localSpacePosition2 = (Vec3)(body2.GetInverseCenterOfMassTransform() * settings.Point2);
			}

			// Constraints were specified in world space, so we should have replaced c1 with q10^-1 c1 and c2 with q20^-1 c2
			// => r0^-1 = (q20^-1 c2) (q10^-1 c1)^1 = q20^-1 (c2 c1^-1) q10
			_invInitialOrientation = body2.GetRotation().Conjugated() * _invInitialOrientation * body1.GetRotation();
		}
		else
		{
			// Store local positions
			_localSpacePosition1 = (Vec3)settings.Point1;
			_localSpacePosition2 = (Vec3)settings.Point2;
		}
	}

	// Generic interface of a constraint
	public override ConstraintSubType GetSubType() => ConstraintSubType.Fixed;

	public override void NotifyShapeChanged(in BodyID bodyID, Vec3 deltaCOM)
	{
		if (Body1.GetID() == bodyID)
			_localSpacePosition1 -= deltaCOM;
		else if (Body2.GetID() == bodyID)
			_localSpacePosition2 -= deltaCOM;
	}

	public override void SetupVelocityConstraint(float deltaTime)
	{
		// Calculate constraint values that don't change when the bodies don't change position
		Mat44 rotation1 = Mat44.Rotation(Body1.GetRotation());
		Mat44 rotation2 = Mat44.Rotation(Body2.GetRotation());
		_rotationConstraintPart.CalculateConstraintProperties(Body1, rotation1, Body2, rotation2);
		_pointConstraintPart.CalculateConstraintProperties(Body1, rotation1, _localSpacePosition1, Body2, rotation2, _localSpacePosition2);
	}

	public override void ResetWarmStart()
	{
		_rotationConstraintPart.Deactivate();
		_pointConstraintPart.Deactivate();
	}

	public override void WarmStartVelocityConstraint(float warmStartImpulseRatio)
	{
		// Warm starting: Apply previous frame impulse
		_rotationConstraintPart.WarmStart(Body1, Body2, warmStartImpulseRatio);
		_pointConstraintPart.WarmStart(Body1, Body2, warmStartImpulseRatio);
	}

	public override bool SolveVelocityConstraint(float deltaTime)
	{
		// Solve rotation constraint
		bool rot = _rotationConstraintPart.SolveVelocityConstraint(Body1, Body2);

		// Solve position constraint
		bool pos = _pointConstraintPart.SolveVelocityConstraint(Body1, Body2);

		return rot || pos;
	}

	public override bool SolvePositionConstraint(float deltaTime, float baumgarte)
	{
		// Solve rotation constraint
		_rotationConstraintPart.CalculateConstraintProperties(Body1, Mat44.Rotation(Body1.GetRotation()), Body2, Mat44.Rotation(Body2.GetRotation()));
		bool rot = _rotationConstraintPart.SolvePositionConstraint(Body1, Body2, _invInitialOrientation, baumgarte);

		// Solve position constraint
		_pointConstraintPart.CalculateConstraintProperties(Body1, Mat44.Rotation(Body1.GetRotation()), _localSpacePosition1, Body2, Mat44.Rotation(Body2.GetRotation()), _localSpacePosition2);
		bool pos = _pointConstraintPart.SolvePositionConstraint(Body1, Body2, baumgarte);

		return rot || pos;
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer renderer)
	{
		RMat44 com1 = Body1.GetCenterOfMassTransform();
		RMat44 com2 = Body2.GetCenterOfMassTransform();

		RVec3 anchor1 = com1 * _localSpacePosition1;
		RVec3 anchor2 = com2 * _localSpacePosition2;

		// Draw constraint
		renderer.DrawLine(com1.GetTranslation(), anchor1, Color.Green);
		renderer.DrawLine(com2.GetTranslation(), anchor2, Color.Blue);
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		_rotationConstraintPart.SaveState(stream);
		_pointConstraintPart.SaveState(stream);
	}

	public override void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		_rotationConstraintPart.RestoreState(stream);
		_pointConstraintPart.RestoreState(stream);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		FixedConstraintSettings settings = new();
		ToConstraintSettings(settings);
		settings.Space = ConstraintSpace.LocalToBodyCOM;
		settings.Point1 = (RVec3)_localSpacePosition1;
		settings.AxisX1 = Vec3.AxisX();
		settings.AxisY1 = Vec3.AxisY();
		settings.Point2 = (RVec3)_localSpacePosition2;
		settings.AxisX2 = _invInitialOrientation.RotateAxisX();
		settings.AxisY2 = _invInitialOrientation.RotateAxisY();
		return settings;
	}

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix() => Mat44.Translation(_localSpacePosition1);
	public override Mat44 GetConstraintToBody2Matrix() => Mat44.RotationTranslation(_invInitialOrientation, _localSpacePosition2);

	/// <summary>
	/// @name Get Lagrange multiplier from last physics update (the linear/angular impulse applied to satisfy the constraint)
	/// </summary>
	public Vec3 GetTotalLambdaPosition() => _pointConstraintPart.GetTotalLambda();
	public Vec3 GetTotalLambdaRotation() => _rotationConstraintPart.GetTotalLambda();

	// CONFIGURATION PROPERTIES FOLLOW

	// Local space constraint positions
	private Vec3 _localSpacePosition1;
	private Vec3 _localSpacePosition2;

	// Inverse of initial rotation from body 1 to body 2 in body 1 space
	private Quat _invInitialOrientation;

	// RUN TIME PROPERTIES FOLLOW

	// The constraint parts
	private RotationEulerConstraintPart _rotationConstraintPart;
	private PointConstraintPart _pointConstraintPart;
}
