// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Gear constraint settings
/// </summary>
public sealed class GearConstraintSettings : TwoBodyConstraintSettings
{
	// See: ConstraintSettings.SaveBinaryState
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(Space);
		stream.Write(HingeAxis1);
		stream.Write(HingeAxis2);
		stream.Write(Ratio);
	}

	/// <summary>
	/// Create an instance of this constraint.
	/// </summary>
	public override TwoBodyConstraint Create(Body body1, Body body2) => new GearConstraint(body1, body2, this);

	/// <summary>
	/// Defines the ratio between the rotation of both gears
	/// The ratio is defined as: Gear1Rotation(t) = -ratio * Gear2Rotation(t)
	/// </summary>
	/// <param name="numTeethGear1">Number of teeth that body 1 has</param>
	/// <param name="numTeethGear2">Number of teeth that body 2 has</param>
	public void SetRatio(int numTeethGear1, int numTeethGear2) => Ratio = (float)numTeethGear2 / (float)numTeethGear1;

	/// <summary>
	/// This determines in which space the constraint is setup, all properties below should be in the specified space
	/// </summary>
	[Serialize(0, "mSpace")]
	public ConstraintSpace Space = ConstraintSpace.WorldSpace;

	/// <summary>
	/// Body 1 constraint reference frame (space determined by Space).
	/// </summary>
	[Serialize(1, "mHingeAxis1")]
	public Vec3 HingeAxis1 = Vec3.AxisX();

	/// <summary>
	/// Body 2 constraint reference frame (space determined by Space)
	/// </summary>
	[Serialize(2, "mHingeAxis2")]
	public Vec3 HingeAxis2 = Vec3.AxisX();

	/// <summary>
	/// Ratio between both gears, see SetRatio.
	/// </summary>
	[Serialize(3, "mRatio")]
	public float Ratio = 1.0f;

	// See: ConstraintSettings.RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref Space);
		stream.Read(ref HingeAxis1);
		stream.Read(ref HingeAxis2);
		stream.Read(ref Ratio);
	}
}

/// <summary>
/// A gear constraint constrains the rotation of body1 to the rotation of body 2 using a gear.
/// Note that this constraint needs to be used in conjunction with a two hinge constraints.
/// </summary>
public sealed class GearConstraint : TwoBodyConstraint
{
	/// <summary>
	/// Construct gear constraint
	/// </summary>
	public GearConstraint(Body body1, Body body2, GearConstraintSettings settings) : base(body1, body2, settings)
	{
		_localSpaceHingeAxis1 = settings.HingeAxis1;
		_localSpaceHingeAxis2 = settings.HingeAxis2;
		_ratio = settings.Ratio;

		if (settings.Space == ConstraintSpace.WorldSpace)
		{
			// If all properties were specified in world space, take them to local space now
			_localSpaceHingeAxis1 = body1.GetInverseCenterOfMassTransform().Multiply3x3(_localSpaceHingeAxis1).Normalized();
			_localSpaceHingeAxis2 = body2.GetInverseCenterOfMassTransform().Multiply3x3(_localSpaceHingeAxis2).Normalized();
		}
	}

	// Generic interface of a constraint
	public override ConstraintSubType GetSubType() => ConstraintSubType.Gear;

	public override void NotifyShapeChanged(in BodyID bodyID, Vec3 deltaCOM)
	{
		/* Do nothing */
	}

	public override void SetupVelocityConstraint(float deltaTime)
	{
		// Calculate constraint properties that are constant while bodies don't move
		Mat44 rotation1 = Mat44.Rotation(Body1.GetRotation());
		Mat44 rotation2 = Mat44.Rotation(Body2.GetRotation());
		CalculateConstraintProperties(rotation1, rotation2);
	}

	public override void ResetWarmStart() => _gearConstraintPart.Deactivate();

	public override void WarmStartVelocityConstraint(float warmStartImpulseRatio) =>
		// Warm starting: Apply previous frame impulse
		_gearConstraintPart.WarmStart(Body1, Body2, warmStartImpulseRatio);

	public override bool SolveVelocityConstraint(float deltaTime) => _gearConstraintPart.SolveVelocityConstraint(Body1, _worldSpaceHingeAxis1, Body2, _worldSpaceHingeAxis2, _ratio);

	public override bool SolvePositionConstraint(float deltaTime, float baumgarte)
	{
		if (_gear1Constraint == null || _gear2Constraint == null)
			return false;

		float gear1rot;
		if (_gear1Constraint.GetSubType() == ConstraintSubType.Hinge)
		{
			gear1rot = ((HingeConstraint)_gear1Constraint).GetCurrentAngle();
		}
		else
		{
			JPH.Assert(false, "Unsupported");
			return false;
		}

		float gear2rot;
		if (_gear2Constraint.GetSubType() == ConstraintSubType.Hinge)
		{
			gear2rot = ((HingeConstraint)_gear2Constraint).GetCurrentAngle();
		}
		else
		{
			JPH.Assert(false, "Unsupported");
			return false;
		}

		float error = CenterAngleAroundZero((gear1rot + _ratio * gear2rot) % (2.0f * JPH_PI));
		if (error == 0.0f)
			return false;

		Mat44 rotation1 = Mat44.Rotation(Body1.GetRotation());
		Mat44 rotation2 = Mat44.Rotation(Body2.GetRotation());
		CalculateConstraintProperties(rotation1, rotation2);
		return _gearConstraintPart.SolvePositionConstraint(Body1, Body2, error, baumgarte);
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer renderer)
	{
		RMat44 transform1 = Body1.GetCenterOfMassTransform();
		RMat44 transform2 = Body2.GetCenterOfMassTransform();

		// Draw constraint axis
		renderer.DrawArrow(transform1.GetTranslation(), transform1 * _localSpaceHingeAxis1, Color.Green, 0.01f);
		renderer.DrawArrow(transform2.GetTranslation(), transform2 * _localSpaceHingeAxis2, Color.Blue, 0.01f);
	}

#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		_gearConstraintPart.SaveState(stream);
	}

	public override void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		_gearConstraintPart.RestoreState(stream);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		GearConstraintSettings settings = new();
		ToConstraintSettings(settings);
		settings.Space = ConstraintSpace.LocalToBodyCOM;
		settings.HingeAxis1 = _localSpaceHingeAxis1;
		settings.HingeAxis2 = _localSpaceHingeAxis2;
		settings.Ratio = _ratio;
		return settings;
	}

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix()
	{
		Vec3 perp = _localSpaceHingeAxis1.GetNormalizedPerpendicular();
		return new Mat44(new Vec4(_localSpaceHingeAxis1, 0), new Vec4(perp, 0), new Vec4(_localSpaceHingeAxis1.Cross(perp), 0), new Vec4(0, 0, 0, 1));
	}

	public override Mat44 GetConstraintToBody2Matrix()
	{
		Vec3 perp = _localSpaceHingeAxis2.GetNormalizedPerpendicular();
		return new Mat44(new Vec4(_localSpaceHingeAxis2, 0), new Vec4(perp, 0), new Vec4(_localSpaceHingeAxis2.Cross(perp), 0), new Vec4(0, 0, 0, 1));
	}

	/// <summary>
	/// The constraints that constrain both gears (2 hinges), optional and used to calculate the rotation error and fix numerical drift.
	/// </summary>
	public void SetConstraints(Constraint gear1, Constraint gear2)
	{
		_gear1Constraint = gear1;
		_gear2Constraint = gear2;
	}

	/// <summary>
	/// Get Lagrange multiplier from last physics update (the angular impulse applied to satisfy the constraint)
	/// </summary>
	public float GetTotalLambda() => _gearConstraintPart.TotalLambda;

	// Internal helper function to calculate the values below
	private void CalculateConstraintProperties(Mat44 rotation1, Mat44 rotation2)
	{
		// Calculate world space normals
		_worldSpaceHingeAxis1 = rotation1 * _localSpaceHingeAxis1;
		_worldSpaceHingeAxis2 = rotation2 * _localSpaceHingeAxis2;

		_gearConstraintPart.CalculateConstraintProperties(Body1, _worldSpaceHingeAxis1, Body2, _worldSpaceHingeAxis2, _ratio);
	}

	// CONFIGURATION PROPERTIES FOLLOW

	// Local space hinge axis for body 1
	private Vec3 _localSpaceHingeAxis1 = new();

	// Local space hinge axis for body 2
	private Vec3 _localSpaceHingeAxis2 = new();

	// Ratio between gear 1 and 2
	private readonly float _ratio;

	// The constraints that constrain both gears (2 hinges), optional and used to calculate the rotation error and fix numerical drift.
	private Constraint _gear1Constraint;
	private Constraint _gear2Constraint;

	// RUN TIME PROPERTIES FOLLOW

	// World space hinge axis for body 1
	private Vec3 _worldSpaceHingeAxis1 = new();

	// World space hinge axis for body 2
	private Vec3 _worldSpaceHingeAxis2 = new();

	// The constraint parts
	private GearConstraintPart _gearConstraintPart = new();
}
