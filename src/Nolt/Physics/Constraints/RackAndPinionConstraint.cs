// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Rack and pinion constraint (slider &amp; gear) settings
/// </summary>
public sealed class RackAndPinionConstraintSettings : TwoBodyConstraintSettings
{
	// See: ConstraintSettings.SaveBinaryState
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(Space);
		stream.Write(HingeAxis);
		stream.Write(SliderAxis);
		stream.Write(Ratio);
	}

	/// <summary>
	/// Create an instance of this constraint.
	/// Body1 should be the pinion (gear) and body 2 the rack (slider).
	/// </summary>
	public override TwoBodyConstraint Create(Body body1, Body body2) => new RackAndPinionConstraint(body1, body2, this);

	/// <summary>
	/// Defines the ratio between the rotation of the pinion and the translation of the rack.
	/// The ratio is defined as: PinionRotation(t) = ratio * RackTranslation(t)
	/// </summary>
	/// <param name="numTeethRack">Number of teeth that the rack has</param>
	/// <param name="rackLength">Length of the rack</param>
	/// <param name="numTeethPinion">Number of teeth the pinion has</param>
	public void SetRatio(int numTeethRack, float rackLength, int numTeethPinion) => Ratio = 2.0f * JPH_PI * numTeethRack / (rackLength * numTeethPinion);

	/// <summary>
	/// This determines in which space the constraint is setup, all properties below should be in the specified space
	/// </summary>
	[Serialize(0, "mSpace")]
	public ConstraintSpace Space = ConstraintSpace.WorldSpace;

	/// <summary>
	/// Body 1 (pinion) constraint reference frame (space determined by Space).
	/// </summary>
	[Serialize(1, "mHingeAxis")]
	public Vec3 HingeAxis = Vec3.AxisX();

	/// <summary>
	/// Body 2 (rack) constraint reference frame (space determined by Space)
	/// </summary>
	[Serialize(2, "mSliderAxis")]
	public Vec3 SliderAxis = Vec3.AxisX();

	/// <summary>
	/// Ratio between the rack and pinion, see SetRatio.
	/// </summary>
	[Serialize(3, "mRatio")]
	public float Ratio = 1.0f;

	// See: ConstraintSettings.RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref Space);
		stream.Read(ref HingeAxis);
		stream.Read(ref SliderAxis);
		stream.Read(ref Ratio);
	}
}

/// <summary>
/// A rack and pinion constraint constrains the rotation of body1 to the translation of body 2.
/// Note that this constraint needs to be used in conjunction with a hinge constraint for body 1 and a slider constraint for body 2.
/// </summary>
public sealed class RackAndPinionConstraint : TwoBodyConstraint
{
	/// <summary>
	/// Construct gear constraint
	/// </summary>
	public RackAndPinionConstraint(Body body1, Body body2, RackAndPinionConstraintSettings settings) : base(body1, body2, settings)
	{
		_localSpaceHingeAxis = settings.HingeAxis;
		_localSpaceSliderAxis = settings.SliderAxis;
		_ratio = settings.Ratio;

		if (settings.Space == ConstraintSpace.WorldSpace)
		{
			// If all properties were specified in world space, take them to local space now
			_localSpaceHingeAxis = body1.GetInverseCenterOfMassTransform().Multiply3x3(_localSpaceHingeAxis).Normalized();
			_localSpaceSliderAxis = body2.GetInverseCenterOfMassTransform().Multiply3x3(_localSpaceSliderAxis).Normalized();
		}
	}

	// Generic interface of a constraint
	public override ConstraintSubType GetSubType() => ConstraintSubType.RackAndPinion;

	public override void NotifyShapeChanged(in BodyID bodyID, Vec3 deltaCOM)
	{
		/* Nothing */
	}

	public override void SetupVelocityConstraint(float deltaTime)
	{
		// Calculate constraint properties that are constant while bodies don't move
		Mat44 rotation1 = Mat44.Rotation(Body1.GetRotation());
		Mat44 rotation2 = Mat44.Rotation(Body2.GetRotation());
		CalculateConstraintProperties(rotation1, rotation2);
	}

	public override void ResetWarmStart() => _rackAndPinionConstraintPart.Deactivate();

	public override void WarmStartVelocityConstraint(float warmStartImpulseRatio) =>
		// Warm starting: Apply previous frame impulse
		_rackAndPinionConstraintPart.WarmStart(Body1, Body2, warmStartImpulseRatio);

	public override bool SolveVelocityConstraint(float deltaTime) => _rackAndPinionConstraintPart.SolveVelocityConstraint(Body1, _worldSpaceHingeAxis, Body2, _worldSpaceSliderAxis, _ratio);

	public override bool SolvePositionConstraint(float deltaTime, float baumgarte)
	{
		if (_rackConstraint == null || _pinionConstraint == null)
			return false;

		float rotation;
		if (_pinionConstraint.GetSubType() == ConstraintSubType.Hinge)
		{
			rotation = ((HingeConstraint)_pinionConstraint).GetCurrentAngle();
		}
		else
		{
			JPH.Assert(false, "Unsupported");
			return false;
		}

		float translation;
		if (_rackConstraint.GetSubType() == ConstraintSubType.Slider)
		{
			translation = ((SliderConstraint)_rackConstraint).GetCurrentPosition();
		}
		else
		{
			JPH.Assert(false, "Unsupported");
			return false;
		}

		float error = CenterAngleAroundZero((rotation - _ratio * translation) % (2.0f * JPH_PI));
		if (error == 0.0f)
			return false;

		Mat44 rotation1 = Mat44.Rotation(Body1.GetRotation());
		Mat44 rotation2 = Mat44.Rotation(Body2.GetRotation());
		CalculateConstraintProperties(rotation1, rotation2);
		return _rackAndPinionConstraintPart.SolvePositionConstraint(Body1, Body2, error, baumgarte);
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer renderer)
	{
		RMat44 transform1 = Body1.GetCenterOfMassTransform();
		RMat44 transform2 = Body2.GetCenterOfMassTransform();

		// Draw constraint axis
		renderer.DrawArrow(transform1.GetTranslation(), transform1 * _localSpaceHingeAxis, Color.Green, 0.01f);
		renderer.DrawArrow(transform2.GetTranslation(), transform2 * _localSpaceSliderAxis, Color.Blue, 0.01f);
	}

#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		_rackAndPinionConstraintPart.SaveState(stream);
	}

	public override void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		_rackAndPinionConstraintPart.RestoreState(stream);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		RackAndPinionConstraintSettings settings = new();
		ToConstraintSettings(settings);
		settings.Space = ConstraintSpace.LocalToBodyCOM;
		settings.HingeAxis = _localSpaceHingeAxis;
		settings.SliderAxis = _localSpaceSliderAxis;
		settings.Ratio = _ratio;
		return settings;
	}

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix()
	{
		Vec3 perp = _localSpaceHingeAxis.GetNormalizedPerpendicular();
		return new Mat44(new Vec4(_localSpaceHingeAxis, 0), new Vec4(perp, 0), new Vec4(_localSpaceHingeAxis.Cross(perp), 0), new Vec4(0, 0, 0, 1));
	}

	public override Mat44 GetConstraintToBody2Matrix()
	{
		Vec3 perp = _localSpaceSliderAxis.GetNormalizedPerpendicular();
		return new Mat44(new Vec4(_localSpaceSliderAxis, 0), new Vec4(perp, 0), new Vec4(_localSpaceSliderAxis.Cross(perp), 0), new Vec4(0, 0, 0, 1));
	}

	/// <summary>
	/// The constraints that constrain the rack and pinion (a slider and a hinge), optional and used to calculate the position error and fix numerical drift.
	/// </summary>
	public void SetConstraints(Constraint pinion, Constraint rack)
	{
		_pinionConstraint = pinion;
		_rackConstraint = rack;
	}

	/// <summary>
	/// Get Lagrange multiplier from last physics update (the linear/angular impulse applied to satisfy the constraint)
	/// </summary>
	public float GetTotalLambda() => _rackAndPinionConstraintPart.TotalLambda;

	// Internal helper function to calculate the values below
	private void CalculateConstraintProperties(Mat44 rotation1, Mat44 rotation2)
	{
		// Calculate world space normals
		_worldSpaceHingeAxis = rotation1 * _localSpaceHingeAxis;
		_worldSpaceSliderAxis = rotation2 * _localSpaceSliderAxis;

		_rackAndPinionConstraintPart.CalculateConstraintProperties(Body1, _worldSpaceHingeAxis, Body2, _worldSpaceSliderAxis, _ratio);
	}

	// CONFIGURATION PROPERTIES FOLLOW

	// Local space hinge axis
	private Vec3 _localSpaceHingeAxis;

	// Local space sliding direction
	private Vec3 _localSpaceSliderAxis;

	// Ratio between rack and pinion
	private readonly float _ratio;

	// The constraints that constrain the rack and pinion (a slider and a hinge), optional and used to calculate the position error and fix numerical drift.
	private Constraint _pinionConstraint;
	private Constraint _rackConstraint;

	// RUN TIME PROPERTIES FOLLOW

	// World space hinge axis
	private Vec3 _worldSpaceHingeAxis;

	// World space sliding direction
	private Vec3 _worldSpaceSliderAxis;

	// The constraint parts
	private RackAndPinionConstraintPart _rackAndPinionConstraintPart;
}
