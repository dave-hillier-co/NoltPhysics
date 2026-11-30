// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

// using namespace literals;

/// <summary>
/// Pulley constraint settings, used to create a pulley constraint.
/// A pulley connects two bodies via two fixed world points to each other similar to a distance constraint.
/// We define Length1 = |BodyPoint1 - FixedPoint1| where Body1 is a point on body 1 in world space and FixedPoint1 a fixed point in world space
/// Length2 = |BodyPoint2 - FixedPoint2|
/// The constraint keeps the two line segments constrained so that
/// MinDistance &lt;= Length1 + Ratio * Length2 &lt;= MaxDistance
/// </summary>
public sealed class PulleyConstraintSettings : TwoBodyConstraintSettings
{
	// See: ConstraintSettings::SaveBinaryState
	// virtual void SaveBinaryState(StreamOut &inStream) const override;
	// void PulleyConstraintSettings::SaveBinaryState(StreamOut &inStream) const
	// {
	// 	ConstraintSettings::SaveBinaryState(inStream);
	//
	// 	inStream.Write(mSpace);
	// 	inStream.Write(mBodyPoint1);
	// 	inStream.Write(mFixedPoint1);
	// 	inStream.Write(mBodyPoint2);
	// 	inStream.Write(mFixedPoint2);
	// 	inStream.Write(mRatio);
	// 	inStream.Write(mMinLength);
	// 	inStream.Write(mMaxLength);
	// }

	/// <summary>
	/// Create an instance of this constraint
	/// </summary>
	public override TwoBodyConstraint Create(Body body1, Body body2) => new PulleyConstraint(body1, body2, this);

	/// <summary>
	/// This determines in which space the constraint is setup, specified properties below should be in the specified space
	/// </summary>
	[Serialize(0, "mSpace")]
	public ConstraintSpace Space = ConstraintSpace.WorldSpace;

	/// <summary>
	/// Body 1 constraint attachment point (space determined by mSpace).
	/// </summary>
	[Serialize(1, "mBodyPoint1")]
	public RVec3 BodyPoint1 = RVec3.Zero();

	/// <summary>
	/// Fixed world point to which body 1 is connected (always world space)
	/// </summary>
	[Serialize(2, "mFixedPoint1")]
	public RVec3 FixedPoint1 = RVec3.Zero();

	/// <summary>
	/// Body 2 constraint attachment point (space determined by mSpace)
	/// </summary>
	[Serialize(3, "mBodyPoint2")]
	public RVec3 BodyPoint2 = RVec3.Zero();

	/// <summary>
	/// Fixed world point to which body 2 is connected (always world space)
	/// </summary>
	[Serialize(4, "mFixedPoint2")]
	public RVec3 FixedPoint2 = RVec3.Zero();

	/// <summary>
	/// Ratio between the two line segments (see formula above), can be used to create a block and tackle
	/// </summary>
	[Serialize(5, "mRatio")]
	public float Ratio = 1.0f;

	/// <summary>
	/// The minimum length of the line segments (see formula above), use -1 to calculate the length based on the positions of the objects when the constraint is created.
	/// </summary>
	[Serialize(6, "mMinLength")]
	public float MinLength = 0.0f;

	/// <summary>
	/// The maximum length of the line segments (see formula above), use -1 to calculate the length based on the positions of the objects when the constraint is created.
	/// </summary>
	[Serialize(7, "mMaxLength")]
	public float MaxLength = -1.0f;

	// See: ConstraintSettings::RestoreBinaryState
	// protected override void RestoreBinaryState(StreamIn &inStream);
	// void PulleyConstraintSettings::RestoreBinaryState(StreamIn &inStream)
	// {
	// 	ConstraintSettings::RestoreBinaryState(inStream);
	//
	// 	inStream.Read(mSpace);
	// 	inStream.Read(mBodyPoint1);
	// 	inStream.Read(mFixedPoint1);
	// 	inStream.Read(mBodyPoint2);
	// 	inStream.Read(mFixedPoint2);
	// 	inStream.Read(mRatio);
	// 	inStream.Read(mMinLength);
	// 	inStream.Read(mMaxLength);
	// }
}

/// <summary>
/// A pulley constraint.
/// </summary>
public sealed class PulleyConstraint : TwoBodyConstraint
{
	/// <summary>
	/// Construct pulley constraint
	/// </summary>
	public PulleyConstraint(Body body1, Body body2, PulleyConstraintSettings settings) : base(body1, body2, settings)
	{
		_fixedPosition1 = settings.FixedPoint1;
		_fixedPosition2 = settings.FixedPoint2;
		_ratio = settings.Ratio;
		_minLength = settings.MinLength;
		_maxLength = settings.MaxLength;

		if (settings.Space == ConstraintSpace.WorldSpace)
		{
			// If all properties were specified in world space, take them to local space now
			_localSpacePosition1 = (Vec3)(body1.GetInverseCenterOfMassTransform() * settings.BodyPoint1);
			_localSpacePosition2 = (Vec3)(body2.GetInverseCenterOfMassTransform() * settings.BodyPoint2);
			_worldSpacePosition1 = settings.BodyPoint1;
			_worldSpacePosition2 = settings.BodyPoint2;
		}
		else
		{
			// If properties were specified in local space, we need to calculate world space positions
			_localSpacePosition1 = (Vec3)settings.BodyPoint1;
			_localSpacePosition2 = (Vec3)settings.BodyPoint2;
			_worldSpacePosition1 = body1.GetCenterOfMassTransform() * settings.BodyPoint1;
			_worldSpacePosition2 = body2.GetCenterOfMassTransform() * settings.BodyPoint2;
		}

		// Calculate min/max length if it was not provided
		float currentLength = GetCurrentLength();
		if (_minLength < 0.0f)
			_minLength = currentLength;
		if (_maxLength < 0.0f)
			_maxLength = currentLength;

		// Initialize the normals to a likely valid axis in case the fixed points overlap with the attachment points (most likely the fixed points are above both bodies)
		_worldSpaceNormal1 = _worldSpaceNormal2 = -Vec3.AxisY();
	}

	// Generic interface of a constraint
	public override ConstraintSubType GetSubType() => ConstraintSubType.Pulley;

	public override void NotifyShapeChanged(in BodyID bodyID, Vec3 deltaCOM)
	{
		if (Body1.GetID() == bodyID)
			_localSpacePosition1 -= deltaCOM;
		else if (Body2.GetID() == bodyID)
			_localSpacePosition2 -= deltaCOM;
	}

	public override void SetupVelocityConstraint(float deltaTime)
	{
		// Determine if the constraint is active
		float currentLength = CalculatePositionsNormalsAndLength();
		bool minLengthViolation = currentLength <= _minLength;
		bool maxLengthViolation = currentLength >= _maxLength;
		if (minLengthViolation || maxLengthViolation)
		{
			// Determine max lambda based on if the length is too big or small
			_minLambda = maxLengthViolation? -FLT_MAX : 0.0f;
			_maxLambda = minLengthViolation? FLT_MAX : 0.0f;

			CalculateConstraintProperties();
		}
		else
			_independentAxisConstraintPart.Deactivate();
	}

	public override void ResetWarmStart() => _independentAxisConstraintPart.Deactivate();

	public override void WarmStartVelocityConstraint(float warmStartImpulseRatio) => _independentAxisConstraintPart.WarmStart(ref Body1, ref Body2, _worldSpaceNormal1, _worldSpaceNormal2, _ratio, warmStartImpulseRatio);

	public override bool SolveVelocityConstraint(float deltaTime)
	{
		if (_independentAxisConstraintPart.IsActive())
			return _independentAxisConstraintPart.SolveVelocityConstraint(ref Body1, ref Body2, _worldSpaceNormal1, _worldSpaceNormal2, _ratio, _minLambda, _maxLambda);
		else
			return false;
	}

	public override bool SolvePositionConstraint(float deltaTime, float baumgarte)
	{
		// Calculate new length (bodies may have changed)
		float currentLength = CalculatePositionsNormalsAndLength();

		float positionError = 0.0f;
		if (currentLength < _minLength)
			positionError = currentLength - _minLength;
		else if (currentLength > _maxLength)
			positionError = currentLength - _maxLength;

		if (positionError != 0.0f)
		{
			// Update constraint properties (bodies may have moved)
			CalculateConstraintProperties();

			return _independentAxisConstraintPart.SolvePositionConstraint(ref Body1, ref Body2, _worldSpaceNormal1, _worldSpaceNormal2, _ratio, positionError, baumgarte);
		}

		return false;
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer renderer)
	{
		// Color according to length vs min/max length
		float currentLength = GetCurrentLength();
		Color color = Color.Green;
		if (currentLength < _minLength)
			color = Color.Yellow;
		else if (currentLength > _maxLength)
			color = Color.Red;

		// Draw constraint
		renderer.DrawLine(_worldSpacePosition1, _fixedPosition1, color);
		renderer.DrawLine(_fixedPosition1, _fixedPosition2, color);
		renderer.DrawLine(_fixedPosition2, _worldSpacePosition2, color);

		// Draw current length
		renderer.DrawText3D((Real)0.5 * (_fixedPosition1 + _fixedPosition2), string.Create(CultureInfo.InvariantCulture, $"{(double)currentLength:F2}")); // 0.5_r
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		_independentAxisConstraintPart.SaveState(stream);
		stream.Write(_worldSpaceNormal1); // When distance to fixed point = 0, the normal is used from last frame so we need to store it
		stream.Write(_worldSpaceNormal2);
	}

	public override void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		_independentAxisConstraintPart.RestoreState(stream);
		stream.Read(ref _worldSpaceNormal1);
		stream.Read(ref _worldSpaceNormal2);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		PulleyConstraintSettings settings = new();
		ToConstraintSettings(settings);
		settings.Space = ConstraintSpace.LocalToBodyCOM;
		settings.BodyPoint1 = (RVec3)_localSpacePosition1;
		settings.FixedPoint1 = _fixedPosition1;
		settings.BodyPoint2 = (RVec3)_localSpacePosition2;
		settings.FixedPoint2 = _fixedPosition2;
		settings.Ratio = _ratio;
		settings.MinLength = _minLength;
		settings.MaxLength = _maxLength;
		return settings;
	}

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix() => Mat44.Translation(_localSpacePosition1);
	public override Mat44 GetConstraintToBody2Matrix() => Mat44.Translation(_localSpacePosition2);  // Note: Incorrect rotation as we don't track the original rotation difference, should not matter though as the constraint is not limiting rotation.

	/// <summary>
	/// Update the minimum and maximum length for the constraint
	/// </summary>
	public void SetLength(float minLength, float maxLength) { JPH.Assert(minLength >= 0.0f && minLength <= maxLength); _minLength = minLength; _maxLength = maxLength; }
	public float GetMinLength() => _minLength;
	public float GetMaxLength() => _maxLength;

	/// <summary>
	/// Get the current length of both segments (multiplied by the ratio for segment 2)
	/// </summary>
	public float GetCurrentLength() => ((Vec3)(_worldSpacePosition1 - _fixedPosition1)).Length() + _ratio * ((Vec3)(_worldSpacePosition2 - _fixedPosition2)).Length();

	/// <summary>
	/// @name Get Lagrange multiplier from last physics update (the linear impulse applied to satisfy the constraint)
	/// </summary>
	public float GetTotalLambdaPosition() => _independentAxisConstraintPart.GetTotalLambda();

	// Calculates world positions and normals and returns current length
	private float CalculatePositionsNormalsAndLength()
	{
		// Update world space positions (the bodies may have moved)
		_worldSpacePosition1 = Body1.GetCenterOfMassTransform() * _localSpacePosition1;
		_worldSpacePosition2 = Body2.GetCenterOfMassTransform() * _localSpacePosition2;

		// Calculate world space normals
		Vec3 delta1 = (Vec3)(_worldSpacePosition1 - _fixedPosition1);
		float delta1Len = delta1.Length();
		if (delta1Len > 0.0f)
			_worldSpaceNormal1 = delta1 / delta1Len;

		Vec3 delta2 = (Vec3)(_worldSpacePosition2 - _fixedPosition2);
		float delta2Len = delta2.Length();
		if (delta2Len > 0.0f)
			_worldSpaceNormal2 = delta2 / delta2Len;

		// Calculate length
		return delta1Len + _ratio * delta2Len;
	}

	// Internal helper function to calculate the values below
	private void CalculateConstraintProperties()
	{
		// Calculate attachment points relative to COM
		Vec3 r1 = (Vec3)(_worldSpacePosition1 - Body1.GetCenterOfMassPosition());
		Vec3 r2 = (Vec3)(_worldSpacePosition2 - Body2.GetCenterOfMassPosition());

		_independentAxisConstraintPart.CalculateConstraintProperties(Body1, Body2, r1, _worldSpaceNormal1, r2, _worldSpaceNormal2, _ratio);
	}

	// CONFIGURATION PROPERTIES FOLLOW

	// Local space constraint positions on the bodies
	private Vec3 _localSpacePosition1;
	private Vec3 _localSpacePosition2;

	// World space fixed positions
	private RVec3 _fixedPosition1;
	private RVec3 _fixedPosition2;

	/// <summary>
	/// Ratio between the two line segments
	/// </summary>
	private readonly float _ratio;

	// The minimum/maximum length of the line segments
	private float _minLength;
	private float _maxLength;

	// RUN TIME PROPERTIES FOLLOW

	// World space positions and normal
	private RVec3 _worldSpacePosition1;
	private RVec3 _worldSpacePosition2;
	private Vec3 _worldSpaceNormal1;
	private Vec3 _worldSpaceNormal2;

	// Depending on if the length < min or length > max we can apply forces to prevent further violations
	private float _minLambda;
	private float _maxLambda;

	// The constraint part
	private IndependentAxisConstraintPart _independentAxisConstraintPart;
}
