// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

// using namespace literals;

/// <summary>
/// Distance constraint settings, used to create a distance constraint
/// </summary>
public sealed class DistanceConstraintSettings : TwoBodyConstraintSettings
{
	// See: ConstraintSettings::SaveBinaryState
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(mSpace);
		stream.Write(mPoint1);
		stream.Write(mPoint2);
		stream.Write(mMinDistance);
		stream.Write(mMaxDistance);
		mLimitsSpringSettings.SaveBinaryState(stream);
	}

	/// <summary>
	/// Create an instance of this constraint
	/// </summary>
	public override TwoBodyConstraint Create(Body body1, Body body2) => new DistanceConstraint(body1, body2, this);

	/// <summary>
	/// This determines in which space the constraint is setup, all properties below should be in the specified space
	/// </summary>
	[Serialize(0)]
	public EConstraintSpace mSpace = EConstraintSpace.WorldSpace;

	/// <summary>
	/// Body 1 constraint reference frame (space determined by mSpace).
	/// Constraint will keep mPoint1 (a point on body 1) and mPoint2 (a point on body 2) at the same distance.
	/// Note that this constraint can be used as a cheap PointConstraint by setting mPoint1 = mPoint2 (but this removes only 1 degree of freedom instead of 3).
	/// </summary>
	[Serialize(1)]
	public RVec3 mPoint1 = RVec3.sZero();

	/// <summary>
	/// Body 2 constraint reference frame (space determined by mSpace)
	/// </summary>
	[Serialize(2)]
	public RVec3 mPoint2 = RVec3.sZero();

	/// <summary>
	/// Ability to override the distance range at which the two points are kept apart. If the value is negative, it will be replaced by the distance between mPoint1 and mPoint2 (works only if mSpace is world space).
	/// </summary>
	[Serialize(3)]
	public float mMinDistance = -1.0f;
	[Serialize(4)]
	public float mMaxDistance = -1.0f;

	/// <summary>
	/// When enabled, this makes the limits soft. When the constraint exceeds the limits, a spring force will pull it back.
	/// </summary>
	// Renaming attributes to stay compatible with old versions of the library
	[SerializeMember(5, nameof(SpringSettings.mMode), "mSpringMode"), SerializeMember(6, nameof(SpringSettings.mFrequency), "mFrequency"), SerializeMember(7, nameof(SpringSettings.mDamping), "mDamping")]
	public SpringSettings mLimitsSpringSettings;

	// See: ConstraintSettings::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mSpace);
		stream.Read(ref mPoint1);
		stream.Read(ref mPoint2);
		stream.Read(ref mMinDistance);
		stream.Read(ref mMaxDistance);
		mLimitsSpringSettings.RestoreBinaryState(stream);
	}
}

/// <summary>
/// This constraint is a stiff spring that holds 2 points at a fixed distance from each other
/// </summary>
public sealed class DistanceConstraint : TwoBodyConstraint
{
	/// <summary>
	/// Construct distance constraint
	/// </summary>
	public DistanceConstraint(Body body1, Body body2, DistanceConstraintSettings settings) : base(body1, body2, settings)
	{
		_minDistance = settings.mMinDistance;
		_maxDistance = settings.mMaxDistance;

		if (settings.mSpace == EConstraintSpace.WorldSpace)
		{
			// If all properties were specified in world space, take them to local space now
			_localSpacePosition1 = (Vec3)(body1.GetInverseCenterOfMassTransform() * settings.mPoint1);
			_localSpacePosition2 = (Vec3)(body2.GetInverseCenterOfMassTransform() * settings.mPoint2);
			_worldSpacePosition1 = settings.mPoint1;
			_worldSpacePosition2 = settings.mPoint2;
		}
		else
		{
			// If properties were specified in local space, we need to calculate world space positions
			_localSpacePosition1 = (Vec3)settings.mPoint1;
			_localSpacePosition2 = (Vec3)settings.mPoint2;
			_worldSpacePosition1 = body1.GetCenterOfMassTransform() * settings.mPoint1;
			_worldSpacePosition2 = body2.GetCenterOfMassTransform() * settings.mPoint2;
		}

		// Store distance we want to keep between the world space points
		float distance = ((Vec3)(_worldSpacePosition2 - _worldSpacePosition1)).Length();
		float minDistance, maxDistance;
		if (_minDistance < 0.0f && _maxDistance < 0.0f)
		{
			minDistance = maxDistance = distance;
		}
		else
		{
			minDistance = _minDistance < 0.0f ? (_maxDistance < distance ? _maxDistance : distance) : _minDistance;
			maxDistance = _maxDistance < 0.0f ? (distance < _minDistance ? _minDistance : distance) : _maxDistance;
		}
		SetDistance(minDistance, maxDistance);

		// Most likely gravity is going to tear us apart (this is only used when the distance between the points = 0)
		_worldSpaceNormal = Vec3.sAxisY();

		// Store spring settings
		SetLimitsSpringSettings(settings.mLimitsSpringSettings);
	}

	// Generic interface of a constraint
	public override EConstraintSubType GetSubType() => EConstraintSubType.Distance;

	public override void NotifyShapeChanged(in BodyID bodyID, Vec3Arg deltaCOM)
	{
		if (mBody1.GetID() == bodyID)
			_localSpacePosition1 -= deltaCOM;
		else if (mBody2.GetID() == bodyID)
			_localSpacePosition2 -= deltaCOM;
	}

	public override void SetupVelocityConstraint(float deltaTime) => CalculateConstraintProperties(deltaTime);

	public override void ResetWarmStart() => _axisConstraint.Deactivate();

	public override void WarmStartVelocityConstraint(float warmStartImpulseRatio) => _axisConstraint.WarmStart(mBody1, mBody2, _worldSpaceNormal, warmStartImpulseRatio);

	public override bool SolveVelocityConstraint(float deltaTime)
	{
		if (_axisConstraint.IsActive())
			return _axisConstraint.SolveVelocityConstraint(mBody1, mBody2, _worldSpaceNormal, _minLambda, _maxLambda);
		else
			return false;
	}

	public override bool SolvePositionConstraint(float deltaTime, float baumgarte)
	{
		if (_limitsSpringSettings.mFrequency <= 0.0f) // When the spring is active, we don't need to solve the position constraint
		{
			float distance = ((Vec3)(_worldSpacePosition2 - _worldSpacePosition1)).Dot(_worldSpaceNormal);

			// Calculate position error
			float positionError = 0.0f;
			if (distance < _minDistance)
				positionError = distance - _minDistance;
			else if (distance > _maxDistance)
				positionError = distance - _maxDistance;

			if (positionError != 0.0f)
			{
				// Update constraint properties (bodies may have moved)
				CalculateConstraintProperties(deltaTime);

				return _axisConstraint.SolvePositionConstraint(mBody1, mBody2, _worldSpaceNormal, positionError, baumgarte);
			}
		}

		return false;
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer renderer)
	{
		// Draw constraint
		Vec3 delta = (Vec3)(_worldSpacePosition2 - _worldSpacePosition1);
		float len = delta.Length();
		if (len < _minDistance)
		{
			RVec3 realEndPos = _worldSpacePosition1 + (len > 0.0f ? delta * _minDistance / len : new Vec3(0, len, 0));
			renderer.DrawLine(_worldSpacePosition1, _worldSpacePosition2, Color.sGreen);
			renderer.DrawLine(_worldSpacePosition2, realEndPos, Color.sYellow);
		}
		else if (len > _maxDistance)
		{
			RVec3 realEndPos = _worldSpacePosition1 + (len > 0.0f ? delta * _maxDistance / len : new Vec3(0, len, 0));
			renderer.DrawLine(_worldSpacePosition1, realEndPos, Color.sGreen);
			renderer.DrawLine(realEndPos, _worldSpacePosition2, Color.sRed);
		}
		else
			renderer.DrawLine(_worldSpacePosition1, _worldSpacePosition2, Color.sGreen);

		// Draw constraint end points
		renderer.DrawMarker(_worldSpacePosition1, Color.sWhite, 0.1f);
		renderer.DrawMarker(_worldSpacePosition2, Color.sWhite, 0.1f);

		// Draw current length
		renderer.DrawText3D((Real)0.5 * (_worldSpacePosition1 + _worldSpacePosition2), string.Create(CultureInfo.InvariantCulture, $"{(double)len:F2}"));
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		_axisConstraint.SaveState(stream);
		stream.Write(_worldSpaceNormal); // When distance = 0, the normal is used from last frame so we need to store it
	}

	public override void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		_axisConstraint.RestoreState(stream);
		stream.Read(ref _worldSpaceNormal);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		DistanceConstraintSettings settings = new();
		ToConstraintSettings(settings);
		settings.mSpace = EConstraintSpace.LocalToBodyCOM;
		settings.mPoint1 = (RVec3)_localSpacePosition1;
		settings.mPoint2 = (RVec3)_localSpacePosition2;
		settings.mMinDistance = _minDistance;
		settings.mMaxDistance = _maxDistance;
		settings.mLimitsSpringSettings = _limitsSpringSettings;
		return settings;
	}

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix() => Mat44.sTranslation(_localSpacePosition1);

	public override Mat44 GetConstraintToBody2Matrix() => Mat44.sTranslation(_localSpacePosition2); // Note: Incorrect rotation as we don't track the original rotation difference, should not matter though as the constraint is not limiting rotation.

	/// <summary>
	/// Update the minimum and maximum distance for the constraint
	/// </summary>
	public void SetDistance(float minDistance, float maxDistance)
	{
		JPH.Assert(minDistance <= maxDistance);
		_minDistance = minDistance;
		_maxDistance = maxDistance;
	}

	public float GetMinDistance() => _minDistance;

	public float GetMaxDistance() => _maxDistance;

	/// <summary>
	/// Update the limits spring settings
	/// </summary>
	// const SpringSettings & GetLimitsSpringSettings() const { return mLimitsSpringSettings; }
	public ref SpringSettings GetLimitsSpringSettings() => ref _limitsSpringSettings;

	public void SetLimitsSpringSettings(in SpringSettings limitsSpringSettings) => _limitsSpringSettings = limitsSpringSettings;

	/// <summary>
	/// @name Get Lagrange multiplier from last physics update (the linear impulse applied to satisfy the constraint)
	/// </summary>
	public float GetTotalLambdaPosition() => _axisConstraint.GetTotalLambda();

	// Internal helper function to calculate the values below
	private void CalculateConstraintProperties(float deltaTime)
	{
		// Update world space positions (the bodies may have moved)
		_worldSpacePosition1 = mBody1.GetCenterOfMassTransform() * _localSpacePosition1;
		_worldSpacePosition2 = mBody2.GetCenterOfMassTransform() * _localSpacePosition2;

		// Calculate world space normal
		Vec3 delta = (Vec3)(_worldSpacePosition2 - _worldSpacePosition1);
		float deltaLen = delta.Length();
		if (deltaLen > 0.0f)
			_worldSpaceNormal = delta / deltaLen;

		// Calculate points relative to body
		// r1 + u = (p1 - x1) + (p2 - p1) = p2 - x1
		Vec3 r1PlusU = (Vec3)(_worldSpacePosition2 - mBody1.GetCenterOfMassPosition());
		Vec3 r2 = (Vec3)(_worldSpacePosition2 - mBody2.GetCenterOfMassPosition());

		if (_minDistance == _maxDistance)
		{
			_axisConstraint.CalculateConstraintPropertiesWithSettingsForLimit(deltaTime, mBody1, r1PlusU, mBody2, r2, _worldSpaceNormal, 0.0f, deltaLen - _minDistance, _limitsSpringSettings);

			// Single distance, allow constraint forces in both directions
			_minLambda = -FLT_MAX;
			_maxLambda = FLT_MAX;
		}
		else if (deltaLen <= _minDistance)
		{
			_axisConstraint.CalculateConstraintPropertiesWithSettingsForLimit(deltaTime, mBody1, r1PlusU, mBody2, r2, _worldSpaceNormal, 0.0f, deltaLen - _minDistance, _limitsSpringSettings);

			// Allow constraint forces to make distance bigger only
			_minLambda = 0;
			_maxLambda = FLT_MAX;
		}
		else if (deltaLen >= _maxDistance)
		{
			_axisConstraint.CalculateConstraintPropertiesWithSettingsForLimit(deltaTime, mBody1, r1PlusU, mBody2, r2, _worldSpaceNormal, 0.0f, deltaLen - _maxDistance, _limitsSpringSettings);

			// Allow constraint forces to make distance smaller only
			_minLambda = -FLT_MAX;
			_maxLambda = 0;
		}
		else
			_axisConstraint.Deactivate();
	}

	// CONFIGURATION PROPERTIES FOLLOW

	// Local space constraint positions
	private Vec3 _localSpacePosition1;
	private Vec3 _localSpacePosition2;

	// Min/max distance that must be kept between the world space points
	private float _minDistance;
	private float _maxDistance;

	// Soft constraint limits
	private SpringSettings _limitsSpringSettings;

	// RUN TIME PROPERTIES FOLLOW

	// World space positions and normal
	private RVec3 _worldSpacePosition1;
	private RVec3 _worldSpacePosition2;
	private Vec3 _worldSpaceNormal;

	// Depending on if the distance < min or distance > max we can apply forces to prevent further violations
	private float _minLambda;
	private float _maxLambda;

	// The constraint part
	private AxisConstraintPart _axisConstraint;
}
