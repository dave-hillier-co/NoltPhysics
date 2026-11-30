// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Cone constraint settings, used to create a cone constraint
/// </summary>
public sealed class ConeConstraintSettings : TwoBodyConstraintSettings
{
	// See: ConstraintSettings::SaveBinaryState
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(mSpace);
		stream.Write(mPoint1);
		stream.Write(mTwistAxis1);
		stream.Write(mPoint2);
		stream.Write(mTwistAxis2);
		stream.Write(mHalfConeAngle);
	}

	/// <summary>
	/// Create an instance of this constraint
	/// </summary>
	public override TwoBodyConstraint Create(Body body1, Body body2) => new ConeConstraint(body1, body2, this);

	/// <summary>
	/// This determines in which space the constraint is setup, all properties below should be in the specified space
	/// </summary>
	[Serialize(0)]
	public EConstraintSpace mSpace = EConstraintSpace.WorldSpace;

	/// <summary>
	/// Body 1 constraint reference frame (space determined by mSpace)
	/// </summary>
	[Serialize(1)]
	public RVec3 mPoint1 = RVec3.sZero();
	[Serialize(2)]
	public Vec3 mTwistAxis1 = Vec3.sAxisX();

	/// <summary>
	/// Body 2 constraint reference frame (space determined by mSpace)
	/// </summary>
	[Serialize(3)]
	public RVec3 mPoint2 = RVec3.sZero();
	[Serialize(4)]
	public Vec3 mTwistAxis2 = Vec3.sAxisX();

	/// <summary>
	/// Half of maximum angle between twist axis of body 1 and 2
	/// </summary>
	[Serialize(5)]
	public float mHalfConeAngle = 0.0f;

	// See: ConstraintSettings::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mSpace);
		stream.Read(ref mPoint1);
		stream.Read(ref mTwistAxis1);
		stream.Read(ref mPoint2);
		stream.Read(ref mTwistAxis2);
		stream.Read(ref mHalfConeAngle);
	}
}

/// <summary>
/// A cone constraint constraints 2 bodies to a single point and limits the swing between the twist axis within a cone:
///
/// t1 . t2 &lt;= cos(theta)
///
/// Where:
///
/// t1 = twist axis of body 1.
/// t2 = twist axis of body 2.
/// theta = half cone angle (angle from the principal axis of the cone to the edge).
///
/// Calculating the Jacobian:
///
/// Constraint equation:
///
/// C = t1 . t2 - cos(theta)
///
/// Derivative:
///
/// d/dt C = d/dt (t1 . t2) = (d/dt t1) . t2 + t1 . (d/dt t2) = (w1 x t1) . t2 + t1 . (w2 x t2) = (t1 x t2) . w1 + (t2 x t1) . w2
///
/// d/dt C = J v = [0, -t2 x t1, 0, t2 x t1] [v1, w1, v2, w2]
///
/// Where J is the Jacobian.
///
/// Note that this is the exact same equation as used in AngleConstraintPart if we use t2 x t1 as the world space axis
/// </summary>
public sealed class ConeConstraint : TwoBodyConstraint
{
	/// <summary>
	/// Construct cone constraint
	/// </summary>
	public ConeConstraint(Body body1, Body body2, ConeConstraintSettings settings) :
		base(body1, body2, settings)
	{
		// Store limits
		SetHalfConeAngle(settings.mHalfConeAngle);

		// Initialize rotation axis to perpendicular of twist axis in case the angle between the twist axis is 0 in the first frame
		_worldSpaceRotationAxis = settings.mTwistAxis1.GetNormalizedPerpendicular();

		if (settings.mSpace == EConstraintSpace.WorldSpace)
		{
			// If all properties were specified in world space, take them to local space now
			RMat44 invTransform1 = body1.GetInverseCenterOfMassTransform();
			_localSpacePosition1 = (Vec3)(invTransform1 * settings.mPoint1);
			_localSpaceTwistAxis1 = invTransform1.Multiply3x3(settings.mTwistAxis1);

			RMat44 invTransform2 = body2.GetInverseCenterOfMassTransform();
			_localSpacePosition2 = (Vec3)(invTransform2 * settings.mPoint2);
			_localSpaceTwistAxis2 = invTransform2.Multiply3x3(settings.mTwistAxis2);
		}
		else
		{
			// Properties already in local space
			_localSpacePosition1 = (Vec3)settings.mPoint1;
			_localSpacePosition2 = (Vec3)settings.mPoint2;
			_localSpaceTwistAxis1 = settings.mTwistAxis1;
			_localSpaceTwistAxis2 = settings.mTwistAxis2;

			// If they were in local space, we need to take the initial rotation axis to world space
			_worldSpaceRotationAxis = body1.GetRotation() * _worldSpaceRotationAxis;
		}
	}

	public override EConstraintSubType GetSubType() => EConstraintSubType.Cone;

	public override void NotifyShapeChanged(in BodyID bodyID, Vec3Arg deltaCOM)
	{
		if (mBody1.GetID() == bodyID)
			_localSpacePosition1 -= deltaCOM;
		else if (mBody2.GetID() == bodyID)
			_localSpacePosition2 -= deltaCOM;
	}

	// Internal helper function to calculate the values below
	private void CalculateRotationConstraintProperties(Mat44Arg rotation1, Mat44Arg rotation2)
	{
		// Rotation is along the cross product of both twist axis
		Vec3 twist1 = rotation1.Multiply3x3(_localSpaceTwistAxis1);
		Vec3 twist2 = rotation2.Multiply3x3(_localSpaceTwistAxis2);

		// Calculate dot product between twist axis, if it's smaller than the cone angle we need to correct
		_cosTheta = twist1.Dot(twist2);
		if (_cosTheta < _cosHalfConeAngle)
		{
			// Rotation axis is defined by the two twist axis
			Vec3 rotAxis = twist2.Cross(twist1);

			// If we can't find a rotation axis because the twist is too small, we'll use last frame's rotation axis
			float len = rotAxis.Length();
			if (len > 0.0f)
				_worldSpaceRotationAxis = rotAxis / len;

			_angleConstraintPart.CalculateConstraintProperties(mBody1, mBody2, _worldSpaceRotationAxis);
		}
		else
			_angleConstraintPart.Deactivate();
	}

	public override void SetupVelocityConstraint(float deltaTime)
	{
		Mat44 rotation1 = Mat44.sRotation(mBody1.GetRotation());
		Mat44 rotation2 = Mat44.sRotation(mBody2.GetRotation());
		_pointConstraintPart.CalculateConstraintProperties(mBody1, rotation1, _localSpacePosition1, mBody2, rotation2, _localSpacePosition2);
		CalculateRotationConstraintProperties(rotation1, rotation2);
	}

	public override void ResetWarmStart()
	{
		_pointConstraintPart.Deactivate();
		_angleConstraintPart.Deactivate();
	}

	public override void WarmStartVelocityConstraint(float warmStartImpulseRatio)
	{
		// Warm starting: Apply previous frame impulse
		_pointConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);
		_angleConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);
	}

	public override bool SolveVelocityConstraint(float deltaTime)
	{
		bool pos = _pointConstraintPart.SolveVelocityConstraint(mBody1, mBody2);

		bool rot = false;
		if (_angleConstraintPart.IsActive())
			rot = _angleConstraintPart.SolveVelocityConstraint(mBody1, mBody2, _worldSpaceRotationAxis, 0, FLT_MAX);

		return pos || rot;
	}

	public override bool SolvePositionConstraint(float deltaTime, float baumgarte)
	{
		_pointConstraintPart.CalculateConstraintProperties(mBody1, Mat44.sRotation(mBody1.GetRotation()), _localSpacePosition1, mBody2, Mat44.sRotation(mBody2.GetRotation()), _localSpacePosition2);
		bool pos = _pointConstraintPart.SolvePositionConstraint(mBody1, mBody2, baumgarte);

		bool rot = false;
		CalculateRotationConstraintProperties(Mat44.sRotation(mBody1.GetRotation()), Mat44.sRotation(mBody2.GetRotation()));
		if (_angleConstraintPart.IsActive())
			rot = _angleConstraintPart.SolvePositionConstraint(mBody1, mBody2, _cosTheta - _cosHalfConeAngle, baumgarte);

		return pos || rot;
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer renderer)
	{
		RMat44 transform1 = mBody1.GetCenterOfMassTransform();
		RMat44 transform2 = mBody2.GetCenterOfMassTransform();

		RVec3 p1 = transform1 * _localSpacePosition1;
		RVec3 p2 = transform2 * _localSpacePosition2;

		// Draw constraint
		renderer.DrawMarker(p1, Color.sRed, 0.1f);
		renderer.DrawMarker(p2, Color.sGreen, 0.1f);

		// Draw twist axis
		renderer.DrawLine(p1, p1 + _drawConstraintSize * transform1.Multiply3x3(_localSpaceTwistAxis1), Color.sRed);
		renderer.DrawLine(p2, p2 + _drawConstraintSize * transform2.Multiply3x3(_localSpaceTwistAxis2), Color.sGreen);
	}

	public override void DrawConstraintLimits(DebugRenderer renderer)
	{
		// Get constraint properties in world space
		RMat44 transform1 = mBody1.GetCenterOfMassTransform();
		RVec3 position1 = transform1 * _localSpacePosition1;
		Vec3 twistAxis1 = transform1.Multiply3x3(_localSpaceTwistAxis1);
		Vec3 normalAxis1 = transform1.Multiply3x3(_localSpaceTwistAxis1.GetNormalizedPerpendicular());

		renderer.DrawOpenCone(position1, twistAxis1, normalAxis1, ACos(_cosHalfConeAngle), _drawConstraintSize * _cosHalfConeAngle, Color.sPurple, DebugRenderer.ECastShadow.Off);
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		_pointConstraintPart.SaveState(stream);
		_angleConstraintPart.SaveState(stream);
		stream.Write(_worldSpaceRotationAxis); // When twist is too small, the rotation is used from last frame so we need to store it
	}

	public override void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		_pointConstraintPart.RestoreState(stream);
		_angleConstraintPart.RestoreState(stream);
		stream.Read(ref _worldSpaceRotationAxis);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		ConeConstraintSettings settings = new();
		ToConstraintSettings(settings);
		settings.mSpace = EConstraintSpace.LocalToBodyCOM;
		settings.mPoint1 = (RVec3)_localSpacePosition1;
		settings.mTwistAxis1 = _localSpaceTwistAxis1;
		settings.mPoint2 = (RVec3)_localSpacePosition2;
		settings.mTwistAxis2 = _localSpaceTwistAxis2;
		settings.mHalfConeAngle = ACos(_cosHalfConeAngle);
		return settings;
	}

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix()
	{
		Vec3 perp = _localSpaceTwistAxis1.GetNormalizedPerpendicular();
		Vec3 perp2 = _localSpaceTwistAxis1.Cross(perp);
		return new Mat44(new Vec4(_localSpaceTwistAxis1, 0), new Vec4(perp, 0), new Vec4(perp2, 0), new Vec4(_localSpacePosition1, 1));
	}

	public override Mat44 GetConstraintToBody2Matrix()
	{
		// Note: Incorrect in rotation around the twist axis (the perpendicular does not match that of body 1),
		// this should not matter as we're not limiting rotation around the twist axis.
		Vec3 perp = _localSpaceTwistAxis2.GetNormalizedPerpendicular();
		Vec3 perp2 = _localSpaceTwistAxis2.Cross(perp);
		return new Mat44(new Vec4(_localSpaceTwistAxis2, 0), new Vec4(perp, 0), new Vec4(perp2, 0), new Vec4(_localSpacePosition2, 1));
	}

	/// <summary>
	/// Update maximum angle between body 1 and 2 (see ConeConstraintSettings)
	/// </summary>
	public void SetHalfConeAngle(float halfConeAngle)
	{
		JPH.Assert(halfConeAngle >= 0.0f && halfConeAngle <= JPH_PI);
		_cosHalfConeAngle = Cos(halfConeAngle);
	}

	public float GetCosHalfConeAngle() => _cosHalfConeAngle;

	/// <summary>
	/// @name Get Lagrange multiplier from last physics update (the linear/angular impulse applied to satisfy the constraint)
	/// </summary>
	public Vec3 GetTotalLambdaPosition() => _pointConstraintPart.GetTotalLambda();

	public float GetTotalLambdaRotation() => _angleConstraintPart.GetTotalLambda();

	// CONFIGURATION PROPERTIES FOLLOW

	// Local space constraint positions
	private Vec3 _localSpacePosition1;
	private Vec3 _localSpacePosition2;

	// Local space constraint axis
	private Vec3 _localSpaceTwistAxis1;
	private Vec3 _localSpaceTwistAxis2;

	// Angular limits
	private float _cosHalfConeAngle;

	// RUN TIME PROPERTIES FOLLOW

	// Axis and angle of rotation between the two bodies
	private Vec3 _worldSpaceRotationAxis;
	private float _cosTheta;

	// The constraint parts
	private PointConstraintPart _pointConstraintPart;
	private AngleConstraintPart _angleConstraintPart;
}
