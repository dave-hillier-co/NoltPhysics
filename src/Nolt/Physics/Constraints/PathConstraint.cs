// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

// GCC complains about the 'Free' value conflicting with the 'Free' method
/// <summary>
/// How to constrain the rotation of the body to a PathConstraint
/// </summary>
public enum EPathRotationConstraintType
{
	/// <summary>
	/// Do not constrain the rotation of the body at all
	/// </summary>
	Free,

	/// <summary>
	/// Only allow rotation around the tangent vector (following the path)
	/// </summary>
	ConstrainAroundTangent,

	/// <summary>
	/// Only allow rotation around the normal vector (perpendicular to the path)
	/// </summary>
	ConstrainAroundNormal,

	/// <summary>
	/// Only allow rotation around the binormal vector (perpendicular to the path)
	/// </summary>
	ConstrainAroundBinormal,

	/// <summary>
	/// Fully constrain the rotation of body 2 to the path (following the tangent and normal of the path)
	/// </summary>
	ConstrainToPath,

	/// <summary>
	/// Fully constrain the rotation of the body 2 to the rotation of body 1
	/// </summary>
	FullyConstrained,
}

/// <summary>
/// Path constraint settings, used to constrain the degrees of freedom between two bodies to a path
///
/// The requirements of the path are that:
/// * Tangent, normal and bi-normal form an orthonormal basis with: tangent cross bi-normal = normal
/// * The path points along the tangent vector
/// * The path is continuous so doesn't contain any sharp corners
///
/// The reason for all this is that the constraint acts like a slider constraint with the sliding axis being the tangent vector (the assumption here is that delta time will be small enough so that the path is linear for that delta time).
/// </summary>
public sealed class PathConstraintSettings : TwoBodyConstraintSettings
{
	// See: ConstraintSettings::SaveBinaryState
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		mPath.SaveBinaryState(stream);
		stream.Write(mPathPosition);
		stream.Write(mPathRotation);
		stream.Write(mPathFraction);
		stream.Write(mMaxFrictionForce);
		stream.Write(mRotationConstraintType);
		mPositionMotorSettings.SaveBinaryState(stream);
	}

	/// <summary>
	/// Create an instance of this constraint
	/// </summary>
	public override TwoBodyConstraint Create(Body body1, Body body2) => new PathConstraint(body1, body2, this);

	/// <summary>
	/// The path that constrains the two bodies
	/// </summary>
	[Serialize(0)]
	public PathConstraintPath mPath;

	/// <summary>
	/// The position of the path start relative to world transform of body 1
	/// </summary>
	[Serialize(1)]
	public Vec3 mPathPosition = Vec3.sZero();

	/// <summary>
	/// The rotation of the path start relative to world transform of body 1
	/// </summary>
	[Serialize(2)]
	public Quat mPathRotation = Quat.sIdentity();

	/// <summary>
	/// The fraction along the path that corresponds to the initial position of body 2. Usually this is 0, the beginning of the path. But if you want to start an object halfway the path you can calculate this with mPath-&gt;GetClosestPoint(point on path to attach body to).
	/// </summary>
	[Serialize(3)]
	public float mPathFraction = 0.0f;

	/// <summary>
	/// Maximum amount of friction force to apply (N) when not driven by a motor.
	/// </summary>
	[Serialize(4)]
	public float mMaxFrictionForce = 0.0f;

	/// <summary>
	/// In case the constraint is powered, this determines the motor settings along the path
	/// </summary>
	[Serialize(5)]
	public MotorSettings mPositionMotorSettings;

	/// <summary>
	/// How to constrain the rotation of the body to the path
	/// </summary>
	[Serialize(6)]
	public EPathRotationConstraintType mRotationConstraintType = EPathRotationConstraintType.Free;

	// See: ConstraintSettings::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		Result<PathConstraintPath> result = PathConstraintPath.sRestoreFromBinaryState(stream);
		if (!result.HasError())
			mPath = result.Get();
		stream.Read(ref mPathPosition);
		stream.Read(ref mPathRotation);
		stream.Read(ref mPathFraction);
		stream.Read(ref mMaxFrictionForce);
		stream.Read(ref mRotationConstraintType);
		mPositionMotorSettings.RestoreBinaryState(stream);
	}
}

/// <summary>
/// Path constraint, used to constrain the degrees of freedom between two bodies to a path
/// </summary>
public sealed class PathConstraint : TwoBodyConstraint
{
	/// <summary>
	/// Construct point constraint
	/// </summary>
	public PathConstraint(Body body1, Body body2, PathConstraintSettings settings) :
		base(body1, body2, settings)
	{
		_rotationConstraintType = settings.mRotationConstraintType;
		_maxFrictionForce = settings.mMaxFrictionForce;
		_positionMotorSettings = settings.mPositionMotorSettings;

		// Calculate transform that takes us from the path start to center of mass space of body 1
		_pathToBody1 = Mat44.sRotationTranslation(settings.mPathRotation, settings.mPathPosition - body1.GetShape().GetCenterOfMass());

		SetPath(settings.mPath, settings.mPathFraction);
	}

	// Generic interface of a constraint
	public override EConstraintSubType GetSubType() => EConstraintSubType.Path;

	public override void NotifyShapeChanged(in BodyID bodyID, Vec3Arg deltaCOM)
	{
		if (mBody1.GetID() == bodyID)
			_pathToBody1.SetTranslation(_pathToBody1.GetTranslation() - deltaCOM);
		else if (mBody2.GetID() == bodyID)
			_pathToBody2.SetTranslation(_pathToBody2.GetTranslation() - deltaCOM);
	}

	public override void SetupVelocityConstraint(float deltaTime) => CalculateConstraintProperties(deltaTime);

	public override void ResetWarmStart()
	{
		_positionMotorConstraintPart.Deactivate();
		_positionConstraintPart.Deactivate();
		_positionLimitsConstraintPart.Deactivate();
		_hingeConstraintPart.Deactivate();
		_rotationConstraintPart.Deactivate();
	}

	public override void WarmStartVelocityConstraint(float warmStartImpulseRatio)
	{
		// Warm starting: Apply previous frame impulse
		_positionMotorConstraintPart.WarmStart(mBody1, mBody2, _pathTangent, warmStartImpulseRatio);
		_positionConstraintPart.WarmStart(mBody1, mBody2, _pathNormal, _pathBinormal, warmStartImpulseRatio);
		_positionLimitsConstraintPart.WarmStart(mBody1, mBody2, _pathTangent, warmStartImpulseRatio);

		switch (_rotationConstraintType)
		{
		case EPathRotationConstraintType.Free:
			// No rotational limits
			break;

		case EPathRotationConstraintType.ConstrainAroundTangent:
		case EPathRotationConstraintType.ConstrainAroundNormal:
		case EPathRotationConstraintType.ConstrainAroundBinormal:
			_hingeConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);
			break;

		case EPathRotationConstraintType.ConstrainToPath:
		case EPathRotationConstraintType.FullyConstrained:
			_rotationConstraintPart.WarmStart(mBody1, mBody2, warmStartImpulseRatio);
			break;
		}
	}

	public override bool SolveVelocityConstraint(float deltaTime)
	{
		// Solve motor
		bool motor = false;
		if (_positionMotorConstraintPart.IsActive())
		{
			switch (_positionMotorState)
			{
			case EMotorState.Off:
				{
					float maxLambda = _maxFrictionForce * deltaTime;
					motor = _positionMotorConstraintPart.SolveVelocityConstraint(mBody1, mBody2, _pathTangent, -maxLambda, maxLambda);
					break;
				}

			case EMotorState.Velocity:
			case EMotorState.Position:
			case EMotorState.PositionAndVelocity:
				motor = _positionMotorConstraintPart.SolveVelocityConstraint(mBody1, mBody2, _pathTangent, deltaTime * _positionMotorSettings.mMinForceLimit, deltaTime * _positionMotorSettings.mMaxForceLimit);
				break;
			}
		}

		// Solve position constraint along 2 axis
		bool pos = _positionConstraintPart.SolveVelocityConstraint(mBody1, mBody2, _pathNormal, _pathBinormal);

		// Solve limits along path axis
		bool limit = false;
		if (_positionLimitsConstraintPart.IsActive())
		{
			if (_pathFraction <= 0.0f)
				limit = _positionLimitsConstraintPart.SolveVelocityConstraint(mBody1, mBody2, _pathTangent, 0, FLT_MAX);
			else
			{
				JPH.Assert(_pathFraction >= _path.GetPathMaxFraction());
				limit = _positionLimitsConstraintPart.SolveVelocityConstraint(mBody1, mBody2, _pathTangent, -FLT_MAX, 0);
			}
		}

		// Solve rotational constraint
		// Note, this is not entirely correct, we should apply a velocity constraint so that the body will actually follow the path
		// by looking at the derivative of the tangent, normal or binormal but we don't. This means the position constraint solver
		// will need to correct the orientation error that builds up, which in turn means that the simulation is not physically correct.
		bool rot = false;
		switch (_rotationConstraintType)
		{
		case EPathRotationConstraintType.Free:
			// No rotational limits
			break;

		case EPathRotationConstraintType.ConstrainAroundTangent:
		case EPathRotationConstraintType.ConstrainAroundNormal:
		case EPathRotationConstraintType.ConstrainAroundBinormal:
			rot = _hingeConstraintPart.SolveVelocityConstraint(mBody1, mBody2);
			break;

		case EPathRotationConstraintType.ConstrainToPath:
		case EPathRotationConstraintType.FullyConstrained:
			rot = _rotationConstraintPart.SolveVelocityConstraint(mBody1, mBody2);
			break;
		}

		return motor || pos || limit || rot;
	}

	public override bool SolvePositionConstraint(float deltaTime, float baumgarte)
	{
		// Update constraint properties (bodies may have moved)
		CalculateConstraintProperties(deltaTime);

		// Solve position constraint along 2 axis
		bool pos = _positionConstraintPart.SolvePositionConstraint(mBody1, mBody2, _u, _pathNormal, _pathBinormal, baumgarte);

		// Solve limits along path axis
		bool limit = false;
		if (_positionLimitsConstraintPart.IsActive())
		{
			if (_pathFraction <= 0.0f)
				limit = _positionLimitsConstraintPart.SolvePositionConstraint(mBody1, mBody2, _pathTangent, _u.Dot(_pathTangent), baumgarte);
			else
			{
				JPH.Assert(_pathFraction >= _path.GetPathMaxFraction());
				limit = _positionLimitsConstraintPart.SolvePositionConstraint(mBody1, mBody2, _pathTangent, _u.Dot(_pathTangent), baumgarte);
			}
		}

		// Solve rotational constraint
		bool rot = false;
		switch (_rotationConstraintType)
		{
		case EPathRotationConstraintType.Free:
			// No rotational limits
			break;

		case EPathRotationConstraintType.ConstrainAroundTangent:
		case EPathRotationConstraintType.ConstrainAroundNormal:
		case EPathRotationConstraintType.ConstrainAroundBinormal:
			rot = _hingeConstraintPart.SolvePositionConstraint(mBody1, mBody2, baumgarte);
			break;

		case EPathRotationConstraintType.ConstrainToPath:
		case EPathRotationConstraintType.FullyConstrained:
			rot = _rotationConstraintPart.SolvePositionConstraint(mBody1, mBody2, _invInitialOrientation, baumgarte);
			break;
		}

		return pos || limit || rot;
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer renderer)
	{
		if (_path != null)
		{
			// Draw the path in world space
			RMat44 pathToWorld = mBody1.GetCenterOfMassTransform() * _pathToBody1;
			_path.DrawPath(renderer, pathToWorld);

			// Draw anchor point of both bodies in world space
			RVec3 x1 = mBody1.GetCenterOfMassPosition() + _r1;
			RVec3 x2 = mBody2.GetCenterOfMassPosition() + _r2;
			renderer.DrawMarker(x1, Color.sYellow, 0.1f);
			renderer.DrawMarker(x2, Color.sYellow, 0.1f);
			renderer.DrawArrow(x1, x1 + _pathTangent, Color.sBlue, 0.1f);
			renderer.DrawArrow(x1, x1 + _pathNormal, Color.sRed, 0.1f);
			renderer.DrawArrow(x1, x1 + _pathBinormal, Color.sGreen, 0.1f);
			renderer.DrawText3D(x1, string.Create(CultureInfo.InvariantCulture, $"{(double)_pathFraction:F1}"));

			// Draw motor
			if (IsPositionMotor(_positionMotorState))
			{
				// Draw target marker
				Vec3 position, tangent, normal, binormal;
				_path.GetPointOnPath(_targetPathFraction, out position, out tangent, out normal, out binormal);
				renderer.DrawMarker(pathToWorld * position, Color.sYellow, 1.0f);
			}

			if (IsVelocityMotor(_positionMotorState))
			{
				RVec3 position = mBody2.GetCenterOfMassPosition() + _r2;
				renderer.DrawArrow(position, position + _pathTangent * _targetVelocity, Color.sRed, 0.1f);
			}
		}
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		_positionConstraintPart.SaveState(stream);
		_positionLimitsConstraintPart.SaveState(stream);
		_positionMotorConstraintPart.SaveState(stream);
		_hingeConstraintPart.SaveState(stream);
		_rotationConstraintPart.SaveState(stream);

		stream.Write(_maxFrictionForce);
		stream.Write(_positionMotorSettings);
		stream.Write(_positionMotorState);
		stream.Write(_targetVelocity);
		stream.Write(_targetPathFraction);
		stream.Write(_pathFraction);
	}

	public override void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		_positionConstraintPart.RestoreState(stream);
		_positionLimitsConstraintPart.RestoreState(stream);
		_positionMotorConstraintPart.RestoreState(stream);
		_hingeConstraintPart.RestoreState(stream);
		_rotationConstraintPart.RestoreState(stream);

		stream.Read(ref _maxFrictionForce);
		stream.Read(ref _positionMotorSettings);
		stream.Read(ref _positionMotorState);
		stream.Read(ref _targetVelocity);
		stream.Read(ref _targetPathFraction);
		stream.Read(ref _pathFraction);
	}

	public override bool IsActive() => base.IsActive() && _path != null;

	public override ConstraintSettings GetConstraintSettings()
	{
		JPH.Assert(false); // Not implemented yet
		return null;
	}

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix() => _pathToBody1;

	public override Mat44 GetConstraintToBody2Matrix() => _pathToBody2;

	/// <summary>
	/// Update the path for this constraint
	/// </summary>
	public void SetPath(PathConstraintPath path, float pathFraction)
	{
		_path = path;
		_pathFraction = pathFraction;

		if (_path != null)
		{
			// Get the point on the path for this fraction
			Vec3 pathPoint, pathTangent, pathNormal, pathBinormal;
			_path.GetPointOnPath(_pathFraction, out pathPoint, out pathTangent, out pathNormal, out pathBinormal);

			// Construct the matrix that takes us from the closest point on the path to body 2 center of mass space
			Mat44 closestPointToPath = new(new Vec4(pathTangent, 0), new Vec4(pathBinormal, 0), new Vec4(pathNormal, 0), new Vec4(pathPoint, 1));
			Mat44 cpToBody1 = _pathToBody1 * closestPointToPath;
			_pathToBody2 = (mBody2.GetInverseCenterOfMassTransform() * mBody1.GetCenterOfMassTransform()).ToMat44() * cpToBody1;

			// Calculate initial orientation
			if (_rotationConstraintType == EPathRotationConstraintType.FullyConstrained)
				_invInitialOrientation = RotationEulerConstraintPart.sGetInvInitialOrientation(mBody1, mBody2);
		}
	}

	/// <summary>
	/// Access to the current path
	/// </summary>
	public PathConstraintPath GetPath() => _path;

	/// <summary>
	/// Access to the current fraction along the path e [0, GetPath()-&gt;GetMaxPathFraction()]
	/// </summary>
	public float GetPathFraction() => _pathFraction;

	/// <summary>
	/// Friction control
	/// </summary>
	public void SetMaxFrictionForce(float frictionForce) => _maxFrictionForce = frictionForce;

	public float GetMaxFrictionForce() => _maxFrictionForce;

	/// <summary>
	/// Position motor settings
	/// </summary>
	public ref MotorSettings GetPositionMotorSettings() => ref _positionMotorSettings;

	// The C++ const overload returns ref readonly and differs only by return kind, which C# cannot overload, so the single ref overload above serves both
	// public ref readonly MotorSettings GetPositionMotorSettings() { return ref mPositionMotorSettings; }

	// Position motor controls (drives body 2 along the path)
	public void SetPositionMotorState(EMotorState state)
	{
		JPH.Assert(state == EMotorState.Off || _positionMotorSettings.IsValid());
		_positionMotorState = state;
	}

	public EMotorState GetPositionMotorState() => _positionMotorState;

	public void SetTargetVelocity(float velocity) => _targetVelocity = velocity;

	public float GetTargetVelocity() => _targetVelocity;

	public void SetTargetPathFraction(float fraction)
	{
		JPH.Assert(_path.IsLooping() || (fraction >= 0.0f && fraction <= _path.GetPathMaxFraction()));
		_targetPathFraction = fraction;
	}

	public float GetTargetPathFraction() => _targetPathFraction;

	/// <summary>
	/// @name Get Lagrange multiplier from last physics update (the linear/angular impulse applied to satisfy the constraint)
	/// </summary>
	public Vector_2 GetTotalLambdaPosition() => _positionConstraintPart.GetTotalLambda();

	public float GetTotalLambdaPositionLimits() => _positionLimitsConstraintPart.GetTotalLambda();

	public float GetTotalLambdaMotor() => _positionMotorConstraintPart.GetTotalLambda();

	public Vector_2 GetTotalLambdaRotationHinge() => _hingeConstraintPart.GetTotalLambda();

	public Vec3 GetTotalLambdaRotation() => _rotationConstraintPart.GetTotalLambda();

	// Internal helper function to calculate the values below
	private void CalculateConstraintProperties(float deltaTime)
	{
		// Get transforms of body 1 and 2
		RMat44 transform1 = mBody1.GetCenterOfMassTransform();
		RMat44 transform2 = mBody2.GetCenterOfMassTransform();

		// Get the transform of the path transform as seen from body 1 in world space
		RMat44 pathToWorld1 = transform1 * _pathToBody1;

		// Get the transform of from the point on path that body 2 is attached to in world space
		RMat44 pathToWorld2 = transform2 * _pathToBody2;

		// Calculate new closest point on path
		RVec3 position2 = pathToWorld2.GetTranslation();
		Vec3 position2LocalToPath = (Vec3)(pathToWorld1.InversedRotationTranslation() * position2);
		_pathFraction = _path.GetClosestPoint(position2LocalToPath, _pathFraction);

		// Get the point on the path for this fraction
		Vec3 pathPoint, pathTangent, pathNormal, pathBinormal;
		_path.GetPointOnPath(_pathFraction, out pathPoint, out pathTangent, out pathNormal, out pathBinormal);

		// Calculate R1 and R2
		RVec3 pathPointWs = pathToWorld1 * pathPoint;
		_r1 = (Vec3)(pathPointWs - mBody1.GetCenterOfMassPosition());
		_r2 = (Vec3)(position2 - mBody2.GetCenterOfMassPosition());

		// Calculate U = X2 + R2 - X1 - R1
		_u = (Vec3)(position2 - pathPointWs);

		// Calculate world space normals
		_pathNormal = pathToWorld1.Multiply3x3(pathNormal);
		_pathBinormal = pathToWorld1.Multiply3x3(pathBinormal);

		// Calculate slide axis
		_pathTangent = pathToWorld1.Multiply3x3(pathTangent);

		// Prepare constraint part for position constraint to slide along the path
		_positionConstraintPart.CalculateConstraintProperties(mBody1, transform1.GetRotation(), _r1 + _u, mBody2, transform2.GetRotation(), _r2, _pathNormal, _pathBinormal);

		// Check if closest point is on the boundary of the path and if so apply limit
		if (!_path.IsLooping() && (_pathFraction <= 0.0f || _pathFraction >= _path.GetPathMaxFraction()))
			_positionLimitsConstraintPart.CalculateConstraintProperties(mBody1, _r1 + _u, mBody2, _r2, _pathTangent);
		else
			_positionLimitsConstraintPart.Deactivate();

		// Prepare rotation constraint part
		switch (_rotationConstraintType)
		{
		case EPathRotationConstraintType.Free:
			// No rotational limits
			break;

		case EPathRotationConstraintType.ConstrainAroundTangent:
			_hingeConstraintPart.CalculateConstraintProperties(mBody1, transform1.GetRotation(), _pathTangent, mBody2, transform2.GetRotation(), pathToWorld2.GetAxisX());
			break;

		case EPathRotationConstraintType.ConstrainAroundNormal:
			_hingeConstraintPart.CalculateConstraintProperties(mBody1, transform1.GetRotation(), _pathNormal, mBody2, transform2.GetRotation(), pathToWorld2.GetAxisZ());
			break;

		case EPathRotationConstraintType.ConstrainAroundBinormal:
			_hingeConstraintPart.CalculateConstraintProperties(mBody1, transform1.GetRotation(), _pathBinormal, mBody2, transform2.GetRotation(), pathToWorld2.GetAxisY());
			break;

		case EPathRotationConstraintType.ConstrainToPath:
			// We need to calculate the inverse of the rotation from body 1 to body 2 for the current path position (see: RotationEulerConstraintPart::sGetInvInitialOrientation)
			// RotationBody2 = RotationBody1 * InitialOrientation <=> InitialOrientation^-1 = RotationBody2^-1 * RotationBody1
			// We can express RotationBody2 in terms of RotationBody1: RotationBody2 = RotationBody1 * PathToBody1 * RotationClosestPointOnPath * PathToBody2^-1
			// Combining these two: InitialOrientation^-1 = PathToBody2 * (PathToBody1 * RotationClosestPointOnPath)^-1
			_invInitialOrientation = _pathToBody2.Multiply3x3RightTransposed(_pathToBody1.Multiply3x3(new Mat44(new Vec4(pathTangent, 0), new Vec4(pathBinormal, 0), new Vec4(pathNormal, 0), Vec4.sZero()))).GetQuaternion();
			goto case EPathRotationConstraintType.FullyConstrained;

		case EPathRotationConstraintType.FullyConstrained:
			_rotationConstraintPart.CalculateConstraintProperties(mBody1, transform1.GetRotation(), mBody2, transform2.GetRotation());
			break;
		}

		// Motor properties
		switch (_positionMotorState)
		{
		case EMotorState.Off:
			if (_maxFrictionForce > 0.0f)
				_positionMotorConstraintPart.CalculateConstraintProperties(mBody1, _r1 + _u, mBody2, _r2, _pathTangent);
			else
				_positionMotorConstraintPart.Deactivate();
			break;

		case EMotorState.Velocity:
			_positionMotorConstraintPart.CalculateConstraintProperties(mBody1, _r1 + _u, mBody2, _r2, _pathTangent, -_targetVelocity);
			break;

		case EMotorState.Position:
			if (_positionMotorSettings.mSpringSettings.HasStiffness())
				_positionMotorConstraintPart.CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, mBody1, _r1 + _u, mBody2, _r2, _pathTangent, 0.0f, CalculateConstraintValue(), _positionMotorSettings.mSpringSettings);
			else
				_positionMotorConstraintPart.Deactivate();
			break;

		case EMotorState.PositionAndVelocity:
			if (_positionMotorSettings.mSpringSettings.HasStiffnessOrDamping())
				_positionMotorConstraintPart.CalculateConstraintPropertiesWithSettingsForMotor(deltaTime, mBody1, _r1 + _u, mBody2, _r2, _pathTangent, -_targetVelocity, CalculateConstraintValue(), _positionMotorSettings.mSpringSettings);
			else
				_positionMotorConstraintPart.Deactivate();
			break;
		}
	}

	// Internal helper function to calculate the current constraint value C
	private float CalculateConstraintValue()
	{
		float c;
		if (_path.IsLooping())
		{
			float maxFraction = _path.GetPathMaxFraction();
			c = (_pathFraction - _targetPathFraction) % maxFraction;
			float halfMaxFraction = 0.5f * maxFraction;
			if (c > halfMaxFraction)
				c -= maxFraction;
			else if (c < -halfMaxFraction)
				c += maxFraction;
		}
		else
			c = _pathFraction - _targetPathFraction;
		return c;
	}

	// CONFIGURATION PROPERTIES FOLLOW

	/// <summary>
	/// The path that attaches the two bodies
	/// </summary>
	private PathConstraintPath _path;

	/// <summary>
	/// Transform that takes a quantity from path space to body 1 center of mass space
	/// </summary>
	private Mat44 _pathToBody1;

	/// <summary>
	/// Transform that takes a quantity from path space to body 2 center of mass space
	/// </summary>
	private Mat44 _pathToBody2;

	/// <summary>
	/// How to constrain the rotation of the path
	/// </summary>
	private readonly EPathRotationConstraintType _rotationConstraintType;

	// Friction
	private float _maxFrictionForce;

	// Motor controls
	private MotorSettings _positionMotorSettings;
	private EMotorState _positionMotorState = EMotorState.Off;
	private float _targetVelocity = 0.0f;
	private float _targetPathFraction = 0.0f;

	// RUN TIME PROPERTIES FOLLOW

	// Positions where the point constraint acts on in world space
	private Vec3 _r1;
	private Vec3 _r2;

	// X2 + R2 - X1 - R1
	private Vec3 _u;

	// World space path tangent
	private Vec3 _pathTangent;

	// Normals to the path tangent
	private Vec3 _pathNormal;
	private Vec3 _pathBinormal;

	// Inverse of initial rotation from body 1 to body 2 in body 1 space (only used when rotation constraint type is FullyConstrained)
	private Quat _invInitialOrientation;

	// Current fraction along the path where body 2 is attached
	private float _pathFraction = 0.0f;

	/// <summary>
	/// Constraint part that keeps the movement along the tangent of the path
	/// </summary>
	private DualAxisConstraintPart _positionConstraintPart;

	/// <summary>
	/// Constraint part that prevents movement beyond the beginning and end of the path
	/// </summary>
	private AxisConstraintPart _positionLimitsConstraintPart;

	/// <summary>
	/// Constraint to drive the object along the path or to apply friction
	/// </summary>
	private AxisConstraintPart _positionMotorConstraintPart;

	/// <summary>
	/// Constraint part that removes 2 degrees of rotation freedom
	/// </summary>
	private HingeRotationConstraintPart _hingeConstraintPart;

	/// <summary>
	/// Constraint part that removes all rotational freedom
	/// </summary>
	private RotationEulerConstraintPart _rotationConstraintPart;
}
