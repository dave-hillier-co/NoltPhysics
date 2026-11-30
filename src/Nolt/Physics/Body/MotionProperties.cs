// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Runtime.InteropServices;
using System.Runtime.Intrinsics.Arm;

namespace Nolt;

// class StateRecorder;

/// <summary>
/// Enum that determines if an object can go to sleep
/// </summary>
public enum ECanSleep
{
	/// <summary>
	/// Object cannot go to sleep
	/// </summary>
	CannotSleep = 0,
	/// <summary>
	/// Object can go to sleep
	/// </summary>
	CanSleep = 1,
}

/// <summary>
/// The Body class only keeps track of state for static bodies, the MotionProperties class keeps the additional state needed for a moving Body. It has a 1-on-1 relationship with the body.
/// </summary>
// Perf: explicit layout. The default class layout puts the reference field first and the 16 byte vectors after the
// smaller fields (velocities at object offset 0x48); the source has the velocities first, then inverse inertia and rotation,
// so the fields the contact solver reads (velocities, inverse inertia, rotation, inverse mass, allowed DOFs) share the first 80 bytes.
[StructLayout(LayoutKind.Explicit)]
public class MotionProperties
{
	public MotionProperties()
	{
	}

	public MotionProperties(MotionProperties rhs)
	{
		_linearVelocity = rhs._linearVelocity;
		_angularVelocity = rhs._angularVelocity;
		_invInertiaDiagonal = rhs._invInertiaDiagonal;
		_inertiaRotation = rhs._inertiaRotation;
		_force = rhs._force;
		_torque = rhs._torque;
		_invMass = rhs._invMass;
		_linearDamping = rhs._linearDamping;
		_angularDamping = rhs._angularDamping;
		_maxLinearVelocity = rhs._maxLinearVelocity;
		_maxAngularVelocity = rhs._maxAngularVelocity;
		_gravityFactor = rhs._gravityFactor;
		_indexInActiveBodies = rhs._indexInActiveBodies;
		_islandIndex = rhs._islandIndex;
		_motionQuality = rhs._motionQuality;
		_allowSleeping = rhs._allowSleeping;
		_allowedDOFs = rhs._allowedDOFs;
		_numVelocityStepsOverride = rhs._numVelocityStepsOverride;
		_numPositionStepsOverride = rhs._numPositionStepsOverride;
#if JPH_DOUBLE_PRECISION
		_sleepTestOffset = rhs._sleepTestOffset;
#endif // JPH_DOUBLE_PRECISION
		for (int i = 0; i < 3; ++i)
			_sleepTestSpheres[i] = rhs._sleepTestSpheres[i];
		_sleepTestTimer = rhs._sleepTestTimer;
#if JPH_ENABLE_ASSERTS
		_cachedBodyType = rhs._cachedBodyType;
		_cachedMotionType = rhs._cachedMotionType;
#endif
	}

	/// <summary>
	/// Motion quality, or how well it detects collisions when it has a high velocity
	/// </summary>
	public EMotionQuality GetMotionQuality() => _motionQuality;

	/// <summary>
	/// Get the allowed degrees of freedom that this body has (this can be changed by calling SetMassProperties)
	/// </summary>
	public EAllowedDOFs GetAllowedDOFs() => _allowedDOFs;

	/// <summary>
	/// If this body can go to sleep.
	/// </summary>
	public bool GetAllowSleeping() => _allowSleeping;

	/// <summary>
	/// Get world space linear velocity of the center of mass
	/// </summary>
	public Vec3 GetLinearVelocity()
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sVelocityAccess(), BodyAccess.EAccess.Read));
#endif
		return _linearVelocity;
	}

	/// <summary>
	/// Set world space linear velocity of the center of mass.
	/// Note that it is illegal to set a non-zero linear velocity on a sleeping body without waking it up afterwards.
	/// If you want the body to wake up when it is sleeping, use BodyInterface::SetLinearVelocity instead.
	/// </summary>
	public void SetLinearVelocity(Vec3Arg linearVelocity)
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sVelocityAccess(), BodyAccess.EAccess.ReadWrite));
#endif
		JPH.Assert(linearVelocity.Length() <= _maxLinearVelocity);
		_linearVelocity = LockTranslation(linearVelocity);
	}

	/// <summary>
	/// Set world space linear velocity of the center of mass, will make sure the value is clamped against the maximum linear velocity.
	/// Note that it is illegal to set a non-zero linear velocity on a sleeping body without waking it up afterwards.
	/// If you want the body to wake up when it is sleeping, use BodyInterface::SetLinearVelocity instead.
	/// </summary>
	public void SetLinearVelocityClamped(Vec3Arg linearVelocity)
	{
		_linearVelocity = LockTranslation(linearVelocity);
		ClampLinearVelocity();
	}

	/// <summary>
	/// Get world space angular velocity of the center of mass
	/// </summary>
	public Vec3 GetAngularVelocity()
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sVelocityAccess(), BodyAccess.EAccess.Read));
#endif
		return _angularVelocity;
	}

	/// <summary>
	/// Set world space angular velocity of the center of mass.
	/// Note that it is illegal to set a non-zero angular velocity on a sleeping body without waking it up afterwards.
	/// If you want the body to wake up when it is sleeping, use BodyInterface::SetAngularVelocity instead.
	/// </summary>
	public void SetAngularVelocity(Vec3Arg angularVelocity)
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sVelocityAccess(), BodyAccess.EAccess.ReadWrite));
#endif
		JPH.Assert(angularVelocity.Length() <= _maxAngularVelocity);
		_angularVelocity = LockAngular(angularVelocity);
	}

	/// <summary>
	/// Set world space angular velocity of the center of mass, will make sure the value is clamped against the maximum angular velocity.
	/// Note that it is illegal to set a non-zero angular velocity on a sleeping body without waking it up afterwards.
	/// If you want the body to wake up when it is sleeping, use BodyInterface::SetAngularVelocity instead.
	/// </summary>
	public void SetAngularVelocityClamped(Vec3Arg angularVelocity)
	{
		_angularVelocity = LockAngular(angularVelocity);
		ClampAngularVelocity();
	}

	/// <summary>
	/// Set velocity of body such that it will be rotate/translate by inDeltaPosition/Rotation in inDeltaTime seconds.
	/// Note that it is illegal to provide non-zero delta position/rotation on a sleeping body without waking it up afterwards.
	/// If you want the body to wake up when it is sleeping, use BodyInterface::MoveKinematic instead.
	/// </summary>
	public void MoveKinematic(Vec3Arg deltaPosition, QuatArg deltaRotation, float deltaTime)
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sVelocityAccess(), BodyAccess.EAccess.ReadWrite));
#endif
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sPositionAccess(), BodyAccess.EAccess.Read));
#endif
#if JPH_ENABLE_ASSERTS
		JPH.Assert(_cachedBodyType == EBodyType.RigidBody);
#endif
#if JPH_ENABLE_ASSERTS
		JPH.Assert(_cachedMotionType != EMotionType.Static);
#endif

		// Calculate required linear velocity
		_linearVelocity = LockTranslation(deltaPosition / deltaTime);

		// Calculate required angular velocity
		_angularVelocity = LockAngular(deltaRotation.GetAngularVelocity(deltaTime));
	}

	// @name Velocity limits
	// @{

	/// <summary>
	/// Maximum linear velocity that a body can achieve. Used to prevent the system from exploding.
	/// </summary>
	public float GetMaxLinearVelocity() => _maxLinearVelocity;

	public void SetMaxLinearVelocity(float linearVelocity)
	{
		JPH.Assert(linearVelocity >= 0.0f);
		_maxLinearVelocity = linearVelocity;
	}

	/// <summary>
	/// Maximum angular velocity that a body can achieve. Used to prevent the system from exploding.
	/// </summary>
	public float GetMaxAngularVelocity() => _maxAngularVelocity;

	public void SetMaxAngularVelocity(float angularVelocity)
	{
		JPH.Assert(angularVelocity >= 0.0f);
		_maxAngularVelocity = angularVelocity;
	}

	// @}

	/// <summary>
	/// Clamp velocity according to limit
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)] // Perf: the source's compiler inlines it into its caller in the physics step jobs
	public void ClampLinearVelocity()
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sVelocityAccess(), BodyAccess.EAccess.ReadWrite));
#endif

		float lenSq = _linearVelocity.LengthSq();
		JPH.Assert(float.IsFinite(lenSq));
		if (lenSq > Square(_maxLinearVelocity))
			_linearVelocity *= _maxLinearVelocity / Sqrt(lenSq);
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)] // Perf: the source's compiler inlines it into its caller in the physics step jobs
	public void ClampAngularVelocity()
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sVelocityAccess(), BodyAccess.EAccess.ReadWrite));
#endif

		float lenSq = _angularVelocity.LengthSq();
		JPH.Assert(float.IsFinite(lenSq));
		if (lenSq > Square(_maxAngularVelocity))
			_angularVelocity *= _maxAngularVelocity / Sqrt(lenSq);
	}

	/// <summary>
	/// Get linear damping: dv/dt = -c * v. c. Value should be zero or positive and is usually close to 0.
	/// </summary>
	public float GetLinearDamping() => _linearDamping;

	public void SetLinearDamping(float linearDamping)
	{
		JPH.Assert(linearDamping >= 0.0f);
		_linearDamping = linearDamping;
	}

	/// <summary>
	/// Get angular damping: dw/dt = -c * w. c. Value should be zero or positive and is usually close to 0.
	/// </summary>
	public float GetAngularDamping() => _angularDamping;

	public void SetAngularDamping(float angularDamping)
	{
		JPH.Assert(angularDamping >= 0.0f);
		_angularDamping = angularDamping;
	}

	/// <summary>
	/// Get gravity factor (1 = normal gravity, 0 = no gravity)
	/// </summary>
	public float GetGravityFactor() => _gravityFactor;

	public void SetGravityFactor(float gravityFactor) => _gravityFactor = gravityFactor;

	/// <summary>
	/// Set the mass and inertia tensor
	/// </summary>
	public void SetMassProperties(EAllowedDOFs allowedDOFs, in MassProperties massProperties)
	{
		// Store allowed DOFs
		_allowedDOFs = allowedDOFs;

		// Decompose DOFs
		uint allowedTranslationAxis = (uint)allowedDOFs & 0b111;
		uint allowedRotationAxis = ((uint)allowedDOFs >> 3) & 0b111;

		// Set inverse mass
		if (allowedTranslationAxis == 0)
		{
			// No translation possible
			_invMass = 0.0f;
		}
		else
		{
			JPH.Assert(massProperties.mMass > 0.0f, "Invalid mass. " +
				"Some shapes like MeshShape or TriangleShape cannot calculate mass automatically, " +
				"in this case you need to provide it by setting BodyCreationSettings::mOverrideMassProperties and mMassPropertiesOverride.");
			_invMass = 1.0f / massProperties.mMass;
		}

		if (allowedRotationAxis == 0)
		{
			// No rotation possible
			_invInertiaDiagonal = Vec3.sZero();
			_inertiaRotation = Quat.sIdentity();
		}
		else
		{
			// Set inverse inertia
			Mat44 rotation;
			Vec3 diagonal = new();
			if (massProperties.DecomposePrincipalMomentsOfInertia(out rotation, ref diagonal)
				&& !(diagonal / (massProperties.mMass < 1.0e-12f ? 1.0e-12f : massProperties.mMass)).IsNearZero()) // Inertia scales linearly with mass, so make the check relative to the mass (diagonal / mass has unit m^2)
			{
				_invInertiaDiagonal = diagonal.Reciprocal();
				_inertiaRotation = rotation.GetQuaternion();
			}
			else
			{
				// Failed! Fall back to inertia tensor of sphere with radius 1.
				_invInertiaDiagonal = Vec3.sReplicate(2.5f * _invMass);
				_inertiaRotation = Quat.sIdentity();
			}
		}

		JPH.Assert(_invMass != 0.0f || _invInertiaDiagonal != Vec3.sZero(), "Can't lock all axes, use a static body for this. This will crash with a division by zero later!");
	}

	/// <summary>
	/// Get inverse mass (1 / mass). Should only be called on a dynamic object (static or kinematic bodies have infinite mass so should be treated as 1 / mass = 0)
	/// </summary>
	public float GetInverseMass()
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(_cachedMotionType == EMotionType.Dynamic);
#endif
		return _invMass;
	}

	public float GetInverseMassUnchecked() => _invMass;

	/// <summary>
	/// Set the inverse mass (1 / mass).
	/// Note that mass and inertia are linearly related (e.g. inertia of a sphere with mass m and radius r is \f$2/5 \: m \: r^2\f$).
	/// If you change mass, inertia should probably change as well. You can use ScaleToMass to update mass and inertia at the same time.
	/// If all your translation degrees of freedom are restricted, make sure this is zero (see EAllowedDOFs).
	/// </summary>
	public void SetInverseMass(float inverseMass) => _invMass = inverseMass;

	/// <summary>
	/// Diagonal of inverse inertia matrix: D. Should only be called on a dynamic object (static or kinematic bodies have infinite mass so should be treated as D = 0)
	/// </summary>
	public Vec3 GetInverseInertiaDiagonal()
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(_cachedMotionType == EMotionType.Dynamic);
#endif
		return _invInertiaDiagonal;
	}

	/// <summary>
	/// Rotation (R) that takes inverse inertia diagonal to local space: \f$I_{body}^{-1} = R \: D \: R^{-1}\f$
	/// </summary>
	public Quat GetInertiaRotation() => _inertiaRotation;

	/// <summary>
	/// Set the inverse inertia tensor in local space by setting the diagonal and the rotation: \f$I_{body}^{-1} = R \: D \: R^{-1}\f$.
	/// Note that mass and inertia are linearly related (e.g. inertia of a sphere with mass m and radius r is \f$2/5 \: m \: r^2\f$).
	/// If you change inertia, mass should probably change as well. You can use ScaleToMass to update mass and inertia at the same time.
	/// If all your rotation degrees of freedom are restricted, make sure this is zero (see EAllowedDOFs).
	/// </summary>
	public void SetInverseInertia(Vec3Arg diagonal, QuatArg rot)
	{
		_invInertiaDiagonal = diagonal;
		_inertiaRotation = rot;
	}

	/// <summary>
	/// Sets the mass to inMass and scale the inertia tensor based on the ratio between the old and new mass.
	/// Note that this only works when the current mass is finite (i.e. the body is dynamic and translational degrees of freedom are not restricted).
	/// </summary>
	public void ScaleToMass(float mass)
	{
		JPH.Assert(_invMass > 0.0f, "Body must have finite mass");
		JPH.Assert(mass > 0.0f, "New mass cannot be zero");

		float newInvMass = 1.0f / mass;
		_invInertiaDiagonal *= newInvMass / _invMass;
		_invMass = newInvMass;
	}

	/// <summary>
	/// Get inverse inertia matrix (\f$I_{body}^{-1}\f$). Will be a matrix of zeros for a static or kinematic object.
	/// </summary>
	public Mat44 GetLocalSpaceInverseInertia()
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(_cachedMotionType == EMotionType.Dynamic);
#endif
		return GetLocalSpaceInverseInertiaUnchecked();
	}

	/// <summary>
	/// Same as GetLocalSpaceInverseInertia() but doesn't check if the body is dynamic
	/// </summary>
	public Mat44 GetLocalSpaceInverseInertiaUnchecked()
	{
		Mat44 rotation = Mat44.sRotation(_inertiaRotation);
#if JPH_USE_NEON
		// Port: multiply by lane instead of splat then multiply, as clang does.
		Mat44 rotationMulScaleTransposed = new(AdvSimd.MultiplyBySelectedScalar(rotation.GetColumn4(0).mValue, _invInertiaDiagonal.mValue, 0), AdvSimd.MultiplyBySelectedScalar(rotation.GetColumn4(1).mValue, _invInertiaDiagonal.mValue, 1), AdvSimd.MultiplyBySelectedScalar(rotation.GetColumn4(2).mValue, _invInertiaDiagonal.mValue, 2), new Vec4(0, 0, 0, 1));
#else
		Mat44 rotationMulScaleTransposed = new Mat44(_invInertiaDiagonal.SplatX() * rotation.GetColumn4(0), _invInertiaDiagonal.SplatY() * rotation.GetColumn4(1), _invInertiaDiagonal.SplatZ() * rotation.GetColumn4(2), new Vec4(0, 0, 0, 1));
#endif
		return rotation.Multiply3x3RightTransposed(rotationMulScaleTransposed);
	}

	/// <summary>
	/// Get inverse inertia matrix (\f$I^{-1}\f$) for a given object rotation (translation will be ignored). Zero if object is static or kinematic.
	/// </summary>
	// Port: kept out of line for the contact constraint callers (position solve and setup), which are large; the constraint parts use GetInverseInertiaForRotationInlined.
	[MethodImpl(MethodImplOptions.NoInlining)]
	public Mat44 GetInverseInertiaForRotation(Mat44Arg rotation) => GetInverseInertiaForRotationInlined(rotation);

	/// <summary>
	/// GetInverseInertiaForRotation(inRotation) multiplied by inScale, as the contact constraint callers need it
	/// </summary>
	// Port: the callers multiply the result by a float immediately; doing it here builds the scaled matrix in the caller's return slot instead of a temporary that is then copied through the multiply. Same arithmetic: inScale * matrix is matrix * inScale.
	[MethodImpl(MethodImplOptions.NoInlining)]
	public Mat44 GetScaledInverseInertiaForRotation(Mat44Arg rotation, float scale)
	{
		// Port: only the 3x3 part is returned scaled; the callers only use Multiply3x3 on the result, so the fourth column (which the source scales to (0, 0, 0, inScale)) is returned as zero and its multiply and constant load are not emitted.
		Mat44 inverseInertia = GetInverseInertiaForRotationInlined(rotation);
		Vec4 multiplier = Vec4.sReplicate(scale);
		return new Mat44(inverseInertia.GetColumn4(0) * multiplier, inverseInertia.GetColumn4(1) * multiplier, inverseInertia.GetColumn4(2) * multiplier, Vec4.sZero());
	}

	/// <summary>Same as GetScaledInverseInertiaForRotation, forced inline</summary>
	// Port: for the position solve, which the C++ inlines it into; the setup callers (TemplatedGetContactsFromCache, TemplatedAddContactConstraint) keep the out of line version.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Mat44 GetScaledInverseInertiaForRotationInlined(Mat44Arg rotation, float scale) => GetInverseInertiaForRotationInlined(rotation) * scale;

	/// <summary>Same as GetInverseInertiaForRotation, forced inline</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Mat44 GetInverseInertiaForRotationInlined(Mat44Arg inRotation)
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(_cachedMotionType == EMotionType.Dynamic);
#endif

		Mat44 rotation = inRotation.Multiply3x3(Mat44.sRotation(_inertiaRotation));
#if JPH_USE_NEON
		// Port: multiply by lane instead of splat then multiply, as clang does.
		Mat44 rotationMulScaleTransposed = new(AdvSimd.MultiplyBySelectedScalar(rotation.GetColumn4(0).mValue, _invInertiaDiagonal.mValue, 0), AdvSimd.MultiplyBySelectedScalar(rotation.GetColumn4(1).mValue, _invInertiaDiagonal.mValue, 1), AdvSimd.MultiplyBySelectedScalar(rotation.GetColumn4(2).mValue, _invInertiaDiagonal.mValue, 2), new Vec4(0, 0, 0, 1));
#else
		Mat44 rotationMulScaleTransposed = new Mat44(_invInertiaDiagonal.SplatX() * rotation.GetColumn4(0), _invInertiaDiagonal.SplatY() * rotation.GetColumn4(1), _invInertiaDiagonal.SplatZ() * rotation.GetColumn4(2), new Vec4(0, 0, 0, 1));
#endif
		Mat44 inverseInertia = rotation.Multiply3x3RightTransposed(rotationMulScaleTransposed);

		// We need to mask out both the rows and columns of DOFs that are not allowed
		Vec4 angularDofsMask = GetAngularDOFsMask().ReinterpretAsFloat();
		inverseInertia.SetColumn4(0, Vec4.sAnd(inverseInertia.GetColumn4(0), Vec4.sAnd(angularDofsMask, angularDofsMask.SplatX())));
		inverseInertia.SetColumn4(1, Vec4.sAnd(inverseInertia.GetColumn4(1), Vec4.sAnd(angularDofsMask, angularDofsMask.SplatY())));
		inverseInertia.SetColumn4(2, Vec4.sAnd(inverseInertia.GetColumn4(2), Vec4.sAnd(angularDofsMask, angularDofsMask.SplatZ())));

		return inverseInertia;
	}

	/// <summary>
	/// Multiply a vector with the inverse world space inertia tensor (\f$I_{world}^{-1}\f$). Zero if object is static or kinematic.
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec3 MultiplyWorldSpaceInverseInertiaByVector(QuatArg bodyRotation, Vec3Arg inV)
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(_cachedMotionType == EMotionType.Dynamic);
#endif

		// Mask out columns of DOFs that are not allowed
		Vec3 angularDofsMask = new(GetAngularDOFsMask().ReinterpretAsFloat());
		Vec3 v = Vec3.sAnd(inV, angularDofsMask);

		// Multiply vector by inverse inertia
		Mat44 rotation = Mat44.sRotation(bodyRotation * _inertiaRotation);
		Vec3 result = rotation.Multiply3x3(_invInertiaDiagonal * rotation.Multiply3x3Transposed(v));

		// Mask out rows of DOFs that are not allowed
		return Vec3.sAnd(result, angularDofsMask);
	}

	/// <summary>
	/// Velocity of point inPoint (in center of mass space, e.g. on the surface of the body) of the body (unit: m/s)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec3 GetPointVelocityCOM(Vec3Arg pointRelativeToCOM) => _linearVelocity + _angularVelocity.Cross(pointRelativeToCOM);

	// Get the total amount of force applied to the center of mass this time step (through Body::AddForce calls). Note that it will reset to zero after PhysicsSystem::Update.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec3 GetAccumulatedForce() => Vec3.sLoadFloat3Unsafe(_force);

	// Get the total amount of torque applied to the center of mass this time step (through Body::AddForce/Body::AddTorque calls). Note that it will reset to zero after PhysicsSystem::Update.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec3 GetAccumulatedTorque() => Vec3.sLoadFloat3Unsafe(_torque);

	// Reset the total accumulated force, note that this will be done automatically after every time step.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void ResetForce() => _force = new Float3(0, 0, 0);

	// Reset the total accumulated torque, note that this will be done automatically after every time step.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void ResetTorque() => _torque = new Float3(0, 0, 0);

	// Reset the current velocity and accumulated force and torque.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void ResetMotion()
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sVelocityAccess(), BodyAccess.EAccess.ReadWrite));
#endif
		_linearVelocity = _angularVelocity = Vec3.sZero();
		_force = _torque = new Float3(0, 0, 0);
	}

	/// <summary>
	/// Returns a vector where the linear components that are not allowed by mAllowedDOFs are set to 0 and the rest to 0xffffffff
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public UVec4 GetLinearDOFsMask()
	{
		UVec4 mask = new((uint32)EAllowedDOFs.TranslationX, (uint32)EAllowedDOFs.TranslationY, (uint32)EAllowedDOFs.TranslationZ, 0);
		return UVec4.sEquals(UVec4.sAnd(UVec4.sReplicate((uint32)_allowedDOFs), mask), mask);
	}

	/// <summary>
	/// Takes a translation vector inV and returns a vector where the components that are not allowed by mAllowedDOFs are set to 0
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec3 LockTranslation(Vec3Arg v) => Vec3.sAnd(v, new Vec3(GetLinearDOFsMask().ReinterpretAsFloat()));

	/// <summary>
	/// Returns a vector where the angular components that are not allowed by mAllowedDOFs are set to 0 and the rest to 0xffffffff
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public UVec4 GetAngularDOFsMask()
	{
		UVec4 mask = new((uint32)EAllowedDOFs.RotationX, (uint32)EAllowedDOFs.RotationY, (uint32)EAllowedDOFs.RotationZ, 0);
		return UVec4.sEquals(UVec4.sAnd(UVec4.sReplicate((uint32)_allowedDOFs), mask), mask);
	}

	/// <summary>
	/// Takes an angular velocity / torque vector inV and returns a vector where the components that are not allowed by mAllowedDOFs are set to 0
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec3 LockAngular(Vec3Arg v) => Vec3.sAnd(v, new Vec3(GetAngularDOFsMask().ReinterpretAsFloat()));

	/// <summary>
	/// Used only when this body is dynamic and colliding. Override for the number of solver velocity iterations to run, 0 means use the default in PhysicsSettings::mNumVelocitySteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	public void SetNumVelocityStepsOverride(uint n)
	{
		JPH.Assert(n < 256);
		_numVelocityStepsOverride = (uint8)n;
	}

	public uint GetNumVelocityStepsOverride() => _numVelocityStepsOverride;

	/// <summary>
	/// Used only when this body is dynamic and colliding. Override for the number of solver position iterations to run, 0 means use the default in PhysicsSettings::mNumPositionSteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	public void SetNumPositionStepsOverride(uint n)
	{
		JPH.Assert(n < 256);
		_numPositionStepsOverride = (uint8)n;
	}

	public uint GetNumPositionStepsOverride() => _numPositionStepsOverride;


	////////////////////////////////////////////////////////////
	// FUNCTIONS BELOW THIS LINE ARE FOR INTERNAL USE ONLY
	////////////////////////////////////////////////////////////

	// @name Update linear and angular velocity (used during constraint solving)
	// @{
	public void ApplyLinearVelocityStep(Vec3Arg linearVelocity)
	{
		// JPH_DET_LOG removed: determinism log pinned off
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sVelocityAccess(), BodyAccess.EAccess.ReadWrite));
#endif
#if JPH_ENABLE_ASSERTS
		JPH.Assert(_cachedMotionType == EMotionType.Dynamic);
#endif
		JPH.Assert(!linearVelocity.IsNaN());
		_linearVelocity = LockTranslation(linearVelocity);
	}

	public void AddLinearVelocityStep(Vec3Arg linearVelocityChange) => ApplyLinearVelocityStep(_linearVelocity + linearVelocityChange);

	public void SubLinearVelocityStep(Vec3Arg linearVelocityChange) => ApplyLinearVelocityStep(_linearVelocity - linearVelocityChange);

	public void ApplyAngularVelocityStep(Vec3Arg angularVelocity)
	{
		// JPH_DET_LOG removed: determinism log pinned off
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sVelocityAccess(), BodyAccess.EAccess.ReadWrite));
#endif
#if JPH_ENABLE_ASSERTS
		JPH.Assert(_cachedMotionType == EMotionType.Dynamic);
#endif
		JPH.Assert(!angularVelocity.IsNaN());
		_angularVelocity = angularVelocity;
	}

	public void AddAngularVelocityStep(Vec3Arg angularVelocityChange) => ApplyAngularVelocityStep(_angularVelocity + angularVelocityChange);

	public void SubAngularVelocityStep(Vec3Arg angularVelocityChange) => ApplyAngularVelocityStep(_angularVelocity - angularVelocityChange);
	// @}

	/// <summary>
	/// Apply the gyroscopic force (aka Dzhanibekov effect, see https://en.wikipedia.org/wiki/Tennis_racket_theorem)
	/// </summary>
	public void ApplyGyroscopicForceInternal(QuatArg bodyRotation, float deltaTime)
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sVelocityAccess(), BodyAccess.EAccess.ReadWrite));
#endif
#if JPH_ENABLE_ASSERTS
		JPH.Assert(_cachedBodyType == EBodyType.RigidBody);
#endif
#if JPH_ENABLE_ASSERTS
		JPH.Assert(_cachedMotionType == EMotionType.Dynamic);
#endif

		// Calculate local space inertia tensor (a diagonal in local space)
		UVec4 isZero = Vec3.sEquals(_invInertiaDiagonal, Vec3.sZero());
		Vec3 denominator = Vec3.sSelect(_invInertiaDiagonal, Vec3.sOne(), isZero);
		Vec3 nominator = Vec3.sSelect(Vec3.sOne(), Vec3.sZero(), isZero);
		Vec3 localInertia = nominator / denominator; // Avoid dividing by zero, inertia in this axis will be zero

		// Calculate local space angular momentum
		Quat inertiaSpaceToWorldSpace = bodyRotation * _inertiaRotation;
		Vec3 localAngularVelocity = inertiaSpaceToWorldSpace.InverseRotate(_angularVelocity);
		Vec3 localMomentum = localInertia * localAngularVelocity;

		// The gyroscopic force applies a torque: T = -w x I w where w is angular velocity and I the inertia tensor
		// Calculate the new angular momentum by applying the gyroscopic force and make sure the new magnitude is the same as the old one
		// to avoid introducing energy into the system due to the Euler step
		Vec3 newLocalMomentum = localMomentum - deltaTime * localAngularVelocity.Cross(localMomentum);
		float newLocalMomentumLenSq = newLocalMomentum.LengthSq();
		newLocalMomentum = newLocalMomentumLenSq > 0.0f? newLocalMomentum * Sqrt(localMomentum.LengthSq() / newLocalMomentumLenSq) : Vec3.sZero();

		// Convert back to world space angular velocity
		_angularVelocity = inertiaSpaceToWorldSpace * (_invInertiaDiagonal * newLocalMomentum);
	}

	/// <summary>
	/// Apply all accumulated forces, torques and drag (should only be called by the PhysicsSystem)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)] // Perf: the source's compiler inlines it into its caller in the physics step jobs
	public void ApplyForceTorqueAndDragInternal(QuatArg bodyRotation, Vec3Arg gravity, float deltaTime)
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sVelocityAccess(), BodyAccess.EAccess.ReadWrite));
#endif
#if JPH_ENABLE_ASSERTS
		JPH.Assert(_cachedBodyType == EBodyType.RigidBody);
#endif
#if JPH_ENABLE_ASSERTS
		JPH.Assert(_cachedMotionType == EMotionType.Dynamic);
#endif

		// Update linear velocity
		_linearVelocity = LockTranslation(_linearVelocity + deltaTime * (_gravityFactor * gravity + _invMass * GetAccumulatedForce()));

		// Update angular velocity
		_angularVelocity += deltaTime * MultiplyWorldSpaceInverseInertiaByVector(bodyRotation, GetAccumulatedTorque());

		// Linear damping: dv/dt = -c * v
		// Solution: v(t) = v(0) * e^(-c * t) or v2 = v1 * e^(-c * dt)
		// Taylor expansion of e^(-c * dt) = 1 - c * dt + ...
		// Since dt is usually in the order of 1/60 and c is a low number too this approximation is good enough
		_linearVelocity *= (0.0f < 1.0f - _linearDamping * deltaTime ? 1.0f - _linearDamping * deltaTime : 0.0f);
		_angularVelocity *= (0.0f < 1.0f - _angularDamping * deltaTime ? 1.0f - _angularDamping * deltaTime : 0.0f);

		// Clamp velocities
		ClampLinearVelocity();
		ClampAngularVelocity();
	}

	/// <summary>
	/// Access to the island index
	/// </summary>
	public uint32 GetIslandIndexInternal() => _islandIndex;

	public void SetIslandIndexInternal(uint32 index) => _islandIndex = index;

	/// <summary>
	/// Access to the index in the active bodies array
	/// </summary>
	public uint32 GetIndexInActiveBodiesInternal() => Volatile.Read(ref _indexInActiveBodies);

#if JPH_DOUBLE_PRECISION
	public DVec3 GetSleepTestOffset()
	{
		return DVec3.sLoadDouble3Unsafe(_sleepTestOffset);
	}
#endif // JPH_DOUBLE_PRECISION

	/// <summary>
	/// Reset spheres to center around inPoints with radius 0
	/// </summary>
	public void ResetSleepTestSpheres(ReadOnlySpan<RVec3> points)
	{
#if JPH_DOUBLE_PRECISION
		// Make spheres relative to the first point and initialize them to zero radius
		DVec3 offset = points[0];
		offset.StoreDouble3(_sleepTestOffset);
		_sleepTestSpheres[0] = new Sphere(Vec3.sZero(), 0.0f);
		for (int i = 1; i < 3; ++i)
			_sleepTestSpheres[i] = new Sphere((Vec3)(points[i] - offset), 0.0f);
#else
		// Initialize the spheres to zero radius around the supplied points
		for (int i = 0; i < 3; ++i)
			_sleepTestSpheres[i] = new Sphere(points[i], 0.0f);
#endif

		_sleepTestTimer = 0.0f;
	}

	/// <summary>
	/// Reset the sleep test timer without resetting the sleep test spheres
	/// </summary>
	public void ResetSleepTestTimer() => _sleepTestTimer = 0.0f;

	/// <summary>
	/// Accumulate sleep time and return if a body can go to sleep
	/// </summary>
	public ECanSleep AccumulateSleepTime(float deltaTime, float timeBeforeSleep)
	{
		_sleepTestTimer += deltaTime;
		return _sleepTestTimer >= timeBeforeSleep? ECanSleep.CanSleep : ECanSleep.CannotSleep;
	}

	/// <summary>
	/// Saving state for replay
	/// </summary>
	public void SaveState(StateRecorder stream)
	{
		// Only write properties that can change at runtime
		stream.Write(_linearVelocity);
		stream.Write(_angularVelocity);
		stream.Write(_force);
		stream.Write(_torque);
#if JPH_DOUBLE_PRECISION
		stream.Write(_sleepTestOffset);
#endif // JPH_DOUBLE_PRECISION
		stream.WriteBytes(MemoryMarshal.AsBytes(_sleepTestSpheres.AsSpan()));
		stream.Write(_sleepTestTimer);
		stream.Write(_allowSleeping);
	}

	/// <summary>
	/// Restoring state for replay
	/// </summary>
	public void RestoreState(StateRecorder stream)
	{
		stream.Read(ref _linearVelocity);
		stream.Read(ref _angularVelocity);
		stream.Read(ref _force);
		stream.Read(ref _torque);
#if JPH_DOUBLE_PRECISION
		stream.Read(out _sleepTestOffset);
#endif // JPH_DOUBLE_PRECISION
		stream.ReadBytes(MemoryMarshal.AsBytes(_sleepTestSpheres.AsSpan()));
		stream.Read(ref _sleepTestTimer);
		stream.Read(ref _allowSleeping);
	}

	/// <summary>
	/// Constant indicating that body is not active
	/// </summary>
	public const uint32 cInactiveIndex = unchecked((uint32)(-1));

	// 1st cache line
	// 16 byte aligned
	/// <summary>
	/// World space linear velocity of the center of mass (m/s)
	/// </summary>
	[FieldOffset(0)]
	internal Vec3 _linearVelocity = Vec3.sZero();
	/// <summary>
	/// World space angular velocity (rad/s)
	/// </summary>
	[FieldOffset(16)]
	internal Vec3 _angularVelocity = Vec3.sZero();
	/// <summary>
	/// Diagonal of inverse inertia matrix: D
	/// </summary>
	[FieldOffset(32)]
	internal Vec3 _invInertiaDiagonal;
	/// <summary>
	/// Rotation (R) that takes inverse inertia diagonal to local space: Ibody^-1 = R * D * R^-1
	/// </summary>
	[FieldOffset(48)]
	internal Quat _inertiaRotation;

	// 2nd cache line
	// 4 byte aligned
	/// <summary>
	/// Accumulated world space force (N). Note loaded through intrinsics so ensure that the 4 bytes after this are readable!
	/// </summary>
	[FieldOffset(72)]
	internal Float3 _force = new(0, 0, 0);
	/// <summary>
	/// Accumulated world space torque (N m). Note loaded through intrinsics so ensure that the 4 bytes after this are readable!
	/// </summary>
	[FieldOffset(84)]
	internal Float3 _torque = new(0, 0, 0);
	/// <summary>
	/// Inverse mass of the object (1/kg)
	/// </summary>
	[FieldOffset(64)]
	internal float _invMass;
	/// <summary>
	/// Linear damping: dv/dt = -c * v. Value should be zero or positive and is usually close to 0.
	/// </summary>
	[FieldOffset(96)]
	internal float _linearDamping;
	/// <summary>
	/// Angular damping: dw/dt = -c * w. Value should be zero or positive and is usually close to 0.
	/// </summary>
	[FieldOffset(100)]
	internal float _angularDamping;
	/// <summary>
	/// Maximum linear velocity that this body can reach (m/s)
	/// </summary>
	[FieldOffset(104)]
	internal float _maxLinearVelocity;
	/// <summary>
	/// Maximum angular velocity that this body can reach (rad/s)
	/// </summary>
	[FieldOffset(108)]
	internal float _maxAngularVelocity;
	/// <summary>
	/// Factor to multiply gravity with
	/// </summary>
	[FieldOffset(112)]
	internal float _gravityFactor;
	/// <summary>
	/// If the body is active, this is the index in the active body list or cInactiveIndex if it is not active (note that there are 2 lists, one for rigid and one for soft bodies). Only modified while holding BodyManager::mActiveBodiesMutex but it is read without lock (see BodyManager::AddBodyToActiveBodies) so accessed atomically using relaxed memory order.
	/// </summary>
	[FieldOffset(116)]
	internal uint32 _indexInActiveBodies = cInactiveIndex;
	/// <summary>
	/// Index of the island that this body is part of, when the body has not yet been updated or is not active this is cInactiveIndex
	/// </summary>
	[FieldOffset(120)]
	internal uint32 _islandIndex = cInactiveIndex;

	// 1 byte aligned
	/// <summary>
	/// Motion quality, or how well it detects collisions when it has a high velocity
	/// </summary>
	[FieldOffset(69)]
	internal EMotionQuality _motionQuality;
	/// <summary>
	/// If this body can go to sleep
	/// </summary>
	[FieldOffset(70)]
	internal bool _allowSleeping;
	/// <summary>
	/// Allowed degrees of freedom for this body
	/// </summary>
	[FieldOffset(68)]
	internal EAllowedDOFs _allowedDOFs = EAllowedDOFs.All;
	/// <summary>
	/// Used only when this body is dynamic and colliding. Override for the number of solver velocity iterations to run, 0 means use the default in PhysicsSettings::mNumVelocitySteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	[FieldOffset(71)]
	internal uint8 _numVelocityStepsOverride = 0;
	/// <summary>
	/// Used only when this body is dynamic and colliding. Override for the number of solver position iterations to run, 0 means use the default in PhysicsSettings::mNumPositionSteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	[FieldOffset(128)]
	internal uint8 _numPositionStepsOverride = 0;

	// 3rd cache line (least frequently used)
	// 4 byte aligned (or 8 byte if running in double precision)
#if JPH_DOUBLE_PRECISION
	/// <summary>
	/// mSleepTestSpheres are relative to this offset to prevent floating point inaccuracies. Warning: Loaded using sLoadDouble3Unsafe which will read 8 extra bytes.
	/// </summary>
	[FieldOffset(144)]
	internal Double3 _sleepTestOffset;
#endif // JPH_DOUBLE_PRECISION
	/// <summary>
	/// Measure motion for 3 points on the body to see if it is resting: COM, COM + largest bounding box axis, COM + second largest bounding box axis
	/// </summary>
	[FieldOffset(136)]
	internal Sphere[] _sleepTestSpheres = new Sphere[3];
	/// <summary>
	/// How long this body has been within the movement tolerance
	/// </summary>
	[FieldOffset(124)]
	internal float _sleepTestTimer;

#if JPH_ENABLE_ASSERTS
	/// <summary>
	/// Copied from Body::mBodyType and cached for asserting purposes
	/// </summary>
	[FieldOffset(129)]
	internal EBodyType _cachedBodyType;
	/// <summary>
	/// Copied from Body::mMotionType and cached for asserting purposes
	/// </summary>
	[FieldOffset(130)]
	internal EMotionType _cachedMotionType;
#endif
}
