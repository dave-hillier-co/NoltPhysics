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

	public MotionProperties(MotionProperties inRHS)
	{
		mLinearVelocity = inRHS.mLinearVelocity;
		mAngularVelocity = inRHS.mAngularVelocity;
		mInvInertiaDiagonal = inRHS.mInvInertiaDiagonal;
		mInertiaRotation = inRHS.mInertiaRotation;
		mForce = inRHS.mForce;
		mTorque = inRHS.mTorque;
		mInvMass = inRHS.mInvMass;
		mLinearDamping = inRHS.mLinearDamping;
		mAngularDamping = inRHS.mAngularDamping;
		mMaxLinearVelocity = inRHS.mMaxLinearVelocity;
		mMaxAngularVelocity = inRHS.mMaxAngularVelocity;
		mGravityFactor = inRHS.mGravityFactor;
		mIndexInActiveBodies = inRHS.mIndexInActiveBodies;
		mIslandIndex = inRHS.mIslandIndex;
		mMotionQuality = inRHS.mMotionQuality;
		mAllowSleeping = inRHS.mAllowSleeping;
		mAllowedDOFs = inRHS.mAllowedDOFs;
		mNumVelocityStepsOverride = inRHS.mNumVelocityStepsOverride;
		mNumPositionStepsOverride = inRHS.mNumPositionStepsOverride;
#if JPH_DOUBLE_PRECISION
		mSleepTestOffset = inRHS.mSleepTestOffset;
#endif // JPH_DOUBLE_PRECISION
		for (int i = 0; i < 3; ++i)
			mSleepTestSpheres[i] = inRHS.mSleepTestSpheres[i];
		mSleepTestTimer = inRHS.mSleepTestTimer;
#if JPH_ENABLE_ASSERTS
		mCachedBodyType = inRHS.mCachedBodyType;
		mCachedMotionType = inRHS.mCachedMotionType;
#endif
	}

	/// <summary>
	/// Motion quality, or how well it detects collisions when it has a high velocity
	/// </summary>
	public EMotionQuality GetMotionQuality()
	{
		return mMotionQuality;
	}

	/// <summary>
	/// Get the allowed degrees of freedom that this body has (this can be changed by calling SetMassProperties)
	/// </summary>
	public EAllowedDOFs GetAllowedDOFs()
	{
		return mAllowedDOFs;
	}

	/// <summary>
	/// If this body can go to sleep.
	/// </summary>
	public bool GetAllowSleeping()
	{
		return mAllowSleeping;
	}

	/// <summary>
	/// Get world space linear velocity of the center of mass
	/// </summary>
	public Vec3 GetLinearVelocity()
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sVelocityAccess(), BodyAccess.EAccess.Read));
#endif
		return mLinearVelocity;
	}

	/// <summary>
	/// Set world space linear velocity of the center of mass.
	/// Note that it is illegal to set a non-zero linear velocity on a sleeping body without waking it up afterwards.
	/// If you want the body to wake up when it is sleeping, use BodyInterface::SetLinearVelocity instead.
	/// </summary>
	public void SetLinearVelocity(Vec3Arg inLinearVelocity)
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sVelocityAccess(), BodyAccess.EAccess.ReadWrite));
#endif
		JPH.Assert(inLinearVelocity.Length() <= mMaxLinearVelocity);
		mLinearVelocity = LockTranslation(inLinearVelocity);
	}

	/// <summary>
	/// Set world space linear velocity of the center of mass, will make sure the value is clamped against the maximum linear velocity.
	/// Note that it is illegal to set a non-zero linear velocity on a sleeping body without waking it up afterwards.
	/// If you want the body to wake up when it is sleeping, use BodyInterface::SetLinearVelocity instead.
	/// </summary>
	public void SetLinearVelocityClamped(Vec3Arg inLinearVelocity)
	{
		mLinearVelocity = LockTranslation(inLinearVelocity);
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
		return mAngularVelocity;
	}

	/// <summary>
	/// Set world space angular velocity of the center of mass.
	/// Note that it is illegal to set a non-zero angular velocity on a sleeping body without waking it up afterwards.
	/// If you want the body to wake up when it is sleeping, use BodyInterface::SetAngularVelocity instead.
	/// </summary>
	public void SetAngularVelocity(Vec3Arg inAngularVelocity)
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sVelocityAccess(), BodyAccess.EAccess.ReadWrite));
#endif
		JPH.Assert(inAngularVelocity.Length() <= mMaxAngularVelocity);
		mAngularVelocity = LockAngular(inAngularVelocity);
	}

	/// <summary>
	/// Set world space angular velocity of the center of mass, will make sure the value is clamped against the maximum angular velocity.
	/// Note that it is illegal to set a non-zero angular velocity on a sleeping body without waking it up afterwards.
	/// If you want the body to wake up when it is sleeping, use BodyInterface::SetAngularVelocity instead.
	/// </summary>
	public void SetAngularVelocityClamped(Vec3Arg inAngularVelocity)
	{
		mAngularVelocity = LockAngular(inAngularVelocity);
		ClampAngularVelocity();
	}

	/// <summary>
	/// Set velocity of body such that it will be rotate/translate by inDeltaPosition/Rotation in inDeltaTime seconds.
	/// Note that it is illegal to provide non-zero delta position/rotation on a sleeping body without waking it up afterwards.
	/// If you want the body to wake up when it is sleeping, use BodyInterface::MoveKinematic instead.
	/// </summary>
	public void MoveKinematic(Vec3Arg inDeltaPosition, QuatArg inDeltaRotation, float inDeltaTime)
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sVelocityAccess(), BodyAccess.EAccess.ReadWrite));
#endif
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sPositionAccess(), BodyAccess.EAccess.Read));
#endif
#if JPH_ENABLE_ASSERTS
		JPH.Assert(mCachedBodyType == EBodyType.RigidBody);
#endif
#if JPH_ENABLE_ASSERTS
		JPH.Assert(mCachedMotionType != EMotionType.Static);
#endif

		// Calculate required linear velocity
		mLinearVelocity = LockTranslation(inDeltaPosition / inDeltaTime);

		// Calculate required angular velocity
		mAngularVelocity = LockAngular(inDeltaRotation.GetAngularVelocity(inDeltaTime));
	}

	// @name Velocity limits
	// @{

	/// <summary>
	/// Maximum linear velocity that a body can achieve. Used to prevent the system from exploding.
	/// </summary>
	public float GetMaxLinearVelocity()
	{
		return mMaxLinearVelocity;
	}

	public void SetMaxLinearVelocity(float inLinearVelocity)
	{
		JPH.Assert(inLinearVelocity >= 0.0f);
		mMaxLinearVelocity = inLinearVelocity;
	}

	/// <summary>
	/// Maximum angular velocity that a body can achieve. Used to prevent the system from exploding.
	/// </summary>
	public float GetMaxAngularVelocity()
	{
		return mMaxAngularVelocity;
	}

	public void SetMaxAngularVelocity(float inAngularVelocity)
	{
		JPH.Assert(inAngularVelocity >= 0.0f);
		mMaxAngularVelocity = inAngularVelocity;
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

		float len_sq = mLinearVelocity.LengthSq();
		JPH.Assert(float.IsFinite(len_sq));
		if (len_sq > Square(mMaxLinearVelocity))
			mLinearVelocity *= mMaxLinearVelocity / Sqrt(len_sq);
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)] // Perf: the source's compiler inlines it into its caller in the physics step jobs
	public void ClampAngularVelocity()
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sVelocityAccess(), BodyAccess.EAccess.ReadWrite));
#endif

		float len_sq = mAngularVelocity.LengthSq();
		JPH.Assert(float.IsFinite(len_sq));
		if (len_sq > Square(mMaxAngularVelocity))
			mAngularVelocity *= mMaxAngularVelocity / Sqrt(len_sq);
	}

	/// <summary>
	/// Get linear damping: dv/dt = -c * v. c. Value should be zero or positive and is usually close to 0.
	/// </summary>
	public float GetLinearDamping()
	{
		return mLinearDamping;
	}

	public void SetLinearDamping(float inLinearDamping)
	{
		JPH.Assert(inLinearDamping >= 0.0f);
		mLinearDamping = inLinearDamping;
	}

	/// <summary>
	/// Get angular damping: dw/dt = -c * w. c. Value should be zero or positive and is usually close to 0.
	/// </summary>
	public float GetAngularDamping()
	{
		return mAngularDamping;
	}

	public void SetAngularDamping(float inAngularDamping)
	{
		JPH.Assert(inAngularDamping >= 0.0f);
		mAngularDamping = inAngularDamping;
	}

	/// <summary>
	/// Get gravity factor (1 = normal gravity, 0 = no gravity)
	/// </summary>
	public float GetGravityFactor()
	{
		return mGravityFactor;
	}

	public void SetGravityFactor(float inGravityFactor)
	{
		mGravityFactor = inGravityFactor;
	}

	/// <summary>
	/// Set the mass and inertia tensor
	/// </summary>
	public void SetMassProperties(EAllowedDOFs inAllowedDOFs, in MassProperties inMassProperties)
	{
		// Store allowed DOFs
		mAllowedDOFs = inAllowedDOFs;

		// Decompose DOFs
		uint allowed_translation_axis = (uint)inAllowedDOFs & 0b111;
		uint allowed_rotation_axis = ((uint)inAllowedDOFs >> 3) & 0b111;

		// Set inverse mass
		if (allowed_translation_axis == 0)
		{
			// No translation possible
			mInvMass = 0.0f;
		}
		else
		{
			JPH.Assert(inMassProperties.mMass > 0.0f, "Invalid mass. " +
				"Some shapes like MeshShape or TriangleShape cannot calculate mass automatically, " +
				"in this case you need to provide it by setting BodyCreationSettings::mOverrideMassProperties and mMassPropertiesOverride.");
			mInvMass = 1.0f / inMassProperties.mMass;
		}

		if (allowed_rotation_axis == 0)
		{
			// No rotation possible
			mInvInertiaDiagonal = Vec3.sZero();
			mInertiaRotation = Quat.sIdentity();
		}
		else
		{
			// Set inverse inertia
			Mat44 rotation;
			Vec3 diagonal = new Vec3();
			if (inMassProperties.DecomposePrincipalMomentsOfInertia(out rotation, ref diagonal)
				&& !(diagonal / (inMassProperties.mMass < 1.0e-12f ? 1.0e-12f : inMassProperties.mMass)).IsNearZero()) // Inertia scales linearly with mass, so make the check relative to the mass (diagonal / mass has unit m^2)
			{
				mInvInertiaDiagonal = diagonal.Reciprocal();
				mInertiaRotation = rotation.GetQuaternion();
			}
			else
			{
				// Failed! Fall back to inertia tensor of sphere with radius 1.
				mInvInertiaDiagonal = Vec3.sReplicate(2.5f * mInvMass);
				mInertiaRotation = Quat.sIdentity();
			}
		}

		JPH.Assert(mInvMass != 0.0f || mInvInertiaDiagonal != Vec3.sZero(), "Can't lock all axes, use a static body for this. This will crash with a division by zero later!");
	}

	/// <summary>
	/// Get inverse mass (1 / mass). Should only be called on a dynamic object (static or kinematic bodies have infinite mass so should be treated as 1 / mass = 0)
	/// </summary>
	public float GetInverseMass()
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(mCachedMotionType == EMotionType.Dynamic);
#endif
		return mInvMass;
	}

	public float GetInverseMassUnchecked()
	{
		return mInvMass;
	}

	/// <summary>
	/// Set the inverse mass (1 / mass).
	/// Note that mass and inertia are linearly related (e.g. inertia of a sphere with mass m and radius r is \f$2/5 \: m \: r^2\f$).
	/// If you change mass, inertia should probably change as well. You can use ScaleToMass to update mass and inertia at the same time.
	/// If all your translation degrees of freedom are restricted, make sure this is zero (see EAllowedDOFs).
	/// </summary>
	public void SetInverseMass(float inInverseMass)
	{
		mInvMass = inInverseMass;
	}

	/// <summary>
	/// Diagonal of inverse inertia matrix: D. Should only be called on a dynamic object (static or kinematic bodies have infinite mass so should be treated as D = 0)
	/// </summary>
	public Vec3 GetInverseInertiaDiagonal()
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(mCachedMotionType == EMotionType.Dynamic);
#endif
		return mInvInertiaDiagonal;
	}

	/// <summary>
	/// Rotation (R) that takes inverse inertia diagonal to local space: \f$I_{body}^{-1} = R \: D \: R^{-1}\f$
	/// </summary>
	public Quat GetInertiaRotation()
	{
		return mInertiaRotation;
	}

	/// <summary>
	/// Set the inverse inertia tensor in local space by setting the diagonal and the rotation: \f$I_{body}^{-1} = R \: D \: R^{-1}\f$.
	/// Note that mass and inertia are linearly related (e.g. inertia of a sphere with mass m and radius r is \f$2/5 \: m \: r^2\f$).
	/// If you change inertia, mass should probably change as well. You can use ScaleToMass to update mass and inertia at the same time.
	/// If all your rotation degrees of freedom are restricted, make sure this is zero (see EAllowedDOFs).
	/// </summary>
	public void SetInverseInertia(Vec3Arg inDiagonal, QuatArg inRot)
	{
		mInvInertiaDiagonal = inDiagonal;
		mInertiaRotation = inRot;
	}

	/// <summary>
	/// Sets the mass to inMass and scale the inertia tensor based on the ratio between the old and new mass.
	/// Note that this only works when the current mass is finite (i.e. the body is dynamic and translational degrees of freedom are not restricted).
	/// </summary>
	public void ScaleToMass(float inMass)
	{
		JPH.Assert(mInvMass > 0.0f, "Body must have finite mass");
		JPH.Assert(inMass > 0.0f, "New mass cannot be zero");

		float new_inv_mass = 1.0f / inMass;
		mInvInertiaDiagonal *= new_inv_mass / mInvMass;
		mInvMass = new_inv_mass;
	}

	/// <summary>
	/// Get inverse inertia matrix (\f$I_{body}^{-1}\f$). Will be a matrix of zeros for a static or kinematic object.
	/// </summary>
	public Mat44 GetLocalSpaceInverseInertia()
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(mCachedMotionType == EMotionType.Dynamic);
#endif
		return GetLocalSpaceInverseInertiaUnchecked();
	}

	/// <summary>
	/// Same as GetLocalSpaceInverseInertia() but doesn't check if the body is dynamic
	/// </summary>
	public Mat44 GetLocalSpaceInverseInertiaUnchecked()
	{
		Mat44 rotation = Mat44.sRotation(mInertiaRotation);
#if JPH_USE_NEON
		// Port: multiply by lane instead of splat then multiply, as clang does.
		Mat44 rotation_mul_scale_transposed = new Mat44(AdvSimd.MultiplyBySelectedScalar(rotation.GetColumn4(0).mValue, mInvInertiaDiagonal.mValue, 0), AdvSimd.MultiplyBySelectedScalar(rotation.GetColumn4(1).mValue, mInvInertiaDiagonal.mValue, 1), AdvSimd.MultiplyBySelectedScalar(rotation.GetColumn4(2).mValue, mInvInertiaDiagonal.mValue, 2), new Vec4(0, 0, 0, 1));
#else
		Mat44 rotation_mul_scale_transposed = new Mat44(mInvInertiaDiagonal.SplatX() * rotation.GetColumn4(0), mInvInertiaDiagonal.SplatY() * rotation.GetColumn4(1), mInvInertiaDiagonal.SplatZ() * rotation.GetColumn4(2), new Vec4(0, 0, 0, 1));
#endif
		return rotation.Multiply3x3RightTransposed(rotation_mul_scale_transposed);
	}

	/// <summary>
	/// Get inverse inertia matrix (\f$I^{-1}\f$) for a given object rotation (translation will be ignored). Zero if object is static or kinematic.
	/// </summary>
	// Port: kept out of line for the contact constraint callers (position solve and setup), which are large; the constraint parts use GetInverseInertiaForRotationInlined.
	[MethodImpl(MethodImplOptions.NoInlining)]
	public Mat44 GetInverseInertiaForRotation(Mat44Arg inRotation)
	{
		return GetInverseInertiaForRotationInlined(inRotation);
	}

	/// <summary>
	/// GetInverseInertiaForRotation(inRotation) multiplied by inScale, as the contact constraint callers need it
	/// </summary>
	// Port: the callers multiply the result by a float immediately; doing it here builds the scaled matrix in the caller's return slot instead of a temporary that is then copied through the multiply. Same arithmetic: inScale * matrix is matrix * inScale.
	[MethodImpl(MethodImplOptions.NoInlining)]
	public Mat44 GetScaledInverseInertiaForRotation(Mat44Arg inRotation, float inScale)
	{
		// Port: only the 3x3 part is returned scaled; the callers only use Multiply3x3 on the result, so the fourth column (which the source scales to (0, 0, 0, inScale)) is returned as zero and its multiply and constant load are not emitted.
		Mat44 inverse_inertia = GetInverseInertiaForRotationInlined(inRotation);
		Vec4 multiplier = Vec4.sReplicate(inScale);
		return new Mat44(inverse_inertia.GetColumn4(0) * multiplier, inverse_inertia.GetColumn4(1) * multiplier, inverse_inertia.GetColumn4(2) * multiplier, Vec4.sZero());
	}

	/// <summary>Same as GetScaledInverseInertiaForRotation, forced inline</summary>
	// Port: for the position solve, which the C++ inlines it into; the setup callers (TemplatedGetContactsFromCache, TemplatedAddContactConstraint) keep the out of line version.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Mat44 GetScaledInverseInertiaForRotationInlined(Mat44Arg inRotation, float inScale)
	{
		return GetInverseInertiaForRotationInlined(inRotation) * inScale;
	}

	/// <summary>Same as GetInverseInertiaForRotation, forced inline</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Mat44 GetInverseInertiaForRotationInlined(Mat44Arg inRotation)
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(mCachedMotionType == EMotionType.Dynamic);
#endif

		Mat44 rotation = inRotation.Multiply3x3(Mat44.sRotation(mInertiaRotation));
#if JPH_USE_NEON
		// Port: multiply by lane instead of splat then multiply, as clang does.
		Mat44 rotation_mul_scale_transposed = new Mat44(AdvSimd.MultiplyBySelectedScalar(rotation.GetColumn4(0).mValue, mInvInertiaDiagonal.mValue, 0), AdvSimd.MultiplyBySelectedScalar(rotation.GetColumn4(1).mValue, mInvInertiaDiagonal.mValue, 1), AdvSimd.MultiplyBySelectedScalar(rotation.GetColumn4(2).mValue, mInvInertiaDiagonal.mValue, 2), new Vec4(0, 0, 0, 1));
#else
		Mat44 rotation_mul_scale_transposed = new Mat44(mInvInertiaDiagonal.SplatX() * rotation.GetColumn4(0), mInvInertiaDiagonal.SplatY() * rotation.GetColumn4(1), mInvInertiaDiagonal.SplatZ() * rotation.GetColumn4(2), new Vec4(0, 0, 0, 1));
#endif
		Mat44 inverse_inertia = rotation.Multiply3x3RightTransposed(rotation_mul_scale_transposed);

		// We need to mask out both the rows and columns of DOFs that are not allowed
		Vec4 angular_dofs_mask = GetAngularDOFsMask().ReinterpretAsFloat();
		inverse_inertia.SetColumn4(0, Vec4.sAnd(inverse_inertia.GetColumn4(0), Vec4.sAnd(angular_dofs_mask, angular_dofs_mask.SplatX())));
		inverse_inertia.SetColumn4(1, Vec4.sAnd(inverse_inertia.GetColumn4(1), Vec4.sAnd(angular_dofs_mask, angular_dofs_mask.SplatY())));
		inverse_inertia.SetColumn4(2, Vec4.sAnd(inverse_inertia.GetColumn4(2), Vec4.sAnd(angular_dofs_mask, angular_dofs_mask.SplatZ())));

		return inverse_inertia;
	}

	/// <summary>
	/// Multiply a vector with the inverse world space inertia tensor (\f$I_{world}^{-1}\f$). Zero if object is static or kinematic.
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec3 MultiplyWorldSpaceInverseInertiaByVector(QuatArg inBodyRotation, Vec3Arg inV)
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(mCachedMotionType == EMotionType.Dynamic);
#endif

		// Mask out columns of DOFs that are not allowed
		Vec3 angular_dofs_mask = new Vec3(GetAngularDOFsMask().ReinterpretAsFloat());
		Vec3 v = Vec3.sAnd(inV, angular_dofs_mask);

		// Multiply vector by inverse inertia
		Mat44 rotation = Mat44.sRotation(inBodyRotation * mInertiaRotation);
		Vec3 result = rotation.Multiply3x3(mInvInertiaDiagonal * rotation.Multiply3x3Transposed(v));

		// Mask out rows of DOFs that are not allowed
		return Vec3.sAnd(result, angular_dofs_mask);
	}

	/// <summary>
	/// Velocity of point inPoint (in center of mass space, e.g. on the surface of the body) of the body (unit: m/s)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec3 GetPointVelocityCOM(Vec3Arg inPointRelativeToCOM)
	{
		return mLinearVelocity + mAngularVelocity.Cross(inPointRelativeToCOM);
	}

	// Get the total amount of force applied to the center of mass this time step (through Body::AddForce calls). Note that it will reset to zero after PhysicsSystem::Update.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec3 GetAccumulatedForce()
	{
		return Vec3.sLoadFloat3Unsafe(mForce);
	}

	// Get the total amount of torque applied to the center of mass this time step (through Body::AddForce/Body::AddTorque calls). Note that it will reset to zero after PhysicsSystem::Update.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec3 GetAccumulatedTorque()
	{
		return Vec3.sLoadFloat3Unsafe(mTorque);
	}

	// Reset the total accumulated force, note that this will be done automatically after every time step.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void ResetForce()
	{
		mForce = new Float3(0, 0, 0);
	}

	// Reset the total accumulated torque, note that this will be done automatically after every time step.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void ResetTorque()
	{
		mTorque = new Float3(0, 0, 0);
	}

	// Reset the current velocity and accumulated force and torque.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void ResetMotion()
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sVelocityAccess(), BodyAccess.EAccess.ReadWrite));
#endif
		mLinearVelocity = mAngularVelocity = Vec3.sZero();
		mForce = mTorque = new Float3(0, 0, 0);
	}

	/// <summary>
	/// Returns a vector where the linear components that are not allowed by mAllowedDOFs are set to 0 and the rest to 0xffffffff
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public UVec4 GetLinearDOFsMask()
	{
		UVec4 mask = new UVec4((uint32)EAllowedDOFs.TranslationX, (uint32)EAllowedDOFs.TranslationY, (uint32)EAllowedDOFs.TranslationZ, 0);
		return UVec4.sEquals(UVec4.sAnd(UVec4.sReplicate((uint32)mAllowedDOFs), mask), mask);
	}

	/// <summary>
	/// Takes a translation vector inV and returns a vector where the components that are not allowed by mAllowedDOFs are set to 0
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec3 LockTranslation(Vec3Arg inV)
	{
		return Vec3.sAnd(inV, new Vec3(GetLinearDOFsMask().ReinterpretAsFloat()));
	}

	/// <summary>
	/// Returns a vector where the angular components that are not allowed by mAllowedDOFs are set to 0 and the rest to 0xffffffff
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public UVec4 GetAngularDOFsMask()
	{
		UVec4 mask = new UVec4((uint32)EAllowedDOFs.RotationX, (uint32)EAllowedDOFs.RotationY, (uint32)EAllowedDOFs.RotationZ, 0);
		return UVec4.sEquals(UVec4.sAnd(UVec4.sReplicate((uint32)mAllowedDOFs), mask), mask);
	}

	/// <summary>
	/// Takes an angular velocity / torque vector inV and returns a vector where the components that are not allowed by mAllowedDOFs are set to 0
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec3 LockAngular(Vec3Arg inV)
	{
		return Vec3.sAnd(inV, new Vec3(GetAngularDOFsMask().ReinterpretAsFloat()));
	}

	/// <summary>
	/// Used only when this body is dynamic and colliding. Override for the number of solver velocity iterations to run, 0 means use the default in PhysicsSettings::mNumVelocitySteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	public void SetNumVelocityStepsOverride(uint inN)
	{
		JPH.Assert(inN < 256);
		mNumVelocityStepsOverride = (uint8)inN;
	}

	public uint GetNumVelocityStepsOverride()
	{
		return mNumVelocityStepsOverride;
	}

	/// <summary>
	/// Used only when this body is dynamic and colliding. Override for the number of solver position iterations to run, 0 means use the default in PhysicsSettings::mNumPositionSteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	public void SetNumPositionStepsOverride(uint inN)
	{
		JPH.Assert(inN < 256);
		mNumPositionStepsOverride = (uint8)inN;
	}

	public uint GetNumPositionStepsOverride()
	{
		return mNumPositionStepsOverride;
	}


	////////////////////////////////////////////////////////////
	// FUNCTIONS BELOW THIS LINE ARE FOR INTERNAL USE ONLY
	////////////////////////////////////////////////////////////

	// @name Update linear and angular velocity (used during constraint solving)
	// @{
	public void ApplyLinearVelocityStep(Vec3Arg inLinearVelocity)
	{
		// JPH_DET_LOG removed: determinism log pinned off
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sVelocityAccess(), BodyAccess.EAccess.ReadWrite));
#endif
#if JPH_ENABLE_ASSERTS
		JPH.Assert(mCachedMotionType == EMotionType.Dynamic);
#endif
		JPH.Assert(!inLinearVelocity.IsNaN());
		mLinearVelocity = LockTranslation(inLinearVelocity);
	}

	public void AddLinearVelocityStep(Vec3Arg inLinearVelocityChange)
	{
		ApplyLinearVelocityStep(mLinearVelocity + inLinearVelocityChange);
	}

	public void SubLinearVelocityStep(Vec3Arg inLinearVelocityChange)
	{
		ApplyLinearVelocityStep(mLinearVelocity - inLinearVelocityChange);
	}

	public void ApplyAngularVelocityStep(Vec3Arg inAngularVelocity)
	{
		// JPH_DET_LOG removed: determinism log pinned off
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sVelocityAccess(), BodyAccess.EAccess.ReadWrite));
#endif
#if JPH_ENABLE_ASSERTS
		JPH.Assert(mCachedMotionType == EMotionType.Dynamic);
#endif
		JPH.Assert(!inAngularVelocity.IsNaN());
		mAngularVelocity = inAngularVelocity;
	}

	public void AddAngularVelocityStep(Vec3Arg inAngularVelocityChange)
	{
		ApplyAngularVelocityStep(mAngularVelocity + inAngularVelocityChange);
	}

	public void SubAngularVelocityStep(Vec3Arg inAngularVelocityChange)
	{
		ApplyAngularVelocityStep(mAngularVelocity - inAngularVelocityChange);
	}
	// @}

	/// <summary>
	/// Apply the gyroscopic force (aka Dzhanibekov effect, see https://en.wikipedia.org/wiki/Tennis_racket_theorem)
	/// </summary>
	public void ApplyGyroscopicForceInternal(QuatArg inBodyRotation, float inDeltaTime)
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sVelocityAccess(), BodyAccess.EAccess.ReadWrite));
#endif
#if JPH_ENABLE_ASSERTS
		JPH.Assert(mCachedBodyType == EBodyType.RigidBody);
#endif
#if JPH_ENABLE_ASSERTS
		JPH.Assert(mCachedMotionType == EMotionType.Dynamic);
#endif

		// Calculate local space inertia tensor (a diagonal in local space)
		UVec4 is_zero = Vec3.sEquals(mInvInertiaDiagonal, Vec3.sZero());
		Vec3 denominator = Vec3.sSelect(mInvInertiaDiagonal, Vec3.sOne(), is_zero);
		Vec3 nominator = Vec3.sSelect(Vec3.sOne(), Vec3.sZero(), is_zero);
		Vec3 local_inertia = nominator / denominator; // Avoid dividing by zero, inertia in this axis will be zero

		// Calculate local space angular momentum
		Quat inertia_space_to_world_space = inBodyRotation * mInertiaRotation;
		Vec3 local_angular_velocity = inertia_space_to_world_space.InverseRotate(mAngularVelocity);
		Vec3 local_momentum = local_inertia * local_angular_velocity;

		// The gyroscopic force applies a torque: T = -w x I w where w is angular velocity and I the inertia tensor
		// Calculate the new angular momentum by applying the gyroscopic force and make sure the new magnitude is the same as the old one
		// to avoid introducing energy into the system due to the Euler step
		Vec3 new_local_momentum = local_momentum - inDeltaTime * local_angular_velocity.Cross(local_momentum);
		float new_local_momentum_len_sq = new_local_momentum.LengthSq();
		new_local_momentum = new_local_momentum_len_sq > 0.0f? new_local_momentum * Sqrt(local_momentum.LengthSq() / new_local_momentum_len_sq) : Vec3.sZero();

		// Convert back to world space angular velocity
		mAngularVelocity = inertia_space_to_world_space * (mInvInertiaDiagonal * new_local_momentum);
	}

	/// <summary>
	/// Apply all accumulated forces, torques and drag (should only be called by the PhysicsSystem)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)] // Perf: the source's compiler inlines it into its caller in the physics step jobs
	public void ApplyForceTorqueAndDragInternal(QuatArg inBodyRotation, Vec3Arg inGravity, float inDeltaTime)
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sVelocityAccess(), BodyAccess.EAccess.ReadWrite));
#endif
#if JPH_ENABLE_ASSERTS
		JPH.Assert(mCachedBodyType == EBodyType.RigidBody);
#endif
#if JPH_ENABLE_ASSERTS
		JPH.Assert(mCachedMotionType == EMotionType.Dynamic);
#endif

		// Update linear velocity
		mLinearVelocity = LockTranslation(mLinearVelocity + inDeltaTime * (mGravityFactor * inGravity + mInvMass * GetAccumulatedForce()));

		// Update angular velocity
		mAngularVelocity += inDeltaTime * MultiplyWorldSpaceInverseInertiaByVector(inBodyRotation, GetAccumulatedTorque());

		// Linear damping: dv/dt = -c * v
		// Solution: v(t) = v(0) * e^(-c * t) or v2 = v1 * e^(-c * dt)
		// Taylor expansion of e^(-c * dt) = 1 - c * dt + ...
		// Since dt is usually in the order of 1/60 and c is a low number too this approximation is good enough
		mLinearVelocity *= (0.0f < 1.0f - mLinearDamping * inDeltaTime ? 1.0f - mLinearDamping * inDeltaTime : 0.0f);
		mAngularVelocity *= (0.0f < 1.0f - mAngularDamping * inDeltaTime ? 1.0f - mAngularDamping * inDeltaTime : 0.0f);

		// Clamp velocities
		ClampLinearVelocity();
		ClampAngularVelocity();
	}

	/// <summary>
	/// Access to the island index
	/// </summary>
	public uint32 GetIslandIndexInternal()
	{
		return mIslandIndex;
	}

	public void SetIslandIndexInternal(uint32 inIndex)
	{
		mIslandIndex = inIndex;
	}

	/// <summary>
	/// Access to the index in the active bodies array
	/// </summary>
	public uint32 GetIndexInActiveBodiesInternal()
	{
		return Volatile.Read(ref mIndexInActiveBodies);
	}

#if JPH_DOUBLE_PRECISION
	public DVec3 GetSleepTestOffset()
	{
		return DVec3.sLoadDouble3Unsafe(mSleepTestOffset);
	}
#endif // JPH_DOUBLE_PRECISION

	/// <summary>
	/// Reset spheres to center around inPoints with radius 0
	/// </summary>
	public void ResetSleepTestSpheres(ReadOnlySpan<RVec3> inPoints)
	{
#if JPH_DOUBLE_PRECISION
		// Make spheres relative to the first point and initialize them to zero radius
		DVec3 offset = inPoints[0];
		offset.StoreDouble3(mSleepTestOffset);
		mSleepTestSpheres[0] = new Sphere(Vec3.sZero(), 0.0f);
		for (int i = 1; i < 3; ++i)
			mSleepTestSpheres[i] = new Sphere((Vec3)(inPoints[i] - offset), 0.0f);
#else
		// Initialize the spheres to zero radius around the supplied points
		for (int i = 0; i < 3; ++i)
			mSleepTestSpheres[i] = new Sphere(inPoints[i], 0.0f);
#endif

		mSleepTestTimer = 0.0f;
	}

	/// <summary>
	/// Reset the sleep test timer without resetting the sleep test spheres
	/// </summary>
	public void ResetSleepTestTimer()
	{
		mSleepTestTimer = 0.0f;
	}

	/// <summary>
	/// Accumulate sleep time and return if a body can go to sleep
	/// </summary>
	public ECanSleep AccumulateSleepTime(float inDeltaTime, float inTimeBeforeSleep)
	{
		mSleepTestTimer += inDeltaTime;
		return mSleepTestTimer >= inTimeBeforeSleep? ECanSleep.CanSleep : ECanSleep.CannotSleep;
	}

	/// <summary>
	/// Saving state for replay
	/// </summary>
	public void SaveState(StateRecorder inStream)
	{
		// Only write properties that can change at runtime
		inStream.Write(mLinearVelocity);
		inStream.Write(mAngularVelocity);
		inStream.Write(mForce);
		inStream.Write(mTorque);
#if JPH_DOUBLE_PRECISION
		inStream.Write(mSleepTestOffset);
#endif // JPH_DOUBLE_PRECISION
		inStream.WriteBytes(MemoryMarshal.AsBytes(mSleepTestSpheres.AsSpan()));
		inStream.Write(mSleepTestTimer);
		inStream.Write(mAllowSleeping);
	}

	/// <summary>
	/// Restoring state for replay
	/// </summary>
	public void RestoreState(StateRecorder inStream)
	{
		inStream.Read(ref mLinearVelocity);
		inStream.Read(ref mAngularVelocity);
		inStream.Read(ref mForce);
		inStream.Read(ref mTorque);
#if JPH_DOUBLE_PRECISION
		inStream.Read(out mSleepTestOffset);
#endif // JPH_DOUBLE_PRECISION
		inStream.ReadBytes(MemoryMarshal.AsBytes(mSleepTestSpheres.AsSpan()));
		inStream.Read(ref mSleepTestTimer);
		inStream.Read(ref mAllowSleeping);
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
	internal Vec3 mLinearVelocity = Vec3.sZero();
	/// <summary>
	/// World space angular velocity (rad/s)
	/// </summary>
	[FieldOffset(16)]
	internal Vec3 mAngularVelocity = Vec3.sZero();
	/// <summary>
	/// Diagonal of inverse inertia matrix: D
	/// </summary>
	[FieldOffset(32)]
	internal Vec3 mInvInertiaDiagonal;
	/// <summary>
	/// Rotation (R) that takes inverse inertia diagonal to local space: Ibody^-1 = R * D * R^-1
	/// </summary>
	[FieldOffset(48)]
	internal Quat mInertiaRotation;

	// 2nd cache line
	// 4 byte aligned
	/// <summary>
	/// Accumulated world space force (N). Note loaded through intrinsics so ensure that the 4 bytes after this are readable!
	/// </summary>
	[FieldOffset(72)]
	internal Float3 mForce = new Float3(0, 0, 0);
	/// <summary>
	/// Accumulated world space torque (N m). Note loaded through intrinsics so ensure that the 4 bytes after this are readable!
	/// </summary>
	[FieldOffset(84)]
	internal Float3 mTorque = new Float3(0, 0, 0);
	/// <summary>
	/// Inverse mass of the object (1/kg)
	/// </summary>
	[FieldOffset(64)]
	internal float mInvMass;
	/// <summary>
	/// Linear damping: dv/dt = -c * v. Value should be zero or positive and is usually close to 0.
	/// </summary>
	[FieldOffset(96)]
	internal float mLinearDamping;
	/// <summary>
	/// Angular damping: dw/dt = -c * w. Value should be zero or positive and is usually close to 0.
	/// </summary>
	[FieldOffset(100)]
	internal float mAngularDamping;
	/// <summary>
	/// Maximum linear velocity that this body can reach (m/s)
	/// </summary>
	[FieldOffset(104)]
	internal float mMaxLinearVelocity;
	/// <summary>
	/// Maximum angular velocity that this body can reach (rad/s)
	/// </summary>
	[FieldOffset(108)]
	internal float mMaxAngularVelocity;
	/// <summary>
	/// Factor to multiply gravity with
	/// </summary>
	[FieldOffset(112)]
	internal float mGravityFactor;
	/// <summary>
	/// If the body is active, this is the index in the active body list or cInactiveIndex if it is not active (note that there are 2 lists, one for rigid and one for soft bodies). Only modified while holding BodyManager::mActiveBodiesMutex but it is read without lock (see BodyManager::AddBodyToActiveBodies) so accessed atomically using relaxed memory order.
	/// </summary>
	[FieldOffset(116)]
	internal uint32 mIndexInActiveBodies = cInactiveIndex;
	/// <summary>
	/// Index of the island that this body is part of, when the body has not yet been updated or is not active this is cInactiveIndex
	/// </summary>
	[FieldOffset(120)]
	internal uint32 mIslandIndex = cInactiveIndex;

	// 1 byte aligned
	/// <summary>
	/// Motion quality, or how well it detects collisions when it has a high velocity
	/// </summary>
	[FieldOffset(69)]
	internal EMotionQuality mMotionQuality;
	/// <summary>
	/// If this body can go to sleep
	/// </summary>
	[FieldOffset(70)]
	internal bool mAllowSleeping;
	/// <summary>
	/// Allowed degrees of freedom for this body
	/// </summary>
	[FieldOffset(68)]
	internal EAllowedDOFs mAllowedDOFs = EAllowedDOFs.All;
	/// <summary>
	/// Used only when this body is dynamic and colliding. Override for the number of solver velocity iterations to run, 0 means use the default in PhysicsSettings::mNumVelocitySteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	[FieldOffset(71)]
	internal uint8 mNumVelocityStepsOverride = 0;
	/// <summary>
	/// Used only when this body is dynamic and colliding. Override for the number of solver position iterations to run, 0 means use the default in PhysicsSettings::mNumPositionSteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	[FieldOffset(128)]
	internal uint8 mNumPositionStepsOverride = 0;

	// 3rd cache line (least frequently used)
	// 4 byte aligned (or 8 byte if running in double precision)
#if JPH_DOUBLE_PRECISION
	/// <summary>
	/// mSleepTestSpheres are relative to this offset to prevent floating point inaccuracies. Warning: Loaded using sLoadDouble3Unsafe which will read 8 extra bytes.
	/// </summary>
	[FieldOffset(144)]
	internal Double3 mSleepTestOffset;
#endif // JPH_DOUBLE_PRECISION
	/// <summary>
	/// Measure motion for 3 points on the body to see if it is resting: COM, COM + largest bounding box axis, COM + second largest bounding box axis
	/// </summary>
	[FieldOffset(136)]
	internal Sphere[] mSleepTestSpheres = new Sphere[3];
	/// <summary>
	/// How long this body has been within the movement tolerance
	/// </summary>
	[FieldOffset(124)]
	internal float mSleepTestTimer;

#if JPH_ENABLE_ASSERTS
	/// <summary>
	/// Copied from Body::mBodyType and cached for asserting purposes
	/// </summary>
	[FieldOffset(129)]
	internal EBodyType mCachedBodyType;
	/// <summary>
	/// Copied from Body::mMotionType and cached for asserting purposes
	/// </summary>
	[FieldOffset(130)]
	internal EMotionType mCachedMotionType;
#endif
}
