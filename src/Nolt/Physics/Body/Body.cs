// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

/// <summary>
/// A rigid body that can be simulated using the physics system
///
/// Note that internally all properties (position, velocity etc.) are tracked relative to the center of mass of the object to simplify the simulation of the object.
///
/// The offset between the position of the body and the center of mass position of the body is GetShape()->GetCenterOfMass().
/// The functions that get/set the position of the body all indicate if they are relative to the center of mass or to the original position in which the shape was created.
///
/// The linear velocity is also velocity of the center of mass, to correct for this: \f$VelocityCOM = Velocity - AngularVelocity \times ShapeCOM\f$.
/// </summary>
public class Body : IDisposable
{
	/// <summary>Get the id of this body</summary>
	public ref readonly BodyID GetID() => ref _id;

	/// <summary>Get the type of body (rigid or soft)</summary>
	public EBodyType GetBodyType() => _bodyType;

	/// <summary>Check if this body is a rigid body</summary>
	public bool IsRigidBody() => _bodyType == EBodyType.RigidBody;

	/// <summary>Check if this body is a soft body</summary>
	public bool IsSoftBody() => _bodyType == EBodyType.SoftBody;

	/// <summary>If this body is currently actively simulating (true) or sleeping (false)</summary>
	public bool IsActive() => _motionProperties != null && _motionProperties.GetIndexInActiveBodiesInternal() != cInactiveIndex;

	/// <summary>Check if this body is static (not movable)</summary>
	public bool IsStatic() => _motionType == EMotionType.Static;

	/// <summary>Check if this body is kinematic (keyframed), which means that it will move according to its current velocity, but forces don't affect it</summary>
	public bool IsKinematic() => _motionType == EMotionType.Kinematic;

	/// <summary>Check if this body is dynamic, which means that it moves and forces can act on it</summary>
	public bool IsDynamic() => _motionType == EMotionType.Dynamic;

	/// <summary>Check if a body could be made kinematic or dynamic (if it was created dynamic or with mAllowDynamicOrKinematic set to true)</summary>
	public bool CanBeKinematicOrDynamic() => _motionProperties != null;

	/// <summary>
	/// Change the body to a sensor. A sensor will receive collision callbacks, but will not cause any collision responses and can be used as a trigger volume.
	/// The cheapest sensor (in terms of CPU usage) is a sensor with motion type Static (they can be moved around using BodyInterface::SetPosition/SetPositionAndRotation).
	/// These sensors will only detect collisions with active Dynamic or Kinematic bodies. As soon as a body go to sleep, the contact point with the sensor will be lost.
	/// If you make a sensor Dynamic or Kinematic and activate them, the sensor will be able to detect collisions with sleeping bodies too. An active sensor will never go to sleep automatically.
	/// When you make a Dynamic or Kinematic sensor, make sure it is in an ObjectLayer that does not collide with Static bodies or other sensors to avoid extra overhead in the broad phase.
	/// </summary>
	public void SetIsSensor(bool isSensor)
	{
		JPH.Assert(IsRigidBody());
		if (isSensor)
		{
			PortAtomic.Or(ref _flags, (uint8)EFlags.IsSensor);
		}
		else
		{
			PortAtomic.And(ref _flags, unchecked((uint8)~(uint8)EFlags.IsSensor));
		}
	}

	/// <summary>Check if this body is a sensor.</summary>
	public bool IsSensor() => (Volatile.Read(ref _flags) & (uint8)EFlags.IsSensor) != 0;

	/// <summary>
	/// If kinematic objects can generate contact points against other kinematic or static objects.
	/// Note that turning this on can be CPU intensive as much more collision detection work will be done without any effect on the simulation (kinematic objects are not affected by other kinematic/static objects).
	/// This can be used to make sensors detect static objects. Note that the sensor must be kinematic and active for it to detect static objects.
	/// </summary>
	public void SetCollideKinematicVsNonDynamic(bool collide)
	{
		JPH.Assert(IsRigidBody());
		if (collide)
		{
			PortAtomic.Or(ref _flags, (uint8)EFlags.CollideKinematicVsNonDynamic);
		}
		else
		{
			PortAtomic.And(ref _flags, unchecked((uint8)~(uint8)EFlags.CollideKinematicVsNonDynamic));
		}
	}

	/// <summary>Check if kinematic objects can generate contact points against other kinematic or static objects.</summary>
	public bool GetCollideKinematicVsNonDynamic() => (Volatile.Read(ref _flags) & (uint8)EFlags.CollideKinematicVsNonDynamic) != 0;

	/// <summary>
	/// If PhysicsSettings::mUseManifoldReduction is true, this allows turning off manifold reduction for this specific body.
	/// Manifold reduction by default will combine contacts with similar normals that come from different SubShapeIDs (e.g. different triangles in a mesh shape or different compound shapes).
	/// If the application requires tracking exactly which SubShapeIDs are in contact, you can turn off manifold reduction. Note that this comes at a performance cost.
	/// Consider using BodyInterface::SetUseManifoldReduction if the body could already be in contact with other bodies to ensure that the contact cache is invalidated and you get the correct contact callbacks.
	/// </summary>
	public void SetUseManifoldReduction(bool useReduction)
	{
		JPH.Assert(IsRigidBody());
		if (useReduction)
		{
			PortAtomic.Or(ref _flags, (uint8)EFlags.UseManifoldReduction);
		}
		else
		{
			PortAtomic.And(ref _flags, unchecked((uint8)~(uint8)EFlags.UseManifoldReduction));
		}
	}

	/// <summary>Check if this body can use manifold reduction.</summary>
	public bool GetUseManifoldReduction() => (Volatile.Read(ref _flags) & (uint8)EFlags.UseManifoldReduction) != 0;

	/// <summary>Checks if the combination of this body and inBody2 should use manifold reduction</summary>
	public bool GetUseManifoldReductionWithBody(Body body2) => ((Volatile.Read(ref _flags) & Volatile.Read(ref body2._flags)) & (uint8)EFlags.UseManifoldReduction) != 0;

	/// <summary>Set to indicate that the gyroscopic force should be applied to this body (aka Dzhanibekov effect, see https://en.wikipedia.org/wiki/Tennis_racket_theorem)</summary>
	public void SetApplyGyroscopicForce(bool apply)
	{
		JPH.Assert(IsRigidBody());
		if (apply)
		{
			PortAtomic.Or(ref _flags, (uint8)EFlags.ApplyGyroscopicForce);
		}
		else
		{
			PortAtomic.And(ref _flags, unchecked((uint8)~(uint8)EFlags.ApplyGyroscopicForce));
		}
	}

	/// <summary>Check if the gyroscopic force is being applied for this body</summary>
	public bool GetApplyGyroscopicForce() => (Volatile.Read(ref _flags) & (uint8)EFlags.ApplyGyroscopicForce) != 0;

	/// <summary>Set to indicate that extra effort should be made to try to remove ghost contacts (collisions with internal edges of a mesh). This is more expensive but makes bodies move smoother over a mesh with convex edges.</summary>
	public void SetEnhancedInternalEdgeRemoval(bool apply)
	{
		JPH.Assert(IsRigidBody());
		if (apply)
		{
			PortAtomic.Or(ref _flags, (uint8)EFlags.EnhancedInternalEdgeRemoval);
		}
		else
		{
			PortAtomic.And(ref _flags, unchecked((uint8)~(uint8)EFlags.EnhancedInternalEdgeRemoval));
		}
	}

	/// <summary>Check if enhanced internal edge removal is turned on</summary>
	public bool GetEnhancedInternalEdgeRemoval() => (Volatile.Read(ref _flags) & (uint8)EFlags.EnhancedInternalEdgeRemoval) != 0;

	/// <summary>Checks if the combination of this body and inBody2 should use enhanced internal edge removal</summary>
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)] // Perf: called per body pair
	public bool GetEnhancedInternalEdgeRemovalWithBody(Body body2) => ((Volatile.Read(ref _flags) | Volatile.Read(ref body2._flags)) & (uint8)EFlags.EnhancedInternalEdgeRemoval) != 0;

	/// <summary>Get the bodies motion type.</summary>
	public EMotionType GetMotionType() => _motionType;

	/// <summary>Set the motion type of this body. Consider using BodyInterface::SetMotionType instead of this function if the body may be active or if it needs to be activated.</summary>
	public void SetMotionType(EMotionType motionType)
	{
		if (_motionType == motionType)
			return;

		JPH.Assert(motionType == EMotionType.Static || _motionProperties != null, "Body needs to be created with mAllowDynamicOrKinematic set to true");
		JPH.Assert(motionType != EMotionType.Static || !IsActive(), "Deactivate body first");
		JPH.Assert(motionType == EMotionType.Dynamic || !IsSoftBody(), "Soft bodies can only be dynamic, you can make individual vertices kinematic by setting their inverse mass to 0");

		// Store new motion type
		_motionType = motionType;

		if (_motionProperties != null)
		{
			// Update cache
#if JPH_ENABLE_ASSERTS
			_motionProperties._cachedMotionType = motionType;
#endif

			switch (motionType)
			{
			case EMotionType.Static:
				// Stop the object
				_motionProperties._linearVelocity = Vec3.sZero();
				_motionProperties._angularVelocity = Vec3.sZero();
				goto case EMotionType.Kinematic;

			case EMotionType.Kinematic:
				// Cancel forces
				_motionProperties.ResetForce();
				_motionProperties.ResetTorque();
				break;

			case EMotionType.Dynamic:
				break;
			}
		}
	}

	/// <summary>Get broadphase layer, this determines in which broad phase sub-tree the object is placed</summary>
	public BroadPhaseLayer GetBroadPhaseLayer() => _broadPhaseLayer;

	/// <summary>Get object layer, this determines which other objects it collides with</summary>
	public ObjectLayer GetObjectLayer() => _objectLayer;

	/// <summary>Collision group and sub-group ID, determines which other objects it collides with</summary>
	public ref CollisionGroup GetCollisionGroup() => ref _collisionGroup;

	// const CollisionGroup &GetCollisionGroup() const { return mCollisionGroup; }
	// The const overload above has the same C# signature as the non-const one and is not declared.

	public void SetCollisionGroup(in CollisionGroup group) => _collisionGroup = group;

	/// <summary>If this body can go to sleep. Note that disabling sleeping on a sleeping object will not wake it up.</summary>
	public bool GetAllowSleeping() => _motionProperties._allowSleeping;

	public void SetAllowSleeping(bool allow)
	{
		_motionProperties._allowSleeping = allow;
		if (allow)
			ResetSleepTimer();
	}

	/// <summary>Resets the sleep timer. This does not wake up the body if it is sleeping, but allows resetting the system that detects when a body is sleeping.</summary>
	public void ResetSleepTimer()
	{
		Span<RVec3> points = stackalloc RVec3[3];
		GetSleepTestPoints(points);
		_motionProperties.ResetSleepTestSpheres(points);
	}

	/// <summary>Friction (dimensionless number, usually between 0 and 1, 0 = no friction, 1 = friction force equals force that presses the two bodies together). Note that bodies can have negative friction but the combined friction (see PhysicsSystem::SetCombineFriction) should never go below zero.</summary>
	public float GetFriction() => _friction;

	/// <summary>Friction (dimensionless number, usually between 0 and 1, 0 = no friction, 1 = friction force equals force that presses the two bodies together). Note that bodies can have negative friction but the combined friction (see PhysicsSystem::SetCombineFriction) should never go below zero.</summary>
	public void SetFriction(float friction) => _friction = friction;

	/// <summary>Restitution (dimensionless number, usually between 0 and 1, 0 = completely inelastic collision response, 1 = completely elastic collision response). Note that bodies can have negative restitution but the combined restitution (see PhysicsSystem::SetCombineRestitution) should never go below zero.</summary>
	public float GetRestitution() => _restitution;

	/// <summary>Restitution (dimensionless number, usually between 0 and 1, 0 = completely inelastic collision response, 1 = completely elastic collision response). Note that bodies can have negative restitution but the combined restitution (see PhysicsSystem::SetCombineRestitution) should never go below zero.</summary>
	public void SetRestitution(float restitution) => _restitution = restitution;

	/// <summary>Get world space linear velocity of the center of mass (unit: m/s)</summary>
	public Vec3 GetLinearVelocity() => !IsStatic() ? _motionProperties.GetLinearVelocity() : Vec3.sZero();

	/// <summary>
	/// Set world space linear velocity of the center of mass (unit: m/s).
	/// Note that it is illegal to set a non-zero linear velocity on a sleeping body without waking it up afterwards.
	/// If you want the body to wake up when it is sleeping, use BodyInterface::SetLinearVelocity instead.
	/// </summary>
	public void SetLinearVelocity(Vec3Arg linearVelocity)
	{
		JPH.Assert(!IsStatic());
		_motionProperties.SetLinearVelocity(linearVelocity);
	}

	/// <summary>
	/// Set world space linear velocity of the center of mass, will make sure the value is clamped against the maximum linear velocity.
	/// Note that it is illegal to set a non-zero linear velocity on a sleeping body without waking it up afterwards.
	/// If you want the body to wake up when it is sleeping, use BodyInterface::SetLinearVelocity instead.
	/// </summary>
	public void SetLinearVelocityClamped(Vec3Arg linearVelocity)
	{
		JPH.Assert(!IsStatic());
		_motionProperties.SetLinearVelocityClamped(linearVelocity);
	}

	/// <summary>Get world space angular velocity of the center of mass (unit: rad/s)</summary>
	public Vec3 GetAngularVelocity() => !IsStatic() ? _motionProperties.GetAngularVelocity() : Vec3.sZero();

	/// <summary>
	/// Set world space angular velocity of the center of mass (unit: rad/s).
	/// Note that it is illegal to set a non-zero angular velocity on a sleeping body without waking it up afterwards.
	/// If you want the body to wake up when it is sleeping, use BodyInterface::SetAngularVelocity instead.
	/// </summary>
	public void SetAngularVelocity(Vec3Arg angularVelocity)
	{
		JPH.Assert(!IsStatic());
		_motionProperties.SetAngularVelocity(angularVelocity);
	}

	/// <summary>
	/// Set world space angular velocity of the center of mass, will make sure the value is clamped against the maximum angular velocity.
	/// Note that it is illegal to set a non-zero angular velocity on a sleeping body without waking it up afterwards.
	/// If you want the body to wake up when it is sleeping, use BodyInterface::SetAngularVelocity instead.
	/// </summary>
	public void SetAngularVelocityClamped(Vec3Arg angularVelocity)
	{
		JPH.Assert(!IsStatic());
		_motionProperties.SetAngularVelocityClamped(angularVelocity);
	}

	/// <summary>Velocity of point inPoint (in center of mass space, e.g. on the surface of the body) of the body (unit: m/s)</summary>
	public Vec3 GetPointVelocityCOM(Vec3Arg pointRelativeToCOM) => !IsStatic() ? _motionProperties.GetPointVelocityCOM(pointRelativeToCOM) : Vec3.sZero();

	/// <summary>Velocity of point inPoint (in world space, e.g. on the surface of the body) of the body (unit: m/s)</summary>
	public Vec3 GetPointVelocity(RVec3Arg point)
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sPositionAccess(), BodyAccess.EAccess.Read));
#endif
		return GetPointVelocityCOM((Vec3)(point - _position));
	}

	/// <summary>
	/// Add force (unit: N) at center of mass for the next time step, will be reset after the next call to PhysicsSystem::Update.
	/// If you want the body to wake up when it is sleeping, use BodyInterface::AddForce instead.
	/// </summary>
	public void AddForce(Vec3Arg force)
	{
		JPH.Assert(IsDynamic());
		(Vec3.sLoadFloat3Unsafe(_motionProperties._force) + force).StoreFloat3(out _motionProperties._force);
	}

	/// <summary>
	/// Add force (unit: N) at world space position inPosition for the next time step, will be reset after the next call to PhysicsSystem::Update.
	/// If you want the body to wake up when it is sleeping, use BodyInterface::AddForce instead.
	/// </summary>
	public void AddForce(Vec3Arg force, RVec3Arg position)
	{
		AddForce(force);
		AddTorque(((Vec3)(position - _position)).Cross(force));
	}

	/// <summary>
	/// Add torque (unit: N m) for the next time step, will be reset after the next call to PhysicsSystem::Update.
	/// If you want the body to wake up when it is sleeping, use BodyInterface::AddTorque instead.
	/// </summary>
	public void AddTorque(Vec3Arg torque)
	{
		JPH.Assert(IsDynamic());
		(Vec3.sLoadFloat3Unsafe(_motionProperties._torque) + torque).StoreFloat3(out _motionProperties._torque);
	}

	// Get the total amount of force applied to the center of mass this time step (through AddForce calls). Note that it will reset to zero after PhysicsSystem::Update.
	public Vec3 GetAccumulatedForce()
	{
		JPH.Assert(IsDynamic());
		return _motionProperties.GetAccumulatedForce();
	}

	// Get the total amount of torque applied to the center of mass this time step (through AddForce/AddTorque calls). Note that it will reset to zero after PhysicsSystem::Update.
	public Vec3 GetAccumulatedTorque()
	{
		JPH.Assert(IsDynamic());
		return _motionProperties.GetAccumulatedTorque();
	}

	// Reset the total accumulated force, not that this will be done automatically after every time step.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void ResetForce()
	{
		JPH.Assert(IsDynamic());
		_motionProperties.ResetForce();
	}

	// Reset the total accumulated torque, not that this will be done automatically after every time step.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void ResetTorque()
	{
		JPH.Assert(IsDynamic());
		_motionProperties.ResetTorque();
	}

	// Reset the current velocity and accumulated force and torque.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void ResetMotion()
	{
		JPH.Assert(!IsStatic());
		_motionProperties.ResetMotion();
	}

	/// <summary>Get inverse inertia tensor in world space</summary>
	public Mat44 GetInverseInertia()
	{
		JPH.Assert(IsDynamic());

		return GetMotionProperties().GetInverseInertiaForRotation(Mat44.sRotation(_rotation));
	}

	/// <summary>
	/// Add impulse to center of mass (unit: kg m/s).
	/// If you want the body to wake up when it is sleeping, use BodyInterface::AddImpulse instead.
	/// </summary>
	public void AddImpulse(Vec3Arg impulse)
	{
		JPH.Assert(IsDynamic());

		SetLinearVelocityClamped(_motionProperties.GetLinearVelocity() + impulse * _motionProperties.GetInverseMass());
	}

	/// <summary>
	/// Add impulse to point in world space (unit: kg m/s).
	/// If you want the body to wake up when it is sleeping, use BodyInterface::AddImpulse instead.
	/// </summary>
	public void AddImpulse(Vec3Arg impulse, RVec3Arg position)
	{
		JPH.Assert(IsDynamic());

		SetLinearVelocityClamped(_motionProperties.GetLinearVelocity() + impulse * _motionProperties.GetInverseMass());

		SetAngularVelocityClamped(_motionProperties.GetAngularVelocity() + _motionProperties.MultiplyWorldSpaceInverseInertiaByVector(_rotation, ((Vec3)(position - _position)).Cross(impulse)));
	}

	/// <summary>
	/// Add angular impulse in world space (unit: N m s).
	/// If you want the body to wake up when it is sleeping, use BodyInterface::AddAngularImpulse instead.
	/// </summary>
	public void AddAngularImpulse(Vec3Arg angularImpulse)
	{
		JPH.Assert(IsDynamic());

		SetAngularVelocityClamped(_motionProperties.GetAngularVelocity() + _motionProperties.MultiplyWorldSpaceInverseInertiaByVector(_rotation, angularImpulse));
	}

	/// <summary>
	/// Set velocity of body such that it will be positioned at inTargetPosition/inTargetRotation in inDeltaTime seconds.
	/// Note that it is illegal to provide a new position/orientation on a sleeping body without waking it up afterwards.
	/// If you want the body to wake up when it is sleeping, use BodyInterface::MoveKinematic instead.
	/// </summary>
	public void MoveKinematic(RVec3Arg targetPosition, QuatArg targetRotation, float deltaTime)
	{
		JPH.Assert(IsRigidBody()); // Only valid for rigid bodies
		JPH.Assert(!IsStatic());
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sPositionAccess(), BodyAccess.EAccess.Read));
#endif

		// Calculate center of mass at end situation
		RVec3 newCom = targetPosition + targetRotation * _shape.GetCenterOfMass();

		// Calculate delta position and rotation
		Vec3 deltaPos = (Vec3)(newCom - _position);
		Quat deltaRotation = targetRotation * _rotation.Conjugated();

		_motionProperties.MoveKinematic(deltaPos, deltaRotation, deltaTime);
	}

	/// <summary>
	/// Gets the properties needed to do buoyancy calculations
	/// @param inSurfacePosition Position of the fluid surface in world space
	/// @param inSurfaceNormal Normal of the fluid surface (should point up)
	/// @param outTotalVolume On return this contains the total volume of the shape
	/// @param outSubmergedVolume On return this contains the submerged volume of the shape
	/// @param outRelativeCenterOfBuoyancy On return this contains the center of mass of the submerged volume relative to the center of mass of the body
	/// </summary>
	public void GetSubmergedVolume(RVec3Arg surfacePosition, Vec3Arg surfaceNormal, out float totalVolume, out float submergedVolume, out Vec3 relativeCenterOfBuoyancy)
	{
		// For GetSubmergedVolume we transform the surface relative to the body position for increased precision
		Mat44 rotation = Mat44.sRotation(_rotation);
		Plane surfaceRelativeToBody = Plane.sFromPointAndNormal(surfacePosition - _position, surfaceNormal);

		// Calculate amount of volume that is submerged and what the center of buoyancy is
		_shape.GetSubmergedVolume(rotation, Vec3.sOne(), surfaceRelativeToBody, out totalVolume, out submergedVolume, out relativeCenterOfBuoyancy
#if JPH_DEBUG_RENDERER
			, _position
#endif
			);
	}

	/// <summary>
	/// Applies an impulse to the body that simulates fluid buoyancy and drag.
	/// If you want the body to wake up when it is sleeping, use BodyInterface::ApplyBuoyancyImpulse instead.
	/// @param inSurfacePosition Position of the fluid surface in world space
	/// @param inSurfaceNormal Normal of the fluid surface (should point up)
	/// @param inBuoyancy The buoyancy factor for the body. 1 = neutral body, &lt; 1 sinks, &gt; 1 floats. Note that we don't use the fluid density since it is harder to configure than a simple number between [0, 2]
	/// @param inLinearDrag Linear drag factor that slows down the body when in the fluid (approx. 0.5)
	/// @param inAngularDrag Angular drag factor that slows down rotation when the body is in the fluid (approx. 0.01)
	/// @param inFluidVelocity The average velocity of the fluid (in m/s) in which the body resides
	/// @param inGravity The gravity vector (pointing down)
	/// @param inDeltaTime Delta time of the next simulation step (in s)
	/// @return true if an impulse was applied, false if the body was not in the fluid
	/// </summary>
	public bool ApplyBuoyancyImpulse(RVec3Arg surfacePosition, Vec3Arg surfaceNormal, float buoyancy, float linearDrag, float angularDrag, Vec3Arg fluidVelocity, Vec3Arg gravity, float deltaTime)
	{
		float totalVolume, submergedVolume;
		Vec3 relativeCenterOfBuoyancy;
		GetSubmergedVolume(surfacePosition, surfaceNormal, out totalVolume, out submergedVolume, out relativeCenterOfBuoyancy);

		return ApplyBuoyancyImpulse(totalVolume, submergedVolume, relativeCenterOfBuoyancy, buoyancy, linearDrag, angularDrag, fluidVelocity, gravity, deltaTime);
	}

	/// <summary>
	/// Applies an impulse to the body that simulates fluid buoyancy and drag.
	/// If you want the body to wake up when it is sleeping, use BodyInterface::ApplyBuoyancyImpulse instead.
	/// @param inTotalVolume Total volume of the shape of this body (m^3)
	/// @param inSubmergedVolume Submerged volume of the shape of this body (m^3)
	/// @param inRelativeCenterOfBuoyancy The center of mass of the submerged volume relative to the center of mass of the body
	/// @param inBuoyancy The buoyancy factor for the body. 1 = neutral body, &lt; 1 sinks, &gt; 1 floats. Note that we don't use the fluid density since it is harder to configure than a simple number between [0, 2]
	/// @param inLinearDrag Linear drag factor that slows down the body when in the fluid (approx. 0.5)
	/// @param inAngularDrag Angular drag factor that slows down rotation when the body is in the fluid (approx. 0.01)
	/// @param inFluidVelocity The average velocity of the fluid (in m/s) in which the body resides
	/// @param inGravity The gravity vector (pointing down)
	/// @param inDeltaTime Delta time of the next simulation step (in s)
	/// @return true if an impulse was applied, false if the body was not in the fluid
	/// </summary>
	public bool ApplyBuoyancyImpulse(float totalVolume, float submergedVolume, Vec3Arg relativeCenterOfBuoyancy, float buoyancy, float linearDrag, float angularDrag, Vec3Arg fluidVelocity, Vec3Arg gravity, float deltaTime)
	{
		JPH.Assert(IsRigidBody()); // Only implemented for rigid bodies currently

		// We follow the approach from 'Game Programming Gems 6' 2.5 Exact Buoyancy for Polyhedra
		// All quantities below are in world space

		// If we're not submerged, there's no point in doing the rest of the calculations
		if (submergedVolume > 0.0f)
		{
#if JPH_DEBUG_RENDERER
			// Draw submerged volume properties
			if (Shape.sDrawSubmergedVolumes)
			{
				RVec3 centerOfBuoyancy = _position + relativeCenterOfBuoyancy;
				DebugRenderer.sInstance.DrawMarker(centerOfBuoyancy, Color.sWhite, 2.0f);
				DebugRenderer.sInstance.DrawText3D(centerOfBuoyancy, string.Create(CultureInfo.InvariantCulture, $"{(double)submergedVolume:F3} / {(double)totalVolume:F3}"));
			}
#endif // JPH_DEBUG_RENDERER

			// When buoyancy is 1 we want neutral buoyancy, this means that the density of the liquid is the same as the density of the body at that point.
			// Buoyancy > 1 should make the object float, < 1 should make it sink.
			float inverseMass = _motionProperties.GetInverseMass();
			float fluidDensity = buoyancy / (totalVolume * inverseMass);

			// Buoyancy force = Density of Fluid * Submerged volume * Magnitude of gravity * Up direction (eq 2.5.1)
			// Impulse = Force * Delta time
			// We should apply this at the center of buoyancy (= center of mass of submerged volume)
			Vec3 buoyancyImpulse = -fluidDensity * submergedVolume * _motionProperties.GetGravityFactor() * gravity * deltaTime;

			// Calculate the velocity of the center of buoyancy relative to the fluid
			Vec3 linearVelocity = _motionProperties.GetLinearVelocity();
			Vec3 angularVelocity = _motionProperties.GetAngularVelocity();
			Vec3 centerOfBuoyancyVelocity = linearVelocity + angularVelocity.Cross(relativeCenterOfBuoyancy);
			Vec3 relativeCenterOfBuoyancyVelocity = fluidVelocity - centerOfBuoyancyVelocity;

			// Here we deviate from the article, instead of eq 2.5.14 we use a quadratic drag formula: https://en.wikipedia.org/wiki/Drag_%28physics%29
			// Drag force = 0.5 * Fluid Density * (Velocity of fluid - Velocity of center of buoyancy)^2 * Linear Drag * Area Facing the Relative Fluid Velocity
			// Again Impulse = Force * Delta Time
			// We should apply this at the center of buoyancy (= center of mass for submerged volume with no center of mass offset)

			// Get size of local bounding box
			Vec3 size = _shape.GetLocalBounds().GetSize();

			// Determine area of the local space bounding box in the direction of the relative velocity between the fluid and the center of buoyancy
			float area = 0.0f;
			float relativeCenterOfBuoyancyVelocityLenSq = relativeCenterOfBuoyancyVelocity.LengthSq();
			if (relativeCenterOfBuoyancyVelocityLenSq > 1.0e-12f)
			{
				Vec3 localRelativeCenterOfBuoyancyVelocity = GetRotation().InverseRotate(relativeCenterOfBuoyancyVelocity);
				area = localRelativeCenterOfBuoyancyVelocity.Abs().Dot(size.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X) * size.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y)) / Sqrt(relativeCenterOfBuoyancyVelocityLenSq);
			}

			// Calculate the impulse
			Vec3 dragImpulse = (0.5f * fluidDensity * linearDrag * area * deltaTime) * relativeCenterOfBuoyancyVelocity * relativeCenterOfBuoyancyVelocity.Length();

			// Clamp magnitude against current linear velocity to prevent overshoot
			float linearVelocityLenSq = linearVelocity.LengthSq();
			float dragDeltaLinearVelocityLenSq = (dragImpulse * inverseMass).LengthSq();
			if (dragDeltaLinearVelocityLenSq > linearVelocityLenSq)
				dragImpulse *= Sqrt(linearVelocityLenSq / dragDeltaLinearVelocityLenSq);

			// Calculate the resulting delta linear velocity due to buoyancy and drag
			Vec3 deltaLinearVelocity = (dragImpulse + buoyancyImpulse) * inverseMass;
			_motionProperties.AddLinearVelocityStep(deltaLinearVelocity);

			// Determine average width of the body (across the three axis)
			float l = (size.GetX() + size.GetY() + size.GetZ()) / 3.0f;

			// Drag torque = -Angular Drag * Mass * Submerged volume / Total volume * (Average width of body)^2 * Angular velocity (eq 2.5.15)
			Vec3 dragAngularImpulse = (-angularDrag * submergedVolume / totalVolume * deltaTime * Square(l) / inverseMass) * angularVelocity;
			Mat44 invInertia = GetInverseInertia();
			Vec3 dragDeltaAngularVelocity = invInertia * dragAngularImpulse;

			// Clamp magnitude against the current angular velocity to prevent overshoot
			float angularVelocityLenSq = angularVelocity.LengthSq();
			float dragDeltaAngularVelocityLenSq = dragDeltaAngularVelocity.LengthSq();
			if (dragDeltaAngularVelocityLenSq > angularVelocityLenSq)
				dragDeltaAngularVelocity *= Sqrt(angularVelocityLenSq / dragDeltaAngularVelocityLenSq);

			// Calculate total delta angular velocity due to drag and buoyancy
			Vec3 deltaAngularVelocity = dragDeltaAngularVelocity + invInertia * relativeCenterOfBuoyancy.Cross(buoyancyImpulse + dragImpulse);
			_motionProperties.AddAngularVelocityStep(deltaAngularVelocity);
			return true;
		}

		return false;
	}

	/// <summary>Check if this body has been added to the physics system</summary>
	public bool IsInBroadPhase() => (Volatile.Read(ref _flags) & (uint8)EFlags.IsInBroadPhase) != 0;

	/// <summary>Check if this body has been changed in such a way that the collision cache should be considered invalid for any body interacting with this body</summary>
	public bool IsCollisionCacheInvalid() => (Volatile.Read(ref _flags) & (uint8)EFlags.InvalidateContactCache) != 0;

	/// <summary>Get the shape of this body</summary>
	public Shape GetShape() => _shape;

	/// <summary>World space position of the body</summary>
	public RVec3 GetPosition()
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sPositionAccess(), BodyAccess.EAccess.Read));
#endif
		return _position - _rotation * _shape.GetCenterOfMass();
	}

	/// <summary>World space rotation of the body</summary>
	public Quat GetRotation()
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sPositionAccess(), BodyAccess.EAccess.Read));
#endif
		return _rotation;
	}

	/// <summary>Calculates the transform of this body</summary>
	public RMat44 GetWorldTransform()
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sPositionAccess(), BodyAccess.EAccess.Read));
#endif

		return RMat44.sRotationTranslation(_rotation, _position).PreTranslated(-_shape.GetCenterOfMass());
	}

	/// <summary>Gets the world space position of this body's center of mass</summary>
	public RVec3 GetCenterOfMassPosition()
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sPositionAccess(), BodyAccess.EAccess.Read));
#endif
		return _position;
	}

	/// <summary>Calculates the transform for this body's center of mass</summary>
	public RMat44 GetCenterOfMassTransform()
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sPositionAccess(), BodyAccess.EAccess.Read));
#endif

		return RMat44.sRotationTranslation(_rotation, _position);
	}

	/// <summary>Calculates the inverse of the transform for this body's center of mass</summary>
	public RMat44 GetInverseCenterOfMassTransform()
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sPositionAccess(), BodyAccess.EAccess.Read));
#endif

		return RMat44.sInverseRotationTranslation(_rotation, _position);
	}

	/// <summary>Get world space bounding box</summary>
	public ref readonly AABox GetWorldSpaceBounds() => ref _bounds;

#if JPH_ENABLE_ASSERTS
	/// <summary>
	/// Validate that the cached bounding box of the body matches the actual bounding box of the body.
	/// If this check fails then there are a number of possible causes:
	/// 1. Shape is being modified without notifying the system of the change. E.g. if you modify a MutableCompoundShape
	/// without calling BodyInterface::NotifyShapeChanged then there will be a mismatch between the cached bounding box
	/// in the broad phase and the bounding box of the Shape.
	/// 2. You are calling functions postfixed with 'Internal' which are not meant to be called by the application.
	/// 3. If the actual bounds and cached bounds are very close, it could mean that you have a mismatch in floating
	/// point unit state between threads. E.g. one thread has flush to zero (FTZ) or denormals are zero (DAZ) set and
	/// the other thread does not. Or if the rounding mode differs between threads. This can cause small differences
	/// in floating point calculations. If you are using JobSystemThreadPool you can use JobSystemThreadPool::SetThreadInitFunction
	/// to initialize the floating point unit state.
	/// </summary>
	public void ValidateCachedBounds()
	{
		AABox actualBodyBounds = _shape.GetWorldSpaceBounds(GetCenterOfMassTransform(), Vec3.sOne());
		JPH.Assert(actualBodyBounds == _bounds, "Mismatch between cached bounding box and actual bounding box");
	}

	/// <summary>Validates that a body that is sleeping has zero velocity.</summary>
	public void ValidateMotion()
	{
		if (!IsStatic() && !IsActive())
		{
			// If this fails then you have set a velocity on a body without waking it up.
			// Use BodyInterface::SetLinearVelocity or BodyInterface::SetAngularVelocity to set the velocity and wake up the body at the same time.
			JPH.Assert(_motionProperties.GetLinearVelocity().IsNearZero(), "Sleeping body has non-zero linear velocity!");
			JPH.Assert(_motionProperties.GetAngularVelocity().IsNearZero(), "Sleeping body has non-zero angular velocity!");
		}
	}
#endif // JPH_ENABLE_ASSERTS

	/// <summary>Access to the motion properties</summary>
	public MotionProperties? GetMotionProperties()
	{
		JPH.Assert(!IsStatic());
		return _motionProperties;
	}

	// const MotionProperties *GetMotionProperties() const { JPH_ASSERT(!IsStatic()); return mMotionProperties; }
	// The const overload above has the same C# signature as the non-const one and is not declared.

	/// <summary>Access to the motion properties (version that does not check if the object is kinematic or dynamic)</summary>
	public MotionProperties? GetMotionPropertiesUnchecked() => _motionProperties;

	// const MotionProperties *GetMotionPropertiesUnchecked() const { return mMotionProperties; }
	// The const overload above has the same C# signature as the non-const one and is not declared.

	/// <summary>Access to the user data, can be used for anything by the application</summary>
	public uint64 GetUserData() => _userData;

	/// <summary>Access to the user data, can be used for anything by the application</summary>
	public void SetUserData(uint64 userData) => _userData = userData;

	/// <summary>Get surface normal of a particular sub shape and its world space surface position on this body</summary>
	public Vec3 GetWorldSpaceSurfaceNormal(in SubShapeID subShapeID, RVec3Arg position)
	{
		RMat44 invCom = GetInverseCenterOfMassTransform();
		return invCom.Multiply3x3Transposed(_shape.GetSurfaceNormal(subShapeID, (Vec3)(invCom * position))).Normalized();
	}

	/// <summary>Get the transformed shape of this body, which can be used to do collision detection outside of a body lock</summary>
	public TransformedShape GetTransformedShape()
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sPositionAccess(), BodyAccess.EAccess.Read));
#endif
		return new TransformedShape(_position, _rotation, _shape, _id);
	}

	/// <summary>Function to convert a body back to a body creation settings object to be able to save/recreate the body later. Can e.g. be used to move a body from one PhysicsSystem to another.</summary>
	public BodyCreationSettings GetBodyCreationSettings()
	{
		JPH.Assert(IsRigidBody());

		BodyCreationSettings result = new();

		result.mPosition = GetPosition();
		result.mRotation = GetRotation();
		result.mLinearVelocity = _motionProperties != null ? _motionProperties.GetLinearVelocity() : Vec3.sZero();
		result.mAngularVelocity = _motionProperties != null ? _motionProperties.GetAngularVelocity() : Vec3.sZero();
		result.mObjectLayer = GetObjectLayer();
		result.mUserData = _userData;
		result.mCollisionGroup = GetCollisionGroup();
		result.mMotionType = GetMotionType();
		result.mAllowedDOFs = _motionProperties != null ? _motionProperties.GetAllowedDOFs() : EAllowedDOFs.All;
		result.mAllowDynamicOrKinematic = _motionProperties != null;
		result.mIsSensor = IsSensor();
		result.mCollideKinematicVsNonDynamic = GetCollideKinematicVsNonDynamic();
		result.mUseManifoldReduction = GetUseManifoldReduction();
		result.mApplyGyroscopicForce = GetApplyGyroscopicForce();
		result.mMotionQuality = _motionProperties != null ? _motionProperties.GetMotionQuality() : EMotionQuality.Discrete;
		result.mEnhancedInternalEdgeRemoval = GetEnhancedInternalEdgeRemoval();
		result.mAllowSleeping = _motionProperties == null || GetAllowSleeping();
		result.mFriction = GetFriction();
		result.mRestitution = GetRestitution();
		result.mLinearDamping = _motionProperties != null ? _motionProperties.GetLinearDamping() : 0.0f;
		result.mAngularDamping = _motionProperties != null ? _motionProperties.GetAngularDamping() : 0.0f;
		result.mMaxLinearVelocity = _motionProperties != null ? _motionProperties.GetMaxLinearVelocity() : 0.0f;
		result.mMaxAngularVelocity = _motionProperties != null ? _motionProperties.GetMaxAngularVelocity() : 0.0f;
		result.mGravityFactor = _motionProperties != null ? _motionProperties.GetGravityFactor() : 1.0f;
		result.mNumVelocityStepsOverride = _motionProperties != null ? _motionProperties.GetNumVelocityStepsOverride() : 0;
		result.mNumPositionStepsOverride = _motionProperties != null ? _motionProperties.GetNumPositionStepsOverride() : 0;
		result.mOverrideMassProperties = EOverrideMassProperties.MassAndInertiaProvided;

		// Invert inertia and mass
		if (_motionProperties != null)
		{
			float invMass = _motionProperties.GetInverseMassUnchecked();
			Mat44 invInertia = _motionProperties.GetLocalSpaceInverseInertiaUnchecked();

			// Get mass
			result.mMassPropertiesOverride.mMass = invMass != 0.0f ? 1.0f / invMass : FLT_MAX;

			// Get inertia
			Mat44 inertia = new();
			if (inertia.SetInversed3x3(invInertia))
			{
				// Inertia was invertible, we can use it
				result.mMassPropertiesOverride.mInertia = inertia;
			}
			else
			{
				// Prevent division by zero
				Vec3 diagonal = Vec3.sMax(invInertia.GetDiagonal3(), Vec3.sReplicate(FLT_MIN));
				result.mMassPropertiesOverride.mInertia = Mat44.sScale(diagonal.Reciprocal());
			}
		}
		else
		{
			result.mMassPropertiesOverride.mMass = FLT_MAX;
			result.mMassPropertiesOverride.mInertia = Mat44.sScale(Vec3.sReplicate(FLT_MAX));
		}

		result.SetShape(GetShape());

		return result;
	}

	/// <summary>Function to overwrite current body state with inBodyCreationSettings. Can only be done when the body is not in the physics system and cannot add MotionProperties if the body was created without one.</summary>
	/// <remarks>Note that if you change the shape of the body and this body may have been in contact with other bodies before, you should call BodyInterface::InvalidateContactCache to invalidate any previous contacts.</remarks>
	public void ApplyBodyCreationSettings(BodyCreationSettings bodyCreationSettings, BroadPhaseLayerInterface bplInterface)
	{
		JPH.Assert(IsRigidBody() && !IsInBroadPhase());

		_shape = bodyCreationSettings.GetShape();
		_userData = bodyCreationSettings.mUserData;
		SetFriction(bodyCreationSettings.mFriction);
		SetRestitution(bodyCreationSettings.mRestitution);
		_motionType = bodyCreationSettings.mMotionType;
		SetIsSensor(bodyCreationSettings.mIsSensor);
		SetCollideKinematicVsNonDynamic(bodyCreationSettings.mCollideKinematicVsNonDynamic);
		SetUseManifoldReduction(bodyCreationSettings.mUseManifoldReduction);
		SetApplyGyroscopicForce(bodyCreationSettings.mApplyGyroscopicForce);
		SetEnhancedInternalEdgeRemoval(bodyCreationSettings.mEnhancedInternalEdgeRemoval);
		SetObjectLayerInternal(bodyCreationSettings.mObjectLayer, bplInterface);
		_collisionGroup = bodyCreationSettings.mCollisionGroup;

		if (bodyCreationSettings.HasMassProperties())
		{
			MotionProperties? mp = _motionProperties;
			JPH.Assert(mp != null, "Body was created without MotionProperties, ApplyBodyCreationSettings can't create one!");
			mp.SetLinearDamping(bodyCreationSettings.mLinearDamping);
			mp.SetAngularDamping(bodyCreationSettings.mAngularDamping);
			mp.SetMaxLinearVelocity(bodyCreationSettings.mMaxLinearVelocity);
			mp.SetMaxAngularVelocity(bodyCreationSettings.mMaxAngularVelocity);
			mp.SetMassProperties(bodyCreationSettings.mAllowedDOFs, bodyCreationSettings.GetMassProperties());
			mp.SetLinearVelocity(bodyCreationSettings.mLinearVelocity); // Needs to happen after setting the max linear/angular velocity and setting allowed DOFs
			mp.SetAngularVelocity(bodyCreationSettings.mAngularVelocity);
			mp.SetGravityFactor(bodyCreationSettings.mGravityFactor);
			mp.SetNumVelocityStepsOverride(bodyCreationSettings.mNumVelocityStepsOverride);
			mp.SetNumPositionStepsOverride(bodyCreationSettings.mNumPositionStepsOverride);
			mp._motionQuality = bodyCreationSettings.mMotionQuality;
			mp._allowSleeping = bodyCreationSettings.mAllowSleeping;
#if JPH_ENABLE_ASSERTS
			mp._cachedBodyType = _bodyType;
			mp._cachedMotionType = _motionType;
#endif
		}

		SetPositionAndRotationInternal(bodyCreationSettings.mPosition, bodyCreationSettings.mRotation);
	}

	/// <summary>Function to convert a soft body back to a body creation settings object to be able to save/recreate the body later. Can e.g. be used to move a body from one PhysicsSystem to another.</summary>
	public SoftBodyCreationSettings GetSoftBodyCreationSettings()
	{
		JPH.Assert(IsSoftBody());

		SoftBodyCreationSettings result = new();

		result.mPosition = GetPosition();
		result.mRotation = GetRotation();
		result.mUserData = _userData;
		result.mObjectLayer = GetObjectLayer();
		result.mCollisionGroup = GetCollisionGroup();
		result.mFriction = GetFriction();
		result.mRestitution = GetRestitution();
		SoftBodyMotionProperties mp = (SoftBodyMotionProperties)_motionProperties;
		result.mNumIterations = mp.GetNumIterations();
		result.mLinearDamping = mp.GetLinearDamping();
		result.mMaxLinearVelocity = mp.GetMaxLinearVelocity();
		result.mGravityFactor = mp.GetGravityFactor();
		result.mPressure = mp.GetPressure();
		result.mUpdatePosition = mp.GetUpdatePosition();
		result.mVertexRadius = mp.GetVertexRadius();
		result.mAllowSleeping = mp.GetAllowSleeping();
		result.mFacesDoubleSided = mp.GetFacesDoubleSided();
		result.mSettings = mp.GetSettings();

		return result;
	}

	/// <summary>Function to overwrite current body state with inSoftBodyCreationSettings. Can only be done when the body is not in the physics system and cannot add MotionProperties if the body was created without one.</summary>
	public void ApplySoftBodyCreationSettings(SoftBodyCreationSettings softBodyCreationSettings, BroadPhaseLayerInterface bplInterface)
	{
		JPH.Assert(IsSoftBody() && !IsInBroadPhase());

		_userData = softBodyCreationSettings.mUserData;
		SetFriction(softBodyCreationSettings.mFriction);
		SetRestitution(softBodyCreationSettings.mRestitution);
		_motionType = EMotionType.Dynamic;
		SetObjectLayerInternal(softBodyCreationSettings.mObjectLayer, bplInterface);
		_collisionGroup = softBodyCreationSettings.mCollisionGroup;

		SoftBodyMotionProperties mp = (SoftBodyMotionProperties)_motionProperties;
		mp.SetLinearDamping(softBodyCreationSettings.mLinearDamping);
		mp.SetAngularDamping(0);
		mp.SetMaxLinearVelocity(softBodyCreationSettings.mMaxLinearVelocity);
		mp.SetMaxAngularVelocity(FLT_MAX);
		mp.SetLinearVelocity(Vec3.sZero());
		mp.SetAngularVelocity(Vec3.sZero());
		mp.SetGravityFactor(softBodyCreationSettings.mGravityFactor);
		mp._motionQuality = EMotionQuality.Discrete;
		mp._allowSleeping = softBodyCreationSettings.mAllowSleeping;
#if JPH_ENABLE_ASSERTS
		mp._cachedBodyType = _bodyType;
		mp._cachedMotionType = _motionType;
#endif
		mp.Initialize(softBodyCreationSettings);

		SetPositionAndRotationInternal(softBodyCreationSettings.mPosition, softBodyCreationSettings.mMakeRotationIdentity ? Quat.sIdentity() : softBodyCreationSettings.mRotation);
	}

	// static const EmptyShape sFixedToWorldShape; (from the .cpp; declared before sFixedToWorld so it is initialised first)
	private static readonly EmptyShape sFixedToWorldShape = new();

	/// <summary>A dummy body that can be used by constraints to attach a constraint to the world instead of another body</summary>
	public static Body sFixedToWorld = new(false);

	// @name THESE FUNCTIONS ARE FOR INTERNAL USE ONLY AND SHOULD NOT BE CALLED BY THE APPLICATION
	// @{

	/// <summary>
	/// Helper function for BroadPhase::FindCollidingPairs that returns true when two bodies can collide
	/// It assumes that body 1 is dynamic and active and guarantees that it body 1 collides with body 2 that body 2 will not collide with body 1 in order to avoid finding duplicate collision pairs
	/// </summary>
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)] // Perf: inline in the source, called per body pair of the broad phase walk
	public static bool sFindCollidingPairsCanCollide(Body body1, Body body2)
	{
		// First body should never be a soft body
		JPH.Assert(!body1.IsSoftBody());

		// One of these conditions must be true
		// - We always allow detecting collisions between kinematic and non-dynamic bodies
		// - One of the bodies must be dynamic to collide
		// - A kinematic object can collide with a sensor
		if (!body1.GetCollideKinematicVsNonDynamic()
			&& !body2.GetCollideKinematicVsNonDynamic()
			&& (!body1.IsDynamic() && !body2.IsDynamic())
			&& !(body1.IsKinematic() && body2.IsSensor())
			&& !(body2.IsKinematic() && body1.IsSensor()))
			return false;

		// Check that body 1 is active
		uint32 body1IndexInActiveBodies = body1.GetIndexInActiveBodiesInternal();
		JPH.Assert(!body1.IsStatic() && body1IndexInActiveBodies != Body.cInactiveIndex, "This function assumes that Body 1 is active");

		// If the pair A, B collides we need to ensure that the pair B, A does not collide or else we will handle the collision twice.
		// If A is the same body as B we don't want to collide (1)
		// If A is dynamic / kinematic and B is static we should collide (2)
		// If A is dynamic / kinematic and B is dynamic / kinematic we should only collide if
		//	- A is active and B is not active (3)
		//	- A is active and B is active and B will become active during this simulation step (4)
		//	- A is active and B is active, we require a condition that makes A, B collide and B, A not (5)
		//
		// In order to implement this we use the index in the active body list and make use of the fact that
		// a body not in the active list has Body.Index = 0xffffffff which is the highest possible value for an uint32.
		//
		// Because we know that A is active we know that A.Index != 0xffffffff:
		// (1) Because A.Index != 0xffffffff, if A.Index = B.Index then A = B, so to collide A.Index != B.Index
		// (2) A.Index != 0xffffffff, B.Index = 0xffffffff (because it's static and cannot be in the active list), so to collide A.Index != B.Index
		// (3) A.Index != 0xffffffff, B.Index = 0xffffffff (because it's not yet active), so to collide A.Index != B.Index
		// (4) A.Index != 0xffffffff, B.Index = 0xffffffff currently. But it can activate during the Broad/NarrowPhase step at which point it
		//     will be added to the end of the active list which will make B.Index > A.Index (this holds only true when we don't deactivate
		//     bodies during the Broad/NarrowPhase step), so to collide A.Index < B.Index.
		// (5) As tie breaker we can use the same condition A.Index < B.Index to collide, this means that if A, B collides then B, A won't
		// static_assert(Body::cInactiveIndex == 0xffffffff, "The algorithm below uses this value");
		if (!body2.IsSoftBody() && body1IndexInActiveBodies >= body2.GetIndexInActiveBodiesInternal())
			return false;
		JPH.Assert(body1.GetID() != body2.GetID(), "Read the comment above, A and B are the same body which should not be possible!");

		// Check collision group filter
		if (!body1.GetCollisionGroup().CanCollide(body2.GetCollisionGroup()))
			return false;

		return true;
	}

	/// <summary>Update position using an Euler step (used during position integrate &amp; constraint solving)</summary>
	public void AddPositionStep(Vec3Arg linearVelocityTimesDeltaTime)
	{
		JPH.Assert(IsRigidBody());
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sPositionAccess(), BodyAccess.EAccess.ReadWrite));
#endif
		_position += _motionProperties.LockTranslation(linearVelocityTimesDeltaTime);
		JPH.Assert(!_position.IsNaN());
	}

	/// <summary>Update position using an Euler step (used during position integrate &amp; constraint solving)</summary>
	public void SubPositionStep(Vec3Arg linearVelocityTimesDeltaTime)
	{
		JPH.Assert(IsRigidBody());
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sPositionAccess(), BodyAccess.EAccess.ReadWrite));
#endif
		_position -= _motionProperties.LockTranslation(linearVelocityTimesDeltaTime);
		JPH.Assert(!_position.IsNaN());
	}

	/// <summary>Update rotation using an Euler step (used during position integrate &amp; constraint solving)</summary>
	public void AddRotationStep(Vec3Arg angularVelocityTimesDeltaTime)
	{
		JPH.Assert(IsRigidBody());
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sPositionAccess(), BodyAccess.EAccess.ReadWrite));
#endif

		// This used to use the equation: d/dt R(t) = 1/2 * w(t) * R(t) so that R(t + dt) = R(t) + 1/2 * w(t) * R(t) * dt
		// See: Appendix B of An Introduction to Physically Based Modeling: Rigid Body Simulation II-Nonpenetration Constraints
		// URL: https://www.cs.cmu.edu/~baraff/sigcourse/notesd2.pdf
		// But this is a first order approximation and does not work well for kinematic ragdolls that are driven to a new
		// pose if the poses differ enough. So now we split w(t) * dt into an axis and angle part and create a quaternion with it.
		// Note that the resulting quaternion is normalized since otherwise numerical drift will eventually make the rotation non-normalized.
		float len = angularVelocityTimesDeltaTime.Length();
		if (len > 1.0e-6f)
		{
			_rotation = (Quat.sRotation(angularVelocityTimesDeltaTime / len, len) * _rotation).Normalized();
			JPH.Assert(!_rotation.IsNaN());
		}
	}

	/// <summary>Update rotation using an Euler step (used during position integrate &amp; constraint solving)</summary>
	public void SubRotationStep(Vec3Arg angularVelocityTimesDeltaTime)
	{
		JPH.Assert(IsRigidBody());
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sPositionAccess(), BodyAccess.EAccess.ReadWrite));
#endif

		// See comment at Body::AddRotationStep
		float len = angularVelocityTimesDeltaTime.Length();
		if (len > 1.0e-6f)
		{
			_rotation = (Quat.sRotation(angularVelocityTimesDeltaTime / len, -len) * _rotation).Normalized();
			JPH.Assert(!_rotation.IsNaN());
		}
	}

	/// <summary>Same as AddRotationStep, forced inline with the sine and cosine inline</summary>
	// Port: used by the constraint parts, whose callers are small; the contact constraint callers keep the out of line AddRotationStep.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void AddRotationStepInlined(Vec3Arg angularVelocityTimesDeltaTime)
	{
		JPH.Assert(IsRigidBody());
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sPositionAccess(), BodyAccess.EAccess.ReadWrite));
#endif

		// See comment at AddRotationStep
		float len = angularVelocityTimesDeltaTime.Length();
		if (len > 1.0e-6f)
		{
			// Port: Quat.sRotation written out so that it can use Vec4.SinCosInlined
			Vec3 axis = angularVelocityTimesDeltaTime / len;
			JPH.Assert(axis.IsNormalized());
			Vec4 s, c;
			Vec4.sReplicate(0.5f * len).SinCosInlined(out s, out c);
			Quat rotation = new(Vec4.sSelect(new Vec4(axis) * s, c, new UVec4(0, 0, 0, 0xffffffffU)));
			_rotation = (rotation * _rotation).Normalized();
			JPH.Assert(!_rotation.IsNaN());
		}
	}

	/// <summary>Same as SubRotationStep, forced inline with the sine and cosine inline</summary>
	// Port: used by the constraint parts, whose callers are small; the contact constraint callers keep the out of line AddRotationStep.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SubRotationStepInlined(Vec3Arg angularVelocityTimesDeltaTime)
	{
		JPH.Assert(IsRigidBody());
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sPositionAccess(), BodyAccess.EAccess.ReadWrite));
#endif

		// See comment at Body::AddRotationStep
		float len = angularVelocityTimesDeltaTime.Length();
		if (len > 1.0e-6f)
		{
			// Port: Quat.sRotation written out so that it can use Vec4.SinCosInlined
			Vec3 axis = angularVelocityTimesDeltaTime / len;
			JPH.Assert(axis.IsNormalized());
			Vec4 s, c;
			Vec4.sReplicate(0.5f * -len).SinCosInlined(out s, out c);
			Quat rotation = new(Vec4.sSelect(new Vec4(axis) * s, c, new UVec4(0, 0, 0, 0xffffffffU)));
			_rotation = (rotation * _rotation).Normalized();
			JPH.Assert(!_rotation.IsNaN());
		}
	}

	/// <summary>Function to update body's layer (should only be called internally since it also requires updating the broadphase)</summary>
	public void SetObjectLayerInternal(ObjectLayer layer, BroadPhaseLayerInterface bplInterface)
	{
		_objectLayer = layer;
		_broadPhaseLayer = bplInterface.GetBroadPhaseLayer(layer);
	}

	/// <summary>Flag if body is in the broadphase (should only be called by the BroadPhase)</summary>
	public void SetInBroadPhaseInternal(bool inBroadPhase)
	{
		if (inBroadPhase)
		{
			PortAtomic.Or(ref _flags, (uint8)EFlags.IsInBroadPhase);
		}
		else
		{
			PortAtomic.And(ref _flags, unchecked((uint8)~(uint8)EFlags.IsInBroadPhase));
		}
	}

	/// <summary>Invalidate the contact cache (should only be called by the BodyManager), will be reset the next simulation step. Returns true if the contact cache was still valid.</summary>
	public bool InvalidateContactCacheInternal() => (PortAtomic.Or(ref _flags, (uint8)EFlags.InvalidateContactCache) & (uint8)EFlags.InvalidateContactCache) == 0;

	/// <summary>Reset the collision cache invalid flag (should only be called by the BodyManager).</summary>
	public void ValidateContactCacheInternal()
	{
#if JPH_ENABLE_ASSERTS
		uint8 oldVal = PortAtomic.And(ref _flags, unchecked((uint8)~(uint8)EFlags.InvalidateContactCache));
		JPH.Assert((oldVal & (uint8)EFlags.InvalidateContactCache) != 0);
#else
		PortAtomic.And(ref _flags, unchecked((uint8)~(uint8)EFlags.InvalidateContactCache));
#endif
	}

	/// <summary>Updates world space bounding box (should only be called by the PhysicsSystem)</summary>
	public void CalculateWorldSpaceBoundsInternal() => _bounds = _shape.GetWorldSpaceBounds(GetCenterOfMassTransform(), Vec3.sOne());

	/// <summary>Function to update body's position (should only be called by the BodyInterface since it also requires updating the broadphase)</summary>
	public void SetPositionAndRotationInternal(RVec3Arg position, QuatArg rotation, bool resetSleepTimer = true)
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sPositionAccess(), BodyAccess.EAccess.ReadWrite));
#endif

		_position = position + rotation * _shape.GetCenterOfMass();
		_rotation = rotation;

		// Initialize bounding box
		CalculateWorldSpaceBoundsInternal();

		// Reset sleeping test
		if (resetSleepTimer && _motionProperties != null)
			ResetSleepTimer();
	}

	/// <summary>
	/// Updates the center of mass and optionally mass properties after shifting the center of mass or changes to the shape (should only be called by the BodyInterface since it also requires updating the broadphase)
	/// @param inPreviousCenterOfMass Center of mass of the shape before the alterations
	/// @param inUpdateMassProperties When true, the mass and inertia tensor is recalculated
	/// </summary>
	public void UpdateCenterOfMassInternal(Vec3Arg previousCenterOfMass, bool updateMassProperties)
	{
		// Update center of mass position so the world position for this body stays the same
		_position += _rotation * (_shape.GetCenterOfMass() - previousCenterOfMass);

		// Recalculate mass and inertia if requested
		if (updateMassProperties && _motionProperties != null)
			_motionProperties.SetMassProperties(_motionProperties.GetAllowedDOFs(), _shape.GetMassProperties());
	}

	/// <summary>
	/// Function to update a body's shape (should only be called by the BodyInterface since it also requires updating the broadphase)
	/// @param inShape The new shape for this body
	/// @param inUpdateMassProperties When true, the mass and inertia tensor is recalculated
	/// </summary>
	public void SetShapeInternal(Shape shape, bool updateMassProperties)
	{
		JPH.Assert(IsRigidBody()); // Only valid for rigid bodies
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sPositionAccess(), BodyAccess.EAccess.ReadWrite));
#endif

		// Get the old center of mass
		Vec3 oldCom = _shape.GetCenterOfMass();

		// Update the shape
		_shape = shape;

		// Update center of mass
		UpdateCenterOfMassInternal(oldCom, updateMassProperties);

		// Recalculate bounding box
		CalculateWorldSpaceBoundsInternal();
	}

	/// <summary>Access to the index in the BodyManager::mActiveBodies list</summary>
	public uint32 GetIndexInActiveBodiesInternal() => _motionProperties != null ? _motionProperties.GetIndexInActiveBodiesInternal() : cInactiveIndex;

	/// <summary>Update eligibility for sleeping</summary>
	public ECanSleep UpdateSleepStateInternal(float deltaTime, float maxMovement, float timeBeforeSleep)
	{
		// Check override & sensors will never go to sleep (they would stop detecting collisions with sleeping bodies)
		if (!_motionProperties._allowSleeping || IsSensor())
			return ECanSleep.CannotSleep;

		// Get the points to test
		Span<RVec3> points = stackalloc RVec3[3];
		GetSleepTestPoints(points);

#if JPH_DOUBLE_PRECISION
		// Get base offset for spheres
		DVec3 offset = _motionProperties.GetSleepTestOffset();
#endif // JPH_DOUBLE_PRECISION

		for (int i = 0; i < 3; ++i)
		{
			ref Sphere sphere = ref _motionProperties._sleepTestSpheres[i];

			// Make point relative to base offset
#if JPH_DOUBLE_PRECISION
			Vec3 p = (Vec3)(points[i] - offset);
#else
			Vec3 p = points[i];
#endif // JPH_DOUBLE_PRECISION

			// Encapsulate the point in a sphere
			sphere.EncapsulatePoint(p);

			// Test if it exceeded the max movement
			if (sphere.GetRadius() > maxMovement)
			{
				// Body is not sleeping, reset test
				_motionProperties.ResetSleepTestSpheres(points);
				return ECanSleep.CannotSleep;
			}
		}

		return _motionProperties.AccumulateSleepTime(deltaTime, timeBeforeSleep);
	}

	/// <summary>Saving state for replay</summary>
	public void SaveState(StateRecorder stream)
	{
		// Only write properties that can change at runtime
		stream.Write(_position);
		stream.Write(_rotation);

		if (_motionProperties != null)
		{
			if (IsSoftBody())
				((SoftBodyMotionProperties)_motionProperties).SaveState(stream);
			else
				_motionProperties.SaveState(stream);
		}
	}

	/// <summary>Restoring state for replay</summary>
	public void RestoreState(StateRecorder stream)
	{
		stream.Read(ref _position);
		stream.Read(ref _rotation);

		if (_motionProperties != null)
		{
			if (IsSoftBody())
				((SoftBodyMotionProperties)_motionProperties).RestoreState(stream);
			else
				_motionProperties.RestoreState(stream);

#if JPH_ENABLE_ASSERTS
			_motionProperties._cachedMotionType = _motionType;
#endif
		}

		// Initialize bounding box
		CalculateWorldSpaceBoundsInternal();
	}

	// @}

	/// <summary>Constant indicating that body is not active</summary>
	public const uint32 cInactiveIndex = MotionProperties.cInactiveIndex;

	// Bodies must be created through BodyInterface::CreateBody
	public Body() { } // = default

	/// <summary>Alternative constructor that initializes all members</summary>
	internal Body(bool initializeAll)
	{
		_position = Vec3.sZero();
		_rotation = Quat.sIdentity();
		_shape = sFixedToWorldShape; // Dummy shape
		_friction = 0.0f;
		_restitution = 0.0f;
		_objectLayer = cObjectLayerInvalid;
		_motionType = EMotionType.Static;
		// sFixedToWorldShape.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
	}

	// Memberwise copy constructor (convention for class kinds without virtual methods)
	public Body(Body rhs)
	{
		_position = rhs._position;
		_rotation = rhs._rotation;
		_bounds = rhs._bounds;
		_shape = rhs._shape;
		_motionProperties = rhs._motionProperties;
		_userData = rhs._userData;
		_collisionGroup = rhs._collisionGroup;
		_friction = rhs._friction;
		_restitution = rhs._restitution;
		_id = rhs._id;
		_objectLayer = rhs._objectLayer;
		_bodyType = rhs._bodyType;
		_broadPhaseLayer = rhs._broadPhaseLayer;
		_motionType = rhs._motionType;
		_flags = rhs._flags;
	}

	/// <summary>Bodies must be destroyed through BodyInterface::DestroyBody</summary>
	public void Dispose() => JPH.Assert(_motionProperties == null);

	/// <summary>Determine points to test for checking if body is sleeping: COM, COM + largest bounding box axis, COM + second largest bounding box axis</summary>
	internal void GetSleepTestPoints(Span<RVec3> points)
	{
#if JPH_ENABLE_ASSERTS
		JPH.Assert(BodyAccess.sCheckRights(BodyAccess.sPositionAccess(), BodyAccess.EAccess.Read));
#endif

		// Center of mass is the first position
		points[0] = _position;

		// The second and third position are on the largest axis of the bounding box
		Vec3 extent = _shape.GetLocalBounds().GetExtent();
		int lowestComponent = extent.GetLowestComponentIndex();
		Mat44 rotation = Mat44.sRotation(_rotation);
		switch (lowestComponent)
		{
		case 0:
			points[1] = _position + extent.GetY() * rotation.GetColumn3(1);
			points[2] = _position + extent.GetZ() * rotation.GetColumn3(2);
			break;

		case 1:
			points[1] = _position + extent.GetX() * rotation.GetColumn3(0);
			points[2] = _position + extent.GetZ() * rotation.GetColumn3(2);
			break;

		case 2:
			points[1] = _position + extent.GetX() * rotation.GetColumn3(0);
			points[2] = _position + extent.GetY() * rotation.GetColumn3(1);
			break;

		default:
			JPH.Assert(false);
			break;
		}
	}

	/// <summary>Flags for the body (see EFlags)</summary>
	internal enum EFlags : uint8
	{
		IsSensor = 1 << 0, // If this object is a sensor. A sensor will receive collision callbacks, but will not cause any collision responses and can be used as a trigger volume.
		CollideKinematicVsNonDynamic = 1 << 1, // If kinematic objects can generate contact points against other kinematic or static objects.
		IsInBroadPhase = 1 << 2, // Set this bit to indicate that the body is in the broadphase
		InvalidateContactCache = 1 << 3, // Set this bit to indicate that all collision caches for this body are invalid, will be reset the next simulation step.
		UseManifoldReduction = 1 << 4, // Set this bit to indicate that this body can use manifold reduction (if PhysicsSettings::mUseManifoldReduction is true)
		ApplyGyroscopicForce = 1 << 5, // Set this bit to indicate that the gyroscopic force should be applied to this body (aka Dzhanibekov effect, see https://en.wikipedia.org/wiki/Tennis_racket_theorem)
		EnhancedInternalEdgeRemoval = 1 << 6, // Set this bit to indicate that enhanced internal edge removal should be used for this body (see BodyCreationSettings::mEnhancedInternalEdgeRemoval)
	}

	// 16 byte aligned
	internal RVec3 _position; // World space position of center of mass
	internal Quat _rotation; // World space rotation of center of mass
	internal AABox _bounds = new(); // World space bounding box of the body

	// 8 byte aligned
	internal Shape _shape; // Shape representing the volume of this body
	internal MotionProperties? _motionProperties = null; // If this is a keyframed or dynamic object, this object holds all information about the movement
	internal uint64 _userData = 0; // User data, can be used for anything by the application
	internal CollisionGroup _collisionGroup; // The collision group this body belongs to (determines if two objects can collide)

	// 4 byte aligned
	internal float _friction; // Friction of the body (dimensionless number, usually between 0 and 1, 0 = no friction, 1 = friction force equals force that presses the two bodies together). Note that bodies can have negative friction but the combined friction (see PhysicsSystem::SetCombineFriction) should never go below zero.
	internal float _restitution; // Restitution of body (dimensionless number, usually between 0 and 1, 0 = completely inelastic collision response, 1 = completely elastic collision response). Note that bodies can have negative restitution but the combined restitution (see PhysicsSystem::SetCombineRestitution) should never go below zero.
	internal BodyID _id = new(); // ID of the body (index in the bodies array)

	// 2 or 4 bytes aligned
	internal ObjectLayer _objectLayer; // The collision layer this body belongs to (determines if two objects can collide)

	// 1 byte aligned
	internal EBodyType _bodyType; // Type of body (rigid or soft)
	internal BroadPhaseLayer _broadPhaseLayer; // The broad phase layer this body belongs to
	internal EMotionType _motionType; // Type of motion (static, dynamic or kinematic)
	internal uint8 _flags = 0; // See EFlags for possible flags

	// 122 bytes up to here (64-bit mode, single precision, 16-bit ObjectLayer)
}

// static_assert(sizeof(void *) != 8 || JPH_RVECTOR_ALIGNMENT < 16 || JPH_OBJECT_LAYER_BITS > 32 || sizeof(Body) == JPH_IF_SINGLE_PRECISION_ELSE(128, 160), "Body size is incorrect");
// static_assert(alignof(Body) == max(JPH_VECTOR_ALIGNMENT, JPH_RVECTOR_ALIGNMENT), "Body should properly align");
