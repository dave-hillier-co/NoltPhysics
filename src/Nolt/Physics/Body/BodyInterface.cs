// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that provides operations on bodies using a body ID. Note that if you need to do multiple operations on a single body, it is more efficient to lock the body once and combine the operations.
/// All quantities are in world space unless otherwise specified.
/// </summary>
public class BodyInterface
{
	/// <summary>
	/// Initialize the interface (should only be called by PhysicsSystem)
	/// </summary>
	public void Init(BodyLockInterface inBodyLockInterface, BodyManager inBodyManager, BroadPhase inBroadPhase) { mBodyLockInterface = inBodyLockInterface; mBodyManager = inBodyManager; mBroadPhase = inBroadPhase; }

	/// <summary>
	/// Create a rigid body
	/// @return Created body or null when out of bodies
	/// </summary>
	public Body? CreateBody(BodyCreationSettings inSettings)
	{
		Body body = mBodyManager.AllocateBody(inSettings);
		if (!mBodyManager.AddBody(body))
		{
			mBodyManager.FreeBody(body);
			return null;
		}
		return body;
	}

	/// <summary>
	/// Create a soft body
	/// @return Created body or null when out of bodies
	/// </summary>
	public Body? CreateSoftBody(in SoftBodyCreationSettings inSettings)
	{
		Body body = mBodyManager.AllocateSoftBody(inSettings);
		if (!mBodyManager.AddBody(body))
		{
			mBodyManager.FreeBody(body);
			return null;
		}
		return body;
	}

	/// <summary>
	/// Create a rigid body with specified ID. This function can be used if a simulation is to run in sync between clients or if a simulation needs to be restored exactly.
	/// The ID created on the server can be replicated to the client and used to create a deterministic simulation.
	/// @return Created body or null when the body ID is invalid or a body of the same ID already exists.
	/// </summary>
	public Body? CreateBodyWithID(in BodyID inBodyID, BodyCreationSettings inSettings)
	{
		Body body = mBodyManager.AllocateBody(inSettings);
		if (!mBodyManager.AddBodyWithCustomID(body, inBodyID))
		{
			mBodyManager.FreeBody(body);
			return null;
		}
		return body;
	}

	/// <summary>
	/// Create a soft body with specified ID. See comments at CreateBodyWithID.
	/// </summary>
	public Body? CreateSoftBodyWithID(in BodyID inBodyID, in SoftBodyCreationSettings inSettings)
	{
		Body body = mBodyManager.AllocateSoftBody(inSettings);
		if (!mBodyManager.AddBodyWithCustomID(body, inBodyID))
		{
			mBodyManager.FreeBody(body);
			return null;
		}
		return body;
	}

	/// <summary>
	/// Advanced use only. Creates a rigid body without specifying an ID. This body cannot be added to the physics system until it has been assigned a body ID.
	/// This can be used to decouple allocation from registering the body. A call to CreateBodyWithoutID followed by AssignBodyID is equivalent to calling CreateBodyWithID.
	/// @return Created body
	/// </summary>
	public Body CreateBodyWithoutID(BodyCreationSettings inSettings)
	{
		return mBodyManager.AllocateBody(inSettings);
	}

	/// <summary>
	/// Advanced use only. Creates a body without specifying an ID. See comments at CreateBodyWithoutID.
	/// </summary>
	public Body CreateSoftBodyWithoutID(in SoftBodyCreationSettings inSettings)
	{
		return mBodyManager.AllocateSoftBody(inSettings);
	}

	/// <summary>
	/// Advanced use only. Destroy a body previously created with CreateBodyWithoutID that hasn't gotten an ID yet through the AssignBodyID function,
	/// or a body that has had its body ID unassigned through UnassignBodyIDs. Bodies that have an ID should be destroyed through DestroyBody.
	/// </summary>
	public void DestroyBodyWithoutID(Body inBody)
	{
		mBodyManager.FreeBody(inBody);
	}

	/// <summary>
	/// Advanced use only. Assigns the next available body ID to a body that was created using CreateBodyWithoutID. After this call, the body can be added to the physics system.
	/// @return false if the body already has an ID or out of body ids.
	/// </summary>
	public bool AssignBodyID(Body ioBody)
	{
		return mBodyManager.AddBody(ioBody);
	}

	/// <summary>
	/// Advanced use only. Assigns a body ID to a body that was created using CreateBodyWithoutID. After this call, the body can be added to the physics system.
	/// @return false if the body already has an ID or if the ID is not valid.
	/// </summary>
	public bool AssignBodyID(Body ioBody, in BodyID inBodyID)
	{
		return mBodyManager.AddBodyWithCustomID(ioBody, inBodyID);
	}

	/// <summary>
	/// Advanced use only. See UnassignBodyIDs. Unassigns the ID of a single body.
	/// </summary>
	public Body? UnassignBodyID(in BodyID inBodyID)
	{
		Body? body = null;
		mBodyManager.RemoveBodies(new ReadOnlySpan<BodyID>(in inBodyID), new Span<Body?>(ref body));
		return body;
	}

	/// <summary>
	/// Advanced use only. Removes a number of body IDs from their bodies and returns the body pointers. Before calling this, the body should have been removed from the physics system.
	/// The body can be destroyed through DestroyBodyWithoutID. This can be used to decouple deallocation. A call to UnassignBodyIDs followed by calls to DestroyBodyWithoutID is equivalent to calling DestroyBodies.
	/// @param inBodyIDs A list of body IDs
	/// @param inNumber Number of bodies in the list
	/// @param outBodies If not null on input, this will contain a list of body pointers corresponding to inBodyIDs that can be destroyed afterwards (caller assumes ownership over these).
	/// </summary>
	public void UnassignBodyIDs(ReadOnlySpan<BodyID> inBodyIDs, Span<Body?> outBodies)
	{
		mBodyManager.RemoveBodies(inBodyIDs, outBodies);
	}

	/// <summary>
	/// Destroy a body.
	/// Make sure that you remove the body from the physics system using BodyInterface::RemoveBody before calling this function.
	/// </summary>
	public void DestroyBody(in BodyID inBodyID)
	{
		mBodyManager.DestroyBodies(new ReadOnlySpan<BodyID>(in inBodyID));
	}

	/// <summary>
	/// Destroy multiple bodies
	/// Make sure that you remove the bodies from the physics system using BodyInterface::RemoveBody before calling this function.
	/// </summary>
	public void DestroyBodies(ReadOnlySpan<BodyID> inBodyIDs)
	{
		mBodyManager.DestroyBodies(inBodyIDs);
	}

	/// <summary>
	/// Add body to the physics system.
	/// Note that if you need to add multiple bodies, use the AddBodiesPrepare/AddBodiesFinalize function.
	/// Adding many bodies, one at a time, results in a really inefficient broadphase until PhysicsSystem::OptimizeBroadPhase is called or when PhysicsSystem::Update rebuilds the tree!
	/// After adding, to get a body by ID use the BodyLockRead or BodyLockWrite interface!
	/// </summary>
	public void AddBody(in BodyID inBodyID, EActivation inActivationMode)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();

			// Add to broadphase
			BodyID id = inBodyID;
			object? add_state = mBroadPhase.AddBodiesPrepare(new Span<BodyID>(ref id));
			mBroadPhase.AddBodiesFinalize(new Span<BodyID>(ref id), add_state);

			// Optionally activate body
			if (inActivationMode == EActivation.Activate && !body.IsStatic())
				mBodyManager.ActivateBodies(new ReadOnlySpan<BodyID>(in inBodyID));
		}
	}

	/// <summary>
	/// Remove body from the physics system. Note that you need to add a body to the physics system before you can remove it.
	/// </summary>
	public void RemoveBody(in BodyID inBodyID)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.SucceededAndIsInBroadPhase())
		{
			Body body = @lock.GetBody();

			// Deactivate body
			if (body.IsActive())
				mBodyManager.DeactivateBodies(new ReadOnlySpan<BodyID>(in inBodyID));

			// Remove from broadphase
			BodyID id = inBodyID;
			mBroadPhase.RemoveBodies(new Span<BodyID>(ref id));
		}
	}

	/// <summary>
	/// Check if a body has been added to the physics system.
	/// </summary>
	public bool IsAdded(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		return @lock.SucceededAndIsInBroadPhase();
	}

	/// <summary>
	/// Combines CreateBody and AddBody
	/// @return Created body ID or an invalid ID when out of bodies
	/// </summary>
	public BodyID CreateAndAddBody(BodyCreationSettings inSettings, EActivation inActivationMode)
	{
		Body? b = CreateBody(inSettings);
		if (b == null)
			return new BodyID(); // Out of bodies
		AddBody(b.GetID(), inActivationMode);
		return b.GetID();
	}

	/// <summary>
	/// Combines CreateSoftBody and AddBody
	/// @return Created body ID or an invalid ID when out of bodies
	/// </summary>
	public BodyID CreateAndAddSoftBody(in SoftBodyCreationSettings inSettings, EActivation inActivationMode)
	{
		Body? b = CreateSoftBody(inSettings);
		if (b == null)
			return new BodyID(); // Out of bodies
		AddBody(b.GetID(), inActivationMode);
		return b.GetID();
	}

	// Add state handle, used to keep track of a batch of bodies while adding them to the PhysicsSystem.
	// using AddState = void *;

	/// <summary>
	/// @name Batch adding interface
	/// @{
	/// </summary>

	/// <summary>
	/// Prepare adding inNumber bodies at ioBodies to the PhysicsSystem, returns a handle that should be used in AddBodiesFinalize/Abort.
	/// This can be done on a background thread without influencing the PhysicsSystem.
	/// ioBodies may be shuffled around by this function and should be kept that way until AddBodiesFinalize/Abort is called.
	/// </summary>
	public object? AddBodiesPrepare(Span<BodyID> ioBodies)
	{
		return mBroadPhase.AddBodiesPrepare(ioBodies);
	}

	/// <summary>
	/// Finalize adding bodies to the PhysicsSystem, supply the return value of AddBodiesPrepare in inAddState.
	/// Please ensure that the ioBodies array passed to AddBodiesPrepare is unmodified and passed again to this function.
	/// </summary>
	public void AddBodiesFinalize(Span<BodyID> ioBodies, object? inAddState, EActivation inActivationMode)
	{
		using var @lock = new BodyLockMultiWrite(mBodyLockInterface, ioBodies);

		// Add to broadphase
		mBroadPhase.AddBodiesFinalize(ioBodies, inAddState);

		// Optionally activate bodies
		if (inActivationMode == EActivation.Activate)
			mBodyManager.ActivateBodies(ioBodies);
	}

	/// <summary>
	/// Abort adding bodies to the PhysicsSystem, supply the return value of AddBodiesPrepare in inAddState.
	/// This can be done on a background thread without influencing the PhysicsSystem.
	/// Please ensure that the ioBodies array passed to AddBodiesPrepare is unmodified and passed again to this function.
	/// </summary>
	public void AddBodiesAbort(Span<BodyID> ioBodies, object? inAddState)
	{
		mBroadPhase.AddBodiesAbort(ioBodies, inAddState);
	}

	/// <summary>
	/// Remove inNumber bodies in ioBodies from the PhysicsSystem. Note that bodies need to be added to the physics system before they can be removed.
	/// ioBodies may be shuffled around by this function.
	/// </summary>
	public void RemoveBodies(Span<BodyID> ioBodies)
	{
		using var @lock = new BodyLockMultiWrite(mBodyLockInterface, ioBodies);

		// Deactivate bodies
		mBodyManager.DeactivateBodies(ioBodies);

		// Remove from broadphase
		mBroadPhase.RemoveBodies(ioBodies);
	}
	/// <summary>
	/// @}
	/// </summary>

	/// <summary>
	/// @name Activate / deactivate a body. Note that you need to add a body to the physics system before you can activate it.
	/// @{
	/// </summary>
	public void ActivateBody(in BodyID inBodyID)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			ActivateBodyInternal(body);
		}
	}

	public void ActivateBodies(ReadOnlySpan<BodyID> inBodyIDs)
	{
		using var @lock = new BodyLockMultiWrite(mBodyLockInterface, inBodyIDs);

		mBodyManager.ActivateBodies(inBodyIDs);
	}

	public void ActivateBodiesInAABox(in AABox inBox, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter)
	{
		AllHitCollisionCollector<BodyID, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<BodyID, CollisionCollectorTraitsCollideShape>();
		mBroadPhase.CollideAABox(inBox, collector, inBroadPhaseLayerFilter, inObjectLayerFilter);
		ActivateBodies(CollectionsMarshal.AsSpan(collector.mHits));
	}

	public void DeactivateBody(in BodyID inBodyID)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();

			if (body.IsActive())
				mBodyManager.DeactivateBodies(new ReadOnlySpan<BodyID>(in inBodyID));
		}
	}

	public void DeactivateBodies(ReadOnlySpan<BodyID> inBodyIDs)
	{
		using var @lock = new BodyLockMultiWrite(mBodyLockInterface, inBodyIDs);

		mBodyManager.DeactivateBodies(inBodyIDs);
	}

	/// <summary>
	/// Checks if a body is currently actively simulating
	/// </summary>
	public bool IsActive(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		return @lock.Succeeded() && @lock.GetBody().IsActive();
	}

	/// <summary>
	/// @see Body::ResetSleepTimer
	/// </summary>
	public void ResetSleepTimer(in BodyID inBodyID)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			@lock.GetBody().ResetSleepTimer();
	}
	/// <summary>
	/// @}
	/// </summary>

	/// <summary>
	/// Create a two body constraint
	/// </summary>
	public TwoBodyConstraint CreateConstraint(TwoBodyConstraintSettings inSettings, in BodyID inBodyID1, in BodyID inBodyID2)
	{
		BodyID[] constraint_bodies = { inBodyID1, inBodyID2 };
		using var @lock = new BodyLockMultiWrite(mBodyLockInterface, constraint_bodies);

		Body? body1 = @lock.GetBody(0);
		Body? body2 = @lock.GetBody(1);

		JPH.Assert(body1 != null || body2 != null);
		JPH.Assert(body1 != body2);

		return inSettings.Create(body1 != null ? body1 : Body.sFixedToWorld, body2 != null ? body2 : Body.sFixedToWorld);
	}

	/// <summary>
	/// Activate non-static bodies attached to a constraint.
	/// Note that the bodies involved in the constraint should be added to the physics system before activating a constraint.
	/// </summary>
	public void ActivateConstraint(TwoBodyConstraint inConstraint)
	{
		BodyID[] bodies = { inConstraint.GetBody1().GetID(), inConstraint.GetBody2().GetID() };
		ActivateBodies(bodies);
	}

	/// <summary>
	/// @name Access to the shape of a body
	/// @{
	/// </summary>

	/// <summary>
	/// Get the current shape
	/// </summary>
	public Shape? GetShape(in BodyID inBodyID)
	{
		Shape? shape = null;
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			shape = @lock.GetBody().GetShape();
		return shape;
	}

	/// <summary>
	/// Set a new shape on the body
	/// @param inBodyID Body ID of body that had its shape changed
	/// @param inShape The new shape
	/// @param inUpdateMassProperties When true, the mass and inertia tensor is recalculated
	/// @param inActivationMode Whether or not to activate the body
	/// </summary>
	public void SetShape(in BodyID inBodyID, Shape? inShape, bool inUpdateMassProperties, EActivation inActivationMode)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();

			// Check if shape actually changed
			if (body.GetShape() != inShape)
			{
				// Update the shape
				body.SetShapeInternal(inShape, inUpdateMassProperties);

				// Flag collision cache invalid for this body
				mBodyManager.InvalidateContactCacheForBody(body);

				// Notify broadphase of change
				if (body.IsInBroadPhase())
				{
					BodyID id = body.GetID();
					mBroadPhase.NotifyBodiesAABBChanged(new Span<BodyID>(ref id));

					// Optionally activate body
					if (inActivationMode == EActivation.Activate && !body.IsStatic())
						ActivateBodyInternal(body);
				}
			}
		}
	}

	/// <summary>
	/// Notify all systems to indicate that a shape has changed (usable for MutableCompoundShapes)
	/// @param inBodyID Body ID of body that had its shape changed
	/// @param inPreviousCenterOfMass Center of mass of the shape before the alterations
	/// @param inUpdateMassProperties When true, the mass and inertia tensor is recalculated
	/// @param inActivationMode Whether or not to activate the body
	/// </summary>
	public void NotifyShapeChanged(in BodyID inBodyID, Vec3Arg inPreviousCenterOfMass, bool inUpdateMassProperties, EActivation inActivationMode)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();

			// Update center of mass, mass and inertia
			body.UpdateCenterOfMassInternal(inPreviousCenterOfMass, inUpdateMassProperties);

			// Recalculate bounding box
			body.CalculateWorldSpaceBoundsInternal();

			// Flag collision cache invalid for this body
			mBodyManager.InvalidateContactCacheForBody(body);

			// Notify broadphase of change
			if (body.IsInBroadPhase())
			{
				BodyID id = body.GetID();
				mBroadPhase.NotifyBodiesAABBChanged(new Span<BodyID>(ref id));

				// Optionally activate body
				if (inActivationMode == EActivation.Activate && !body.IsStatic())
					ActivateBodyInternal(body);
			}
		}
	}
	/// <summary>
	/// @}
	/// </summary>

	/// <summary>
	/// @name Object layer of a body
	/// @{
	/// </summary>

	/// <summary>
	/// The collision layer this body belongs to (determines if two objects can collide)
	/// </summary>
	public void SetObjectLayer(in BodyID inBodyID, ObjectLayer inLayer)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();

			// Check if layer actually changed, updating the broadphase is rather expensive
			if (body.GetObjectLayer() != inLayer)
			{
				// Update the layer on the body
				body.SetObjectLayerInternal(inLayer, mBodyManager.GetBroadPhaseLayerInterface());

				// Notify broadphase of change
				if (body.IsInBroadPhase())
				{
					BodyID id = body.GetID();
					mBroadPhase.NotifyBodiesLayerChanged(new Span<BodyID>(ref id));
				}
			}
		}
	}

	/// <summary>
	/// @see Body::GetObjectLayer
	/// </summary>
	public ObjectLayer GetObjectLayer(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			return @lock.GetBody().GetObjectLayer();
		else
			return cObjectLayerInvalid;
	}
	/// <summary>
	/// @}
	/// </summary>

	/// <summary>
	/// @name Position and rotation of a body
	/// @{
	/// </summary>
	public void SetPositionAndRotation(in BodyID inBodyID, RVec3Arg inPosition, QuatArg inRotation, EActivation inActivationMode)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();

			// Update the position
			body.SetPositionAndRotationInternal(inPosition, inRotation);

			// Notify broadphase of change
			if (body.IsInBroadPhase())
			{
				BodyID id = body.GetID();
				mBroadPhase.NotifyBodiesAABBChanged(new Span<BodyID>(ref id));

				// Optionally activate body
				if (inActivationMode == EActivation.Activate && !body.IsStatic())
					ActivateBodyInternal(body);
			}
		}
	}

	/// <summary>
	/// Will only update the position/rotation and activate the body when the difference is larger than a very small number. This avoids updating the broadphase/waking up a body when the resulting position/orientation doesn't really change.
	/// </summary>
	public void SetPositionAndRotationWhenChanged(in BodyID inBodyID, RVec3Arg inPosition, QuatArg inRotation, EActivation inActivationMode)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();

			// Check if there is enough change
			if (!body.GetPosition().IsClose(inPosition)
				|| !body.GetRotation().IsClose(inRotation))
			{
				// Update the position
				body.SetPositionAndRotationInternal(inPosition, inRotation);

				// Notify broadphase of change
				if (body.IsInBroadPhase())
				{
					BodyID id = body.GetID();
					mBroadPhase.NotifyBodiesAABBChanged(new Span<BodyID>(ref id));

					// Optionally activate body
					if (inActivationMode == EActivation.Activate && !body.IsStatic())
						ActivateBodyInternal(body);
				}
			}
		}
	}

	public void GetPositionAndRotation(in BodyID inBodyID, out RVec3 outPosition, out Quat outRotation)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			outPosition = body.GetPosition();
			outRotation = body.GetRotation();
		}
		else
		{
			outPosition = RVec3.sZero();
			outRotation = Quat.sIdentity();
		}
	}

	public void SetPosition(in BodyID inBodyID, RVec3Arg inPosition, EActivation inActivationMode)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();

			// Update the position
			body.SetPositionAndRotationInternal(inPosition, body.GetRotation());

			// Notify broadphase of change
			if (body.IsInBroadPhase())
			{
				BodyID id = body.GetID();
				mBroadPhase.NotifyBodiesAABBChanged(new Span<BodyID>(ref id));

				// Optionally activate body
				if (inActivationMode == EActivation.Activate && !body.IsStatic())
					ActivateBodyInternal(body);
			}
		}
	}

	public RVec3 GetPosition(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			return @lock.GetBody().GetPosition();
		else
			return RVec3.sZero();
	}

	/// <summary>
	/// @see Body::GetCenterOfMassPosition
	/// </summary>
	public RVec3 GetCenterOfMassPosition(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			return @lock.GetBody().GetCenterOfMassPosition();
		else
			return RVec3.sZero();
	}

	public void SetRotation(in BodyID inBodyID, QuatArg inRotation, EActivation inActivationMode)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();

			// Update the position
			body.SetPositionAndRotationInternal(body.GetPosition(), inRotation);

			// Notify broadphase of change
			if (body.IsInBroadPhase())
			{
				BodyID id = body.GetID();
				mBroadPhase.NotifyBodiesAABBChanged(new Span<BodyID>(ref id));

				// Optionally activate body
				if (inActivationMode == EActivation.Activate && !body.IsStatic())
					ActivateBodyInternal(body);
			}
		}
	}

	public Quat GetRotation(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			return @lock.GetBody().GetRotation();
		else
			return Quat.sIdentity();
	}

	/// <summary>
	/// @see Body::GetWorldTransform
	/// </summary>
	public RMat44 GetWorldTransform(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			return @lock.GetBody().GetWorldTransform();
		else
			return RMat44.sIdentity();
	}

	/// <summary>
	/// @see Body::GetCenterOfMassTransform
	/// </summary>
	public RMat44 GetCenterOfMassTransform(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			return @lock.GetBody().GetCenterOfMassTransform();
		else
			return RMat44.sIdentity();
	}
	/// <summary>
	/// @}
	/// </summary>

	/// <summary>
	/// Set velocity of body such that it will be positioned at inTargetPosition/Rotation in inDeltaTime seconds (will activate body if needed)
	/// </summary>
	public void MoveKinematic(in BodyID inBodyID, RVec3Arg inTargetPosition, QuatArg inTargetRotation, float inDeltaTime)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();

			body.MoveKinematic(inTargetPosition, inTargetRotation, inDeltaTime);

			if (!body.IsActive() && (!body.GetLinearVelocity().IsNearZero() || !body.GetAngularVelocity().IsNearZero()) && body.IsInBroadPhase())
				mBodyManager.ActivateBodies(new ReadOnlySpan<BodyID>(in inBodyID));
		}
	}

	/// <summary>
	/// Linear or angular velocity (functions will activate body if needed).
	/// Note that the linear velocity is the velocity of the center of mass, which may not coincide with the position of your object, to correct for this: \f$VelocityCOM = Velocity - AngularVelocity \times ShapeCOM\f$
	/// </summary>
	public void SetLinearAndAngularVelocity(in BodyID inBodyID, Vec3Arg inLinearVelocity, Vec3Arg inAngularVelocity)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			if (!body.IsStatic())
			{
				body.SetLinearVelocityClamped(inLinearVelocity);
				body.SetAngularVelocityClamped(inAngularVelocity);

				if (!body.IsActive() && (!inLinearVelocity.IsNearZero() || !inAngularVelocity.IsNearZero()) && body.IsInBroadPhase())
					mBodyManager.ActivateBodies(new ReadOnlySpan<BodyID>(in inBodyID));
			}
		}
	}

	public void GetLinearAndAngularVelocity(in BodyID inBodyID, out Vec3 outLinearVelocity, out Vec3 outAngularVelocity)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			if (!body.IsStatic())
			{
				outLinearVelocity = body.GetLinearVelocity();
				outAngularVelocity = body.GetAngularVelocity();
				return;
			}
		}

		outLinearVelocity = outAngularVelocity = Vec3.sZero();
	}

	/// <summary>
	/// @see Body::SetLinearVelocity
	/// </summary>
	public void SetLinearVelocity(in BodyID inBodyID, Vec3Arg inLinearVelocity)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			if (!body.IsStatic())
			{
				body.SetLinearVelocityClamped(inLinearVelocity);

				if (!body.IsActive() && !inLinearVelocity.IsNearZero() && body.IsInBroadPhase())
					mBodyManager.ActivateBodies(new ReadOnlySpan<BodyID>(in inBodyID));
			}
		}
	}

	/// <summary>
	/// @see Body::GetLinearVelocity
	/// </summary>
	public Vec3 GetLinearVelocity(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			if (!body.IsStatic())
				return body.GetLinearVelocity();
		}

		return Vec3.sZero();
	}

	/// <summary>
	/// Add velocity to current velocity
	/// </summary>
	public void AddLinearVelocity(in BodyID inBodyID, Vec3Arg inLinearVelocity)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			if (!body.IsStatic())
			{
				body.SetLinearVelocityClamped(body.GetLinearVelocity() + inLinearVelocity);

				if (!body.IsActive() && !body.GetLinearVelocity().IsNearZero() && body.IsInBroadPhase())
					mBodyManager.ActivateBodies(new ReadOnlySpan<BodyID>(in inBodyID));
			}
		}
	}

	/// <summary>
	/// Add linear and angular to current velocities
	/// </summary>
	public void AddLinearAndAngularVelocity(in BodyID inBodyID, Vec3Arg inLinearVelocity, Vec3Arg inAngularVelocity)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			if (!body.IsStatic())
			{
				body.SetLinearVelocityClamped(body.GetLinearVelocity() + inLinearVelocity);
				body.SetAngularVelocityClamped(body.GetAngularVelocity() + inAngularVelocity);

				if (!body.IsActive() && (!body.GetLinearVelocity().IsNearZero() || !body.GetAngularVelocity().IsNearZero()) && body.IsInBroadPhase())
					mBodyManager.ActivateBodies(new ReadOnlySpan<BodyID>(in inBodyID));
			}
		}
	}

	/// <summary>
	/// @see Body::SetAngularVelocity
	/// </summary>
	public void SetAngularVelocity(in BodyID inBodyID, Vec3Arg inAngularVelocity)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			if (!body.IsStatic())
			{
				body.SetAngularVelocityClamped(inAngularVelocity);

				if (!body.IsActive() && !inAngularVelocity.IsNearZero() && body.IsInBroadPhase())
					mBodyManager.ActivateBodies(new ReadOnlySpan<BodyID>(in inBodyID));
			}
		}
	}

	/// <summary>
	/// @see Body::GetAngularVelocity
	/// </summary>
	public Vec3 GetAngularVelocity(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			if (!body.IsStatic())
				return body.GetAngularVelocity();
		}

		return Vec3.sZero();
	}

	/// <summary>
	/// Velocity of point inPoint (in world space, e.g. on the surface of the body) of the body. @see Body::GetPointVelocity
	/// </summary>
	public Vec3 GetPointVelocity(in BodyID inBodyID, RVec3Arg inPoint)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			if (!body.IsStatic())
				return body.GetPointVelocity(inPoint);
		}

		return Vec3.sZero();
	}

	/// <summary>
	/// Set the complete motion state of a body.
	/// Note that the linear velocity is the velocity of the center of mass, which may not coincide with the position of your object, to correct for this: \f$VelocityCOM = Velocity - AngularVelocity \times ShapeCOM\f$
	/// </summary>
	public void SetPositionRotationAndVelocity(in BodyID inBodyID, RVec3Arg inPosition, QuatArg inRotation, Vec3Arg inLinearVelocity, Vec3Arg inAngularVelocity)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();

			// Update the position
			body.SetPositionAndRotationInternal(inPosition, inRotation);

			// Notify broadphase of change
			if (body.IsInBroadPhase())
			{
				BodyID id = body.GetID();
				mBroadPhase.NotifyBodiesAABBChanged(new Span<BodyID>(ref id));
			}

			if (!body.IsStatic())
			{
				body.SetLinearVelocityClamped(inLinearVelocity);
				body.SetAngularVelocityClamped(inAngularVelocity);

				// Optionally activate body
				if (!body.IsActive() && (!inLinearVelocity.IsNearZero() || !inAngularVelocity.IsNearZero()) && body.IsInBroadPhase())
					mBodyManager.ActivateBodies(new ReadOnlySpan<BodyID>(in inBodyID));
			}
		}
	}

	/// <summary>
	/// @name Add forces to the body. Note that you should add a body to the physics system before applying forces or torques.
	/// @{
	/// </summary>

	/// <summary>
	/// @see Body::AddForce
	/// </summary>
	public void AddForce(in BodyID inBodyID, Vec3Arg inForce, EActivation inActivationMode = EActivation.Activate)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			if (body.IsDynamic() && (inActivationMode == EActivation.Activate || body.IsActive()))
			{
				body.AddForce(inForce);

				if (inActivationMode == EActivation.Activate)
					ActivateBodyInternal(body);
			}
		}
	}

	/// <summary>
	/// Applied at world space position inPoint. @see Body::AddForce
	/// </summary>
	public void AddForce(in BodyID inBodyID, Vec3Arg inForce, RVec3Arg inPoint, EActivation inActivationMode = EActivation.Activate)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			if (body.IsDynamic() && (inActivationMode == EActivation.Activate || body.IsActive()))
			{
				body.AddForce(inForce, inPoint);

				if (inActivationMode == EActivation.Activate)
					ActivateBodyInternal(body);
			}
		}
	}

	/// <summary>
	/// @see Body::AddTorque
	/// </summary>
	public void AddTorque(in BodyID inBodyID, Vec3Arg inTorque, EActivation inActivationMode = EActivation.Activate)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			if (body.IsDynamic() && (inActivationMode == EActivation.Activate || body.IsActive()))
			{
				body.AddTorque(inTorque);

				if (inActivationMode == EActivation.Activate)
					ActivateBodyInternal(body);
			}
		}
	}

	/// <summary>
	/// A combination of Body::AddForce and Body::AddTorque
	/// </summary>
	public void AddForceAndTorque(in BodyID inBodyID, Vec3Arg inForce, Vec3Arg inTorque, EActivation inActivationMode = EActivation.Activate)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			if (body.IsDynamic() && (inActivationMode == EActivation.Activate || body.IsActive()))
			{
				body.AddForce(inForce);
				body.AddTorque(inTorque);

				if (inActivationMode == EActivation.Activate)
					ActivateBodyInternal(body);
			}
		}
	}
	/// <summary>
	/// @}
	/// </summary>

	/// <summary>
	/// @name Add an impulse to the body. Note that you should add a body to the physics system before applying impulses.
	/// @{
	/// </summary>

	/// <summary>
	/// Applied at center of mass. @see Body::AddImpulse
	/// </summary>
	public void AddImpulse(in BodyID inBodyID, Vec3Arg inImpulse)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			if (body.IsDynamic())
			{
				body.AddImpulse(inImpulse);

				if (!body.IsActive())
					mBodyManager.ActivateBodies(new ReadOnlySpan<BodyID>(in inBodyID));
			}
		}
	}

	/// <summary>
	/// Applied at world space position inPoint. @see Body::AddImpulse
	/// </summary>
	public void AddImpulse(in BodyID inBodyID, Vec3Arg inImpulse, RVec3Arg inPoint)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			if (body.IsDynamic())
			{
				body.AddImpulse(inImpulse, inPoint);

				if (!body.IsActive())
					mBodyManager.ActivateBodies(new ReadOnlySpan<BodyID>(in inBodyID));
			}
		}
	}

	/// <summary>
	/// @see Body::AddAngularImpulse
	/// </summary>
	public void AddAngularImpulse(in BodyID inBodyID, Vec3Arg inAngularImpulse)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			if (body.IsDynamic())
			{
				body.AddAngularImpulse(inAngularImpulse);

				if (!body.IsActive())
					mBodyManager.ActivateBodies(new ReadOnlySpan<BodyID>(in inBodyID));
			}
		}
	}

	/// <summary>
	/// @see Body::ApplyBuoyancyImpulse
	/// </summary>
	public bool ApplyBuoyancyImpulse(in BodyID inBodyID, RVec3Arg inSurfacePosition, Vec3Arg inSurfaceNormal, float inBuoyancy, float inLinearDrag, float inAngularDrag, Vec3Arg inFluidVelocity, Vec3Arg inGravity, float inDeltaTime)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			if (body.IsDynamic()
				&& body.ApplyBuoyancyImpulse(inSurfacePosition, inSurfaceNormal, inBuoyancy, inLinearDrag, inAngularDrag, inFluidVelocity, inGravity, inDeltaTime))
			{
				ActivateBodyInternal(body);
				return true;
			}
		}

		return false;
	}
	/// <summary>
	/// @}
	/// </summary>

	/// <summary>
	/// @name Body type
	/// @{
	/// </summary>

	/// <summary>
	/// @see Body::GetBodyType
	/// </summary>
	public EBodyType GetBodyType(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			return @lock.GetBody().GetBodyType();
		else
			return EBodyType.RigidBody;
	}
	/// <summary>
	/// @}
	/// </summary>

	/// <summary>
	/// @name Body motion type
	/// @{
	/// </summary>

	/// <summary>
	/// @see Body::SetMotionType
	/// </summary>
	public void SetMotionType(in BodyID inBodyID, EMotionType inMotionType, EActivation inActivationMode)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();

			// Deactivate if we're making the body static
			if (body.IsActive() && inMotionType == EMotionType.Static)
				mBodyManager.DeactivateBodies(new ReadOnlySpan<BodyID>(in inBodyID));

			body.SetMotionType(inMotionType);

			// Activate body if requested
			if (inMotionType != EMotionType.Static && inActivationMode == EActivation.Activate && body.IsInBroadPhase())
				ActivateBodyInternal(body);
		}
	}

	/// <summary>
	/// @see Body::GetMotionType
	/// </summary>
	public EMotionType GetMotionType(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			return @lock.GetBody().GetMotionType();
		else
			return EMotionType.Static;
	}
	/// <summary>
	/// @}
	/// </summary>

	/// <summary>
	/// @name Body motion quality
	/// @{
	/// </summary>

	/// <summary>
	/// How well it detects collisions when it has a high velocity
	/// </summary>
	public void SetMotionQuality(in BodyID inBodyID, EMotionQuality inMotionQuality)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			mBodyManager.SetMotionQuality(@lock.GetBody(), inMotionQuality);
	}

	/// <summary>
	/// @see MotionProperties::GetMotionQuality
	/// </summary>
	public EMotionQuality GetMotionQuality(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded() && !@lock.GetBody().IsStatic())
			return @lock.GetBody().GetMotionProperties().GetMotionQuality();
		else
			return EMotionQuality.Discrete;
	}
	/// <summary>
	/// @}
	/// </summary>

	/// <summary>
	/// Get inverse inertia tensor in world space
	/// @see Body::GetInverseInertia
	/// </summary>
	public Mat44 GetInverseInertia(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			return @lock.GetBody().GetInverseInertia();
		else
			return Mat44.sIdentity();
	}

	/// <summary>
	/// @name Restitution
	/// @{
	/// </summary>

	/// <summary>
	/// @see Body::SetRestitution
	/// </summary>
	public void SetRestitution(in BodyID inBodyID, float inRestitution)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			@lock.GetBody().SetRestitution(inRestitution);
	}

	/// <summary>
	/// @see Body::GetRestitution
	/// </summary>
	public float GetRestitution(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			return @lock.GetBody().GetRestitution();
		else
			return 0.0f;
	}
	/// <summary>
	/// @}
	/// </summary>

	/// <summary>
	/// @name Friction
	/// @{
	/// </summary>

	/// <summary>
	/// @see Body::SetFriction
	/// </summary>
	public void SetFriction(in BodyID inBodyID, float inFriction)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			@lock.GetBody().SetFriction(inFriction);
	}

	/// <summary>
	/// @see Body::GetFriction
	/// </summary>
	public float GetFriction(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			return @lock.GetBody().GetFriction();
		else
			return 0.0f;
	}
	/// <summary>
	/// @}
	/// </summary>

	/// <summary>
	/// @name Gravity factor
	/// @{
	/// </summary>

	/// <summary>
	/// @see MotionProperties::SetGravityFactor
	/// </summary>
	public void SetGravityFactor(in BodyID inBodyID, float inGravityFactor)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded() && @lock.GetBody().GetMotionPropertiesUnchecked() != null)
			@lock.GetBody().GetMotionPropertiesUnchecked().SetGravityFactor(inGravityFactor);
	}

	/// <summary>
	/// @see MotionProperties::GetGravityFactor
	/// </summary>
	public float GetGravityFactor(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded() && @lock.GetBody().GetMotionPropertiesUnchecked() != null)
			return @lock.GetBody().GetMotionPropertiesUnchecked().GetGravityFactor();
		else
			return 1.0f;
	}
	/// <summary>
	/// @}
	/// </summary>

	/// <summary>
	/// @name Max linear velocity
	/// @{
	/// </summary>

	/// <summary>
	/// @see MotionProperties::SetMaxLinearVelocity
	/// </summary>
	public void SetMaxLinearVelocity(in BodyID inBodyID, float inLinearVelocity)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded() && @lock.GetBody().GetMotionPropertiesUnchecked() != null)
			@lock.GetBody().GetMotionPropertiesUnchecked().SetMaxLinearVelocity(inLinearVelocity);
	}

	/// <summary>
	/// @see MotionProperties::GetMaxLinearVelocity
	/// </summary>
	public float GetMaxLinearVelocity(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded() && @lock.GetBody().GetMotionPropertiesUnchecked() != null)
			return @lock.GetBody().GetMotionPropertiesUnchecked().GetMaxLinearVelocity();
		else
			return 500.0f;
	}
	/// <summary>
	/// @}
	/// </summary>

	/// <summary>
	/// @name Max angular velocity
	/// @{
	/// </summary>

	/// <summary>
	/// @see MotionProperties::SetMaxAngularVelocity
	/// </summary>
	public void SetMaxAngularVelocity(in BodyID inBodyID, float inAngularVelocity)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded() && @lock.GetBody().GetMotionPropertiesUnchecked() != null)
			@lock.GetBody().GetMotionPropertiesUnchecked().SetMaxAngularVelocity(inAngularVelocity);
	}

	/// <summary>
	/// @see MotionProperties::GetMaxAngularVelocity
	/// </summary>
	public float GetMaxAngularVelocity(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded() && @lock.GetBody().GetMotionPropertiesUnchecked() != null)
			return @lock.GetBody().GetMotionPropertiesUnchecked().GetMaxAngularVelocity();
		else
			return 0.25f * JPH_PI * 60.0f;
	}
	/// <summary>
	/// @}
	/// </summary>

	/// <summary>
	/// @name Manifold reduction
	/// @{
	/// </summary>

	/// <summary>
	/// @see Body::SetUseManifoldReduction
	/// </summary>
	public void SetUseManifoldReduction(in BodyID inBodyID, bool inUseReduction)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			if (body.GetUseManifoldReduction() != inUseReduction)
			{
				body.SetUseManifoldReduction(inUseReduction);

				// Flag collision cache invalid for this body
				mBodyManager.InvalidateContactCacheForBody(body);
			}
		}
	}

	/// <summary>
	/// @see Body::GetUseManifoldReduction
	/// </summary>
	public bool GetUseManifoldReduction(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			return @lock.GetBody().GetUseManifoldReduction();
		else
			return true;
	}
	/// <summary>
	/// @}
	/// </summary>

	/// <summary>
	/// @name Sensor
	/// @{
	/// </summary>

	/// <summary>
	/// @see Body::SetIsSensor
	/// </summary>
	public void SetIsSensor(in BodyID inBodyID, bool inIsSensor)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			@lock.GetBody().SetIsSensor(inIsSensor);
	}

	/// <summary>
	/// @see Body::IsSensor
	/// </summary>
	public bool IsSensor(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			return @lock.GetBody().IsSensor();
		else
			return false;
	}
	/// <summary>
	/// @}
	/// </summary>

	/// <summary>
	/// @name Collision group
	/// @{
	/// </summary>

	/// <summary>
	/// @see Body::SetCollisionGroup
	/// </summary>
	public void SetCollisionGroup(in BodyID inBodyID, in CollisionGroup inCollisionGroup)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			@lock.GetBody().SetCollisionGroup(inCollisionGroup);
	}

	/// <summary>
	/// @see Body::GetCollisionGroup
	/// </summary>
	public CollisionGroup GetCollisionGroup(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			return @lock.GetBody().GetCollisionGroup();
		else
			return CollisionGroup.sInvalid;
	}
	/// <summary>
	/// @}
	/// </summary>

	/// <summary>
	/// Get transform and shape for this body, used to perform collision detection
	/// </summary>
	public TransformedShape GetTransformedShape(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			return @lock.GetBody().GetTransformedShape();
		else
			return new TransformedShape();
	}

	/// <summary>
	/// Get the user data for a body
	/// </summary>
	public uint64 GetUserData(in BodyID inBodyID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			return @lock.GetBody().GetUserData();
		else
			return 0;
	}

	public void SetUserData(in BodyID inBodyID, uint64 inUserData)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			@lock.GetBody().SetUserData(inUserData);
	}

	/// <summary>
	/// Get the material for a particular sub shape
	/// </summary>
	public PhysicsMaterial GetMaterial(in BodyID inBodyID, in SubShapeID inSubShapeID)
	{
		using var @lock = new BodyLockRead(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			return @lock.GetBody().GetShape().GetMaterial(inSubShapeID);
		else
			return PhysicsMaterial.sDefault;
	}

	/// <summary>
	/// Set the Body::EFlags::InvalidateContactCache flag for the specified body. This means that the collision cache is invalid for any body pair involving that body until the next physics step.
	/// </summary>
	public void InvalidateContactCache(in BodyID inBodyID)
	{
		using var @lock = new BodyLockWrite(mBodyLockInterface, inBodyID);
		if (@lock.Succeeded())
			mBodyManager.InvalidateContactCacheForBody(@lock.GetBody());
	}

	/// <summary>
	/// Helper function to activate a single body
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private void ActivateBodyInternal(Body ioBody)
	{
		// Activate body or reset its sleep timer.
		// Note that BodyManager::ActivateBodies also resets the sleep timer internally, but we avoid a mutex lock if the body is already active by calling ResetSleepTimer directly.
		if (!ioBody.IsActive())
		{
			BodyID id = ioBody.GetID();
			mBodyManager.ActivateBodies(new ReadOnlySpan<BodyID>(in id));
		}
		else
			ioBody.ResetSleepTimer();
	}

	private BodyLockInterface mBodyLockInterface = null!;
	private BodyManager mBodyManager = null!;
	private BroadPhase mBroadPhase = null!;
}
