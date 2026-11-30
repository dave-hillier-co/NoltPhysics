// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Contains the creation settings of a set of bodies
/// </summary>
public class PhysicsScene
{
	/// <summary>
	/// Add a body to the scene
	/// </summary>
	public void AddBody(BodyCreationSettings body) => _bodies.Add(new BodyCreationSettings(body));

	/// <summary>
	/// Body constant to use to indicate that the constraint is attached to the fixed world
	/// </summary>
	public const uint32 cFixedToWorld = 0xffffffff;

	/// <summary>
	/// Add a constraint to the scene
	/// @param inConstraint Constraint settings
	/// @param inBody1 Index in the bodies list of first body to attach constraint to
	/// @param inBody2 Index in the bodies list of the second body to attach constraint to
	/// </summary>
	public void AddConstraint(TwoBodyConstraintSettings constraint, uint32 body1, uint32 body2) => _constraints.Add(new ConnectedConstraint(constraint, body1, body2));

	/// <summary>
	/// Add a soft body to the scene
	/// </summary>
	public void AddSoftBody(in SoftBodyCreationSettings softBody) => _softBodies.Add(softBody);

	/// <summary>
	/// Get number of bodies in this scene
	/// </summary>
	public size_t GetNumBodies() => (size_t)_bodies.Count;

	/// <summary>
	/// Access to the body settings for this scene
	/// </summary>
	public List<BodyCreationSettings> GetBodies() => _bodies;
	// const List<BodyCreationSettings> GetBodies() const { return mBodies; }

	/// <summary>
	/// A constraint and how it is connected to the bodies in the scene
	/// </summary>
	public struct ConnectedConstraint
	{
		public ConnectedConstraint() { }

		public ConnectedConstraint(TwoBodyConstraintSettings settings, uint body1, uint body2)
		{
			mSettings = settings;
			mBody1 = body1;
			mBody2 = body2;
		}

		/// <summary>
		/// Constraint settings
		/// </summary>
		[Serialize(0)] public TwoBodyConstraintSettings mSettings;

		/// <summary>
		/// Index of first body (in mBodies)
		/// </summary>
		[Serialize(1)] public uint32 mBody1;

		/// <summary>
		/// Index of second body (in mBodies)
		/// </summary>
		[Serialize(2)] public uint32 mBody2;
	}

	/// <summary>
	/// Get number of constraints in this scene
	/// </summary>
	public size_t GetNumConstraints() => (size_t)_constraints.Count;

	/// <summary>
	/// Access to the constraints for this scene
	/// </summary>
	public List<ConnectedConstraint> GetConstraints() => _constraints;
	// const List<ConnectedConstraint> GetConstraints() const { return mConstraints; }

	/// <summary>
	/// Get number of bodies in this scene
	/// </summary>
	public size_t GetNumSoftBodies() => (size_t)_softBodies.Count;

	/// <summary>
	/// Access to the soft body settings for this scene
	/// </summary>
	public List<SoftBodyCreationSettings> GetSoftBodies() => _softBodies;
	// const List<SoftBodyCreationSettings> GetSoftBodies() const { return mSoftBodies; }

	/// <summary>
	/// Instantiate all bodies, returns false if not all bodies could be created
	/// </summary>
	public bool CreateBodies(PhysicsSystem system)
	{
		BodyInterface bi = system.GetBodyInterface();

		BodyIDVector bodyIds = new();
		bodyIds.EnsureCapacity(_bodies.Count + _softBodies.Count);

		// Create bodies
		foreach (BodyCreationSettings b in _bodies)
		{
			Body body = bi.CreateBody(b);
			if (body == null)
				break;
			bodyIds.Add(body.GetID());
		}

		// Create soft bodies
		foreach (SoftBodyCreationSettings b in _softBodies)
		{
			Body body = bi.CreateSoftBody(b);
			if (body == null)
				break;
			bodyIds.Add(body.GetID());
		}

		// Batch add bodies
		BodyIDVector tempBodyIds = new(bodyIds); // Body ID's get shuffled by AddBodiesPrepare
		object addState = bi.AddBodiesPrepare(CollectionsMarshal.AsSpan(tempBodyIds));
		bi.AddBodiesFinalize(CollectionsMarshal.AsSpan(tempBodyIds), addState, EActivation.Activate);

		// If not all bodies are created, creating constraints will be unreliable
		if (bodyIds.Count != _bodies.Count + _softBodies.Count)
			return false;

		// Create constraints
		foreach (ConnectedConstraint cc in _constraints)
		{
			BodyID body1Id = cc.mBody1 == cFixedToWorld ? new BodyID() : bodyIds[(int)cc.mBody1];
			BodyID body2Id = cc.mBody2 == cFixedToWorld ? new BodyID() : bodyIds[(int)cc.mBody2];
			Constraint c = bi.CreateConstraint(cc.mSettings, body1Id, body2Id);
			system.AddConstraint(c);
		}

		// Everything was created
		return true;
	}

	/// <summary>
	/// Go through all body creation settings and fix shapes that are scaled incorrectly (note this will change the scene a bit).
	/// @return False when not all scales could be fixed.
	/// </summary>
	public bool FixInvalidScales()
	{
		Vec3 unitScale = Vec3.sOne();

		bool success = true;
		foreach (BodyCreationSettings b in _bodies)
		{
			// Test if there is an invalid scale in the shape hierarchy
			Shape shape = b.GetShape();
			if (!shape.IsValidScale(unitScale))
			{
				// Fix it up
				Result<Shape> result = shape.ScaleShape(unitScale);
				if (result.IsValid())
					b.SetShape(result.Get());
				else
					success = false;
			}
		}
		return success;
	}

	/// <summary>
	/// Saves the state of this object in binary form to inStream.
	/// @param inStream The stream to save the state to
	/// @param inSaveShapes If the shapes should be saved as well (these could be shared between physics scenes, in which case the calling application may want to write custom code to restore them)
	/// @param inSaveGroupFilter If the group filter should be saved as well (these could be shared)
	/// </summary>
	public void SaveBinaryState(StreamOut stream, bool saveShapes, bool saveGroupFilter)
	{
		Dictionary<Shape, uint32> shapeToId = new();
		Dictionary<PhysicsMaterial, uint32> materialToId = new();
		Dictionary<GroupFilter, uint32> groupFilterToId = new();
		Dictionary<SoftBodySharedSettings, uint32> settingsToId = new();

		// Save bodies
		stream.Write((uint32)_bodies.Count);
		foreach (BodyCreationSettings b in _bodies)
			b.SaveWithChildren(stream, saveShapes ? shapeToId : null, saveShapes ? materialToId : null, saveGroupFilter ? groupFilterToId : null);

		// Save constraints
		stream.Write((uint32)_constraints.Count);
		foreach (ConnectedConstraint cc in _constraints)
		{
			cc.mSettings.SaveBinaryState(stream);
			stream.Write(cc.mBody1);
			stream.Write(cc.mBody2);
		}

		// Save soft bodies
		stream.Write((uint32)_softBodies.Count);
		foreach (SoftBodyCreationSettings b in _softBodies)
			b.SaveWithChildren(stream, settingsToId, materialToId, saveGroupFilter ? groupFilterToId : null);
	}

	/// <summary>
	/// Restore a saved scene from inStream
	/// </summary>
	public static Result<PhysicsScene> sRestoreFromBinaryState(StreamIn stream)
	{
		Result<PhysicsScene> result = new();

		// Create scene
		PhysicsScene scene = new();

		List<Shape> idToShape = new();
		List<PhysicsMaterial> idToMaterial = new();
		List<GroupFilter> idToGroupFilter = new();
		List<SoftBodySharedSettings> idToSettings = new();

		// Reserve some memory to avoid frequent reallocations
		idToShape.EnsureCapacity(1024);
		idToMaterial.EnsureCapacity(128);
		idToGroupFilter.EnsureCapacity(128);

		// Read bodies
		uint32 len = 0;
		stream.Read(ref len);
		scene._bodies.Resize((int)len);
		foreach (ref BodyCreationSettings b in CollectionsMarshal.AsSpan(scene._bodies))
		{
			// Read creation settings
			Result<BodyCreationSettings> bcsResult = BodyCreationSettings.sRestoreWithChildren(stream, ref idToShape, ref idToMaterial, ref idToGroupFilter);
			if (bcsResult.HasError())
			{
				result.SetError(bcsResult.GetError());
				return result;
			}
			b = bcsResult.Get();
		}

		// Read constraints
		len = 0;
		stream.Read(ref len);
		scene._constraints.Resize((int)len);
		foreach (ref ConnectedConstraint cc in CollectionsMarshal.AsSpan(scene._constraints))
		{
			Result<ConstraintSettings> cResult = ConstraintSettings.sRestoreFromBinaryState(stream);
			if (cResult.HasError())
			{
				result.SetError(cResult.GetError());
				return result;
			}
			cc.mSettings = (TwoBodyConstraintSettings)cResult.Get();
			stream.Read(ref cc.mBody1);
			stream.Read(ref cc.mBody2);
		}

		// Read soft bodies
		len = 0;
		stream.Read(ref len);
		scene._softBodies.Resize((int)len);
		foreach (ref SoftBodyCreationSettings b in CollectionsMarshal.AsSpan(scene._softBodies))
		{
			// Read creation settings
			Result<SoftBodyCreationSettings> sbcsResult = SoftBodyCreationSettings.sRestoreWithChildren(stream, ref idToSettings, ref idToMaterial, ref idToGroupFilter);
			if (sbcsResult.HasError())
			{
				result.SetError(sbcsResult.GetError());
				return result;
			}
			b = sbcsResult.Get();
		}

		result.Set(scene);
		return result;
	}

	/// <summary>
	/// For debugging purposes: Construct a scene from the current state of the physics system
	/// </summary>
	public void FromPhysicsSystem(PhysicsSystem system)
	{
		// This map will track where each body went in mBodies
		// using BodyIDToIdxMap = UnorderedMap<BodyID, uint32>;
		UnorderedMap<BodyID, uint32> bodyIdToIdx = new();

		// Map invalid ID
		bodyIdToIdx[new BodyID()] = cFixedToWorld;

		// Get all bodies
		BodyIDVector bodyIds = new();
		system.GetBodies(ref bodyIds);

		// Loop over all bodies
		BodyLockInterface bli = system.GetBodyLockInterface();
		foreach (BodyID id in bodyIds)
		{
			using var @lock = new BodyLockRead(bli, id);
			if (@lock.Succeeded())
			{
				// Store location of body
				bodyIdToIdx[id] = (uint32)_bodies.Count;

				Body body = @lock.GetBody();

				// Convert to body creation settings
				if (body.IsRigidBody())
					AddBody(body.GetBodyCreationSettings());
				else
					AddSoftBody(body.GetSoftBodyCreationSettings());
			}
		}

		// Loop over all constraints
		Constraints constraints = system.GetConstraints();
		foreach (Constraint c in constraints)
			if (c.GetType() == EConstraintType.TwoBodyConstraint)
			{
				// Cast to two body constraint
				TwoBodyConstraint tbc = (TwoBodyConstraint)c;

				// Find the body indices
				UnorderedMap<BodyID, uint32>.iterator b1 = bodyIdToIdx.find(tbc.GetBody1().GetID());
				UnorderedMap<BodyID, uint32>.iterator b2 = bodyIdToIdx.find(tbc.GetBody2().GetID());
				JPH.Assert(b1 != bodyIdToIdx.end() && b2 != bodyIdToIdx.end());

				// Create constraint settings and add the constraint
				ConstraintSettings settings = c.GetConstraintSettings();
				AddConstraint((TwoBodyConstraintSettings)settings, b1.GetValue().Item2, b2.GetValue().Item2);
			}
	}

	/// <summary>
	/// The bodies that are part of this scene
	/// </summary>
	[SerializeInstance]
	[Serialize(0, "mBodies")] private readonly List<BodyCreationSettings> _bodies = new();

	/// <summary>
	/// Constraints that are part of this scene
	/// </summary>
	[Serialize(1, "mConstraints")] private readonly List<ConnectedConstraint> _constraints = new();

	/// <summary>
	/// Soft bodies that are part of this scene
	/// </summary>
	[Serialize(2, "mSoftBodies")] private readonly List<SoftBodyCreationSettings> _softBodies = new();
}
