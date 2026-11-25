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
	public void AddBody(BodyCreationSettings inBody)
	{
		mBodies.Add(new BodyCreationSettings(inBody));
	}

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
	public void AddConstraint(TwoBodyConstraintSettings inConstraint, uint32 inBody1, uint32 inBody2)
	{
		mConstraints.Add(new ConnectedConstraint(inConstraint, inBody1, inBody2));
	}

	/// <summary>
	/// Add a soft body to the scene
	/// </summary>
	public void AddSoftBody(in SoftBodyCreationSettings inSoftBody)
	{
		mSoftBodies.Add(inSoftBody);
	}

	/// <summary>
	/// Get number of bodies in this scene
	/// </summary>
	public size_t GetNumBodies() { return (size_t)mBodies.Count; }

	/// <summary>
	/// Access to the body settings for this scene
	/// </summary>
	public List<BodyCreationSettings> GetBodies() { return mBodies; }
	// const List<BodyCreationSettings> GetBodies() const { return mBodies; }

	/// <summary>
	/// A constraint and how it is connected to the bodies in the scene
	/// </summary>
	public struct ConnectedConstraint
	{
		public ConnectedConstraint() { }

		public ConnectedConstraint(TwoBodyConstraintSettings inSettings, uint inBody1, uint inBody2)
		{
			mSettings = inSettings;
			mBody1 = inBody1;
			mBody2 = inBody2;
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
	public size_t GetNumConstraints() { return (size_t)mConstraints.Count; }

	/// <summary>
	/// Access to the constraints for this scene
	/// </summary>
	public List<ConnectedConstraint> GetConstraints() { return mConstraints; }
	// const List<ConnectedConstraint> GetConstraints() const { return mConstraints; }

	/// <summary>
	/// Get number of bodies in this scene
	/// </summary>
	public size_t GetNumSoftBodies() { return (size_t)mSoftBodies.Count; }

	/// <summary>
	/// Access to the soft body settings for this scene
	/// </summary>
	public List<SoftBodyCreationSettings> GetSoftBodies() { return mSoftBodies; }
	// const List<SoftBodyCreationSettings> GetSoftBodies() const { return mSoftBodies; }

	/// <summary>
	/// Instantiate all bodies, returns false if not all bodies could be created
	/// </summary>
	public bool CreateBodies(PhysicsSystem inSystem)
	{
		BodyInterface bi = inSystem.GetBodyInterface();

		BodyIDVector body_ids = new BodyIDVector();
		body_ids.EnsureCapacity(mBodies.Count + mSoftBodies.Count);

		// Create bodies
		foreach (BodyCreationSettings b in mBodies)
		{
			Body body = bi.CreateBody(b);
			if (body == null)
				break;
			body_ids.Add(body.GetID());
		}

		// Create soft bodies
		foreach (SoftBodyCreationSettings b in mSoftBodies)
		{
			Body body = bi.CreateSoftBody(b);
			if (body == null)
				break;
			body_ids.Add(body.GetID());
		}

		// Batch add bodies
		BodyIDVector temp_body_ids = new BodyIDVector(body_ids); // Body ID's get shuffled by AddBodiesPrepare
		object add_state = bi.AddBodiesPrepare(CollectionsMarshal.AsSpan(temp_body_ids));
		bi.AddBodiesFinalize(CollectionsMarshal.AsSpan(temp_body_ids), add_state, EActivation.Activate);

		// If not all bodies are created, creating constraints will be unreliable
		if (body_ids.Count != mBodies.Count + mSoftBodies.Count)
			return false;

		// Create constraints
		foreach (ConnectedConstraint cc in mConstraints)
		{
			BodyID body1_id = cc.mBody1 == cFixedToWorld ? new BodyID() : body_ids[(int)cc.mBody1];
			BodyID body2_id = cc.mBody2 == cFixedToWorld ? new BodyID() : body_ids[(int)cc.mBody2];
			Constraint c = bi.CreateConstraint(cc.mSettings, body1_id, body2_id);
			inSystem.AddConstraint(c);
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
		Vec3 unit_scale = Vec3.sOne();

		bool success = true;
		foreach (BodyCreationSettings b in mBodies)
		{
			// Test if there is an invalid scale in the shape hierarchy
			Shape shape = b.GetShape();
			if (!shape.IsValidScale(unit_scale))
			{
				// Fix it up
				ShapeSettings.ShapeResult result = shape.ScaleShape(unit_scale);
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
	public void SaveBinaryState(StreamOut inStream, bool inSaveShapes, bool inSaveGroupFilter)
	{
		Shape.ShapeToIDMap shape_to_id = new Shape.ShapeToIDMap();
		StreamUtils.ObjectToIDMap<PhysicsMaterial> material_to_id = new StreamUtils.ObjectToIDMap<PhysicsMaterial>();
		StreamUtils.ObjectToIDMap<GroupFilter> group_filter_to_id = new StreamUtils.ObjectToIDMap<GroupFilter>();
		SoftBodySharedSettings.SharedSettingsToIDMap settings_to_id = new SoftBodySharedSettings.SharedSettingsToIDMap();

		// Save bodies
		inStream.Write((uint32)mBodies.Count);
		foreach (BodyCreationSettings b in mBodies)
			b.SaveWithChildren(inStream, inSaveShapes ? shape_to_id : null, inSaveShapes ? material_to_id : null, inSaveGroupFilter ? group_filter_to_id : null);

		// Save constraints
		inStream.Write((uint32)mConstraints.Count);
		foreach (ConnectedConstraint cc in mConstraints)
		{
			cc.mSettings.SaveBinaryState(inStream);
			inStream.Write(cc.mBody1);
			inStream.Write(cc.mBody2);
		}

		// Save soft bodies
		inStream.Write((uint32)mSoftBodies.Count);
		foreach (SoftBodyCreationSettings b in mSoftBodies)
			b.SaveWithChildren(inStream, settings_to_id, material_to_id, inSaveGroupFilter ? group_filter_to_id : null);
	}

	/// <summary>
	/// Restore a saved scene from inStream
	/// </summary>
	public static Result<PhysicsScene> sRestoreFromBinaryState(StreamIn inStream)
	{
		Result<PhysicsScene> result = new Result<PhysicsScene>();

		// Create scene
		PhysicsScene scene = new PhysicsScene();

		Shape.IDToShapeMap id_to_shape = new Shape.IDToShapeMap();
		StreamUtils.IDToObjectMap<PhysicsMaterial> id_to_material = new StreamUtils.IDToObjectMap<PhysicsMaterial>();
		StreamUtils.IDToObjectMap<GroupFilter> id_to_group_filter = new StreamUtils.IDToObjectMap<GroupFilter>();
		SoftBodySharedSettings.IDToSharedSettingsMap id_to_settings = new SoftBodySharedSettings.IDToSharedSettingsMap();

		// Reserve some memory to avoid frequent reallocations
		id_to_shape.EnsureCapacity(1024);
		id_to_material.EnsureCapacity(128);
		id_to_group_filter.EnsureCapacity(128);

		// Read bodies
		uint32 len = 0;
		inStream.Read(len);
		scene.mBodies.Resize((int)len);
		foreach (ref BodyCreationSettings b in CollectionsMarshal.AsSpan(scene.mBodies))
		{
			// Read creation settings
			Result<BodyCreationSettings> bcs_result = BodyCreationSettings.sRestoreWithChildren(inStream, id_to_shape, id_to_material, id_to_group_filter);
			if (bcs_result.HasError())
			{
				result.SetError(bcs_result.GetError());
				return result;
			}
			b = bcs_result.Get();
		}

		// Read constraints
		len = 0;
		inStream.Read(len);
		scene.mConstraints.Resize((int)len);
		foreach (ref ConnectedConstraint cc in CollectionsMarshal.AsSpan(scene.mConstraints))
		{
			Result<ConstraintSettings> c_result = ConstraintSettings.sRestoreFromBinaryState(inStream);
			if (c_result.HasError())
			{
				result.SetError(c_result.GetError());
				return result;
			}
			cc.mSettings = (TwoBodyConstraintSettings)c_result.Get();
			inStream.Read(cc.mBody1);
			inStream.Read(cc.mBody2);
		}

		// Read soft bodies
		len = 0;
		inStream.Read(len);
		scene.mSoftBodies.Resize((int)len);
		foreach (ref SoftBodyCreationSettings b in CollectionsMarshal.AsSpan(scene.mSoftBodies))
		{
			// Read creation settings
			Result<SoftBodyCreationSettings> sbcs_result = SoftBodyCreationSettings.sRestoreWithChildren(inStream, id_to_settings, id_to_material, id_to_group_filter);
			if (sbcs_result.HasError())
			{
				result.SetError(sbcs_result.GetError());
				return result;
			}
			b = sbcs_result.Get();
		}

		result.Set(scene);
		return result;
	}

	/// <summary>
	/// For debugging purposes: Construct a scene from the current state of the physics system
	/// </summary>
	public void FromPhysicsSystem(PhysicsSystem inSystem)
	{
		// This map will track where each body went in mBodies
		// using BodyIDToIdxMap = UnorderedMap<BodyID, uint32>;
		Dictionary<BodyID, uint32> body_id_to_idx = new Dictionary<BodyID, uint32>();

		// Map invalid ID
		CollectionsMarshal.GetValueRefOrAddDefault(body_id_to_idx, new BodyID(), out _) = cFixedToWorld;

		// Get all bodies
		BodyIDVector body_ids = new BodyIDVector();
		inSystem.GetBodies(body_ids);

		// Loop over all bodies
		BodyLockInterface bli = inSystem.GetBodyLockInterface();
		foreach (BodyID id in body_ids)
		{
			using var @lock = new BodyLockRead(bli, id);
			if (@lock.Succeeded())
			{
				// Store location of body
				CollectionsMarshal.GetValueRefOrAddDefault(body_id_to_idx, id, out _) = (uint32)mBodies.Count;

				Body body = @lock.GetBody();

				// Convert to body creation settings
				if (body.IsRigidBody())
					AddBody(body.GetBodyCreationSettings());
				else
					AddSoftBody(body.GetSoftBodyCreationSettings());
			}
		}

		// Loop over all constraints
		Constraints constraints = inSystem.GetConstraints();
		foreach (Constraint c in constraints)
			if (c.GetType() == EConstraintType.TwoBodyConstraint)
			{
				// Cast to two body constraint
				TwoBodyConstraint tbc = (TwoBodyConstraint)c;

				// Find the body indices
				bool b1 = body_id_to_idx.TryGetValue(tbc.GetBody1().GetID(), out uint32 b1_value);
				bool b2 = body_id_to_idx.TryGetValue(tbc.GetBody2().GetID(), out uint32 b2_value);
				JPH.Assert(b1 && b2);

				// Create constraint settings and add the constraint
				ConstraintSettings settings = c.GetConstraintSettings();
				AddConstraint((TwoBodyConstraintSettings)settings, b1_value, b2_value);
			}
	}

	/// <summary>
	/// The bodies that are part of this scene
	/// </summary>
	[SerializeInstance]
	[Serialize(0)] private List<BodyCreationSettings> mBodies = new List<BodyCreationSettings>();

	/// <summary>
	/// Constraints that are part of this scene
	/// </summary>
	[Serialize(1)] private List<ConnectedConstraint> mConstraints = new List<ConnectedConstraint>();

	/// <summary>
	/// Soft bodies that are part of this scene
	/// </summary>
	[Serialize(2)] private List<SoftBodyCreationSettings> mSoftBodies = new List<SoftBodyCreationSettings>();
}
