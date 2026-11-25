// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Jolt includes
// Local includes

/// <summary>
/// A scene that drops a number of virtual characters on a scene and simulates them
/// </summary>
public class CharacterVirtualScene : PerformanceTestScene
{
	public override string GetName()
	{
		return "CharacterVirtual";
	}

	public override bool Load(string inAssetPath)
	{
		const int n = 100;
		const float cell_size = 0.5f;
		const float max_height = 2.0f;
		float center = n * cell_size / 2;

		// Create vertices
		const int num_vertices = (n + 1) * (n + 1);
		VertexList vertices = new VertexList();
		vertices.Resize(num_vertices);
		for (int x = 0; x <= n; ++x)
			for (int z = 0; z <= n; ++z)
			{
				float height = Sin((float)x * 20.0f / n) * Cos((float)z * 20.0f / n);
				vertices[z * (n + 1) + x] = new Float3(cell_size * x, max_height * height, cell_size * z);
			}

		// Create regular grid of triangles
		const int num_triangles = n * n * 2;
		IndexedTriangleList indices = new IndexedTriangleList();
		indices.Resize(num_triangles);
		Span<IndexedTriangle> nextSpan = CollectionsMarshal.AsSpan(indices);
		int next = 0;
		for (int x = 0; x < n; ++x)
			for (int z = 0; z < n; ++z)
			{
				int start = (n + 1) * z + x;

				nextSpan[next].mIdx[0] = (uint32)start;
				nextSpan[next].mIdx[1] = (uint32)(start + n + 1);
				nextSpan[next].mIdx[2] = (uint32)(start + 1);
				next++;

				nextSpan[next].mIdx[0] = (uint32)(start + 1);
				nextSpan[next].mIdx[1] = (uint32)(start + n + 1);
				nextSpan[next].mIdx[2] = (uint32)(start + n + 2);
				next++;
			}

		// Create mesh
		BodyCreationSettings mesh = new BodyCreationSettings(new MeshShapeSettings(vertices, indices), new RVec3((Real)(-center), 0, (Real)(-center)), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
		mWorld.Add(new BodyCreationSettings(mesh));

		// Create pyramid stairs
		for (int i = 0; i < 10; ++i)
		{
			float width = 4.0f - 0.4f * i;
			BodyCreationSettings step = new BodyCreationSettings(new BoxShape(new Vec3(width, 0.5f * cStairsStepHeight, width)), new RVec3(-(Real)4.0, -(Real)1.0 + (Real)(i * cStairsStepHeight), 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
			mWorld.Add(new BodyCreationSettings(step));
		}

		// Create wall consisting of vertical pillars
		Shape wall = new BoxShape(new Vec3(0.1f, 2.5f, 0.1f), 0.0f);
		for (int z = 0; z < 10; ++z)
		{
			BodyCreationSettings bcs = new BodyCreationSettings(wall, new RVec3((Real)2.0, (Real)1.0, (Real)2.0 + (Real)0.2 * z), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
			mWorld.Add(new BodyCreationSettings(bcs));
		}

		// Create some dynamic boxes
		Shape box = new BoxShape(Vec3.sReplicate(0.25f));
		for (int x = 0; x < 10; ++x)
			for (int z = 0; z < 10; ++z)
			{
				BodyCreationSettings bcs = new BodyCreationSettings(box, new RVec3((Real)4.0 * x - (Real)20.0, (Real)5.0, (Real)4.0 * z - (Real)20.0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
				bcs.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
				bcs.mMassPropertiesOverride.mMass = 1.0f;
				mWorld.Add(new BodyCreationSettings(bcs));
			}

		return true;
	}

	public override void StartTest(PhysicsSystem inPhysicsSystem, EMotionQuality inMotionQuality)
	{
		// Construct bodies
		BodyInterface bi = inPhysicsSystem.GetBodyInterface();
		foreach (BodyCreationSettings bcs in mWorld)
			if (bcs.mMotionType == EMotionType.Dynamic)
			{
				bcs.mMotionQuality = inMotionQuality;
				bi.CreateAndAddBody(bcs, EActivation.Activate);
			}
			else
				bi.CreateAndAddBody(bcs, EActivation.DontActivate);

		// Construct characters
		CharacterID.sSetNextCharacterID();
		Shape standing_shape = new RotatedTranslatedShapeSettings(new Vec3(0, 0.5f * cCharacterHeightStanding + cCharacterRadiusStanding, 0), Quat.sIdentity(), new CapsuleShape(0.5f * cCharacterHeightStanding, cCharacterRadiusStanding)).Create().Get();
		Shape inner_standing_shape = new RotatedTranslatedShapeSettings(new Vec3(0, 0.5f * cCharacterHeightStanding + cCharacterRadiusStanding, 0), Quat.sIdentity(), new CapsuleShape(0.5f * cInnerShapeFraction * cCharacterHeightStanding, cInnerShapeFraction * cCharacterRadiusStanding)).Create().Get();
		for (int y = 0; y < cNumCharactersY; ++y)
			for (int x = 0; x < cNumCharactersX; ++x)
			{
				CharacterVirtualSettings settings = new CharacterVirtualSettings();
				settings.mShape = standing_shape;
				settings.mSupportingVolume = new Plane(Vec3.sAxisY(), -cCharacterRadiusStanding); // Accept contacts that touch the lower sphere of the capsule
				settings.mInnerBodyShape = inner_standing_shape;
				settings.mInnerBodyLayer = Layers.MOVING;
				CharacterVirtual character = new CharacterVirtual(settings, new RVec3((Real)4.0 * x - (Real)20.0, (Real)2.0, (Real)4.0 * y - (Real)20.0), Quat.sIdentity(), 0, inPhysicsSystem);
				character.SetCharacterVsCharacterCollision(mCharacterVsCharacterCollision);
				character.SetListener(mListener);
				mCharacters.Add(character);
				mCharacterVsCharacterCollision.Add(character);
			}

		// Start at time 0
		mTime = 0.0f;
		mHash = HashBytes(ReadOnlySpan<byte>.Empty);
	}

	public override void UpdateTest(PhysicsSystem inPhysicsSystem, TempAllocator ioTempAllocator, float inDeltaTime)
	{
		// Change direction every 2 seconds
		mTime += inDeltaTime;
		uint64 count = (uint64)(mTime / 2.0f) * (uint64)cNumCharactersX * (uint64)cNumCharactersY;

		foreach (CharacterVirtual ch in mCharacters)
		{
			// Calculate new vertical velocity
			Vec3 new_velocity;
			if (ch.GetGroundState() == CharacterVirtual.EGroundState.OnGround	// If on ground
				&& ch.GetLinearVelocity().GetY() < 0.1f)						// And not moving away from ground
				new_velocity = Vec3.sZero();
			else
				new_velocity = ch.GetLinearVelocity() * new Vec3(0, 1, 0);
			new_velocity += inPhysicsSystem.GetGravity() * inDeltaTime;

			// Deterministic random input
			uint64 hash = Hash(count);
			int x = (int)(hash % 10);
			int y = (int)((hash / 10) % 10);
			int speed = (int)((hash / 100) % 10);

			// Determine target position
			RVec3 target = new RVec3((Real)4.0 * x - (Real)20.0, (Real)5.0, (Real)4.0 * y - (Real)20.0);

			// Determine new character velocity
			Vec3 direction = ((Vec3)(target - ch.GetPosition())).NormalizedOr(Vec3.sZero());
			direction.SetY(0);
			new_velocity += (5.0f + 0.5f * speed) * direction;
			ch.SetLinearVelocity(new_velocity);

			// Update the character position
			CharacterVirtual.ExtendedUpdateSettings update_settings = new CharacterVirtual.ExtendedUpdateSettings();
			ch.ExtendedUpdate(inDeltaTime,
				inPhysicsSystem.GetGravity(),
				update_settings,
				inPhysicsSystem.GetDefaultBroadPhaseLayerFilter(Layers.MOVING),
				inPhysicsSystem.GetDefaultLayerFilter(Layers.MOVING),
				new BodyFilter(),
				new ShapeFilter(),
				ioTempAllocator);

			++count;
		}
	}

	public override void UpdateHash(ref uint64 ioHash)
	{
		// Hash the contact callback hash
		HashCombine(ref ioHash, mHash);

		// Hash the state of all characters
		foreach (CharacterVirtual ch in mCharacters)
			HashCombine(ref ioHash, ch.GetPosition());
	}

	public override void StopTest(PhysicsSystem inPhysicsSystem)
	{
		foreach (CharacterVirtual ch in mCharacters)
			mCharacterVsCharacterCollision.Remove(ch);
		mCharacters.Clear();
	}

	// See: CharacterContactListener
	public void OnContactAdded(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings)
	{
		HashCombine(ref mHash, 1);
		HashCombine(ref mHash, inCharacter.GetID());
		HashCombine(ref mHash, inContact.mBodyB);
		HashCombine(ref mHash, inContact.mSubShapeIDB.GetValue());
		HashCombine(ref mHash, inContact.mPosition);
		HashCombine(ref mHash, inContact.mContactNormal);
	}
	public void OnContactPersisted(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings)
	{
		HashCombine(ref mHash, 2);
		HashCombine(ref mHash, inCharacter.GetID());
		HashCombine(ref mHash, inContact.mBodyB);
		HashCombine(ref mHash, inContact.mSubShapeIDB.GetValue());
		HashCombine(ref mHash, inContact.mPosition);
		HashCombine(ref mHash, inContact.mContactNormal);
	}
	public void OnContactRemoved(CharacterVirtual inCharacter, in BodyID inBodyID2, in SubShapeID inSubShapeID2)
	{
		HashCombine(ref mHash, 3);
		HashCombine(ref mHash, inCharacter.GetID());
		HashCombine(ref mHash, inBodyID2);
		HashCombine(ref mHash, inSubShapeID2.GetValue());
	}
	public void OnCharacterContactAdded(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings)
	{
		HashCombine(ref mHash, 4);
		HashCombine(ref mHash, inCharacter.GetID());
		HashCombine(ref mHash, inContact.mCharacterB.GetID());
		HashCombine(ref mHash, inContact.mSubShapeIDB.GetValue());
		HashCombine(ref mHash, inContact.mPosition);
		HashCombine(ref mHash, inContact.mContactNormal);
	}
	public void OnCharacterContactPersisted(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings)
	{
		HashCombine(ref mHash, 5);
		HashCombine(ref mHash, inCharacter.GetID());
		HashCombine(ref mHash, inContact.mCharacterB.GetID());
		HashCombine(ref mHash, inContact.mSubShapeIDB.GetValue());
		HashCombine(ref mHash, inContact.mPosition);
		HashCombine(ref mHash, inContact.mContactNormal);
	}
	public void OnCharacterContactRemoved(CharacterVirtual inCharacter, in CharacterID inOtherCharacterID, in SubShapeID inSubShapeID2)
	{
		HashCombine(ref mHash, 6);
		HashCombine(ref mHash, inCharacter.GetID());
		HashCombine(ref mHash, inOtherCharacterID);
		HashCombine(ref mHash, inSubShapeID2.GetValue());
	}

	private const int cNumCharactersX = 10;
	private const int cNumCharactersY = 10;
	private const float cCharacterHeightStanding = 1.35f;
	private const float cCharacterRadiusStanding = 0.3f;
	private const float cInnerShapeFraction = 0.9f;
	private const float cStairsStepHeight = 0.3f;

	// Deviation: C# allows one base class, so the CharacterContactListener base is a nested listener that forwards to the scene
	private sealed class ContactListener : CharacterContactListener
	{
		private readonly CharacterVirtualScene mScene;

		public ContactListener(CharacterVirtualScene inScene) { mScene = inScene; }

		public override void OnContactAdded(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings) { mScene.OnContactAdded(inCharacter, inContact, ref ioSettings); }
		public override void OnContactPersisted(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings) { mScene.OnContactPersisted(inCharacter, inContact, ref ioSettings); }
		public override void OnContactRemoved(CharacterVirtual inCharacter, in BodyID inBodyID2, in SubShapeID inSubShapeID2) { mScene.OnContactRemoved(inCharacter, inBodyID2, inSubShapeID2); }
		public override void OnCharacterContactAdded(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings) { mScene.OnCharacterContactAdded(inCharacter, inContact, ref ioSettings); }
		public override void OnCharacterContactPersisted(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings) { mScene.OnCharacterContactPersisted(inCharacter, inContact, ref ioSettings); }
		public override void OnCharacterContactRemoved(CharacterVirtual inCharacter, in CharacterID inOtherCharacterID, in SubShapeID inSubShapeID2) { mScene.OnCharacterContactRemoved(inCharacter, inOtherCharacterID, inSubShapeID2); }
	}

	public CharacterVirtualScene() { mListener = new ContactListener(this); }

	private readonly CharacterContactListener mListener;
	private float mTime = 0.0f;
	private uint64 mHash = 0;
	private List<BodyCreationSettings> mWorld = new List<BodyCreationSettings>();
	private List<CharacterVirtual> mCharacters = new List<CharacterVirtual>();
	private CharacterVsCharacterCollisionSimple mCharacterVsCharacterCollision = new CharacterVsCharacterCollisionSimple();
}
