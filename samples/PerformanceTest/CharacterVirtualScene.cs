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
	public override string GetName() => "CharacterVirtual";

	public override bool Load(string assetPath)
	{
		const int n = 100;
		const float CellSize = 0.5f;
		const float MaxHeight = 2.0f;
		float center = n * CellSize / 2;

		// Create vertices
		const int NumVertices = (n + 1) * (n + 1);
		VertexList vertices = new();
		vertices.Resize(NumVertices);
		for (int x = 0; x <= n; ++x)
			for (int z = 0; z <= n; ++z)
			{
				float height = Sin((float)x * 20.0f / n) * Cos((float)z * 20.0f / n);
				vertices[z * (n + 1) + x] = new Float3(CellSize * x, MaxHeight * height, CellSize * z);
			}

		// Create regular grid of triangles
		const int NumTriangles = n * n * 2;
		IndexedTriangleList indices = new();
		indices.Resize(NumTriangles);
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
		BodyCreationSettings mesh = new(new MeshShapeSettings(vertices, indices), new RVec3((Real)(-center), 0, (Real)(-center)), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
		_world.Add(new BodyCreationSettings(mesh));

		// Create pyramid stairs
		for (int i = 0; i < 10; ++i)
		{
			float width = 4.0f - 0.4f * i;
			BodyCreationSettings step = new(new BoxShape(new Vec3(width, 0.5f * cStairsStepHeight, width)), new RVec3(-(Real)4.0, -(Real)1.0 + (Real)(i * cStairsStepHeight), 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
			_world.Add(new BodyCreationSettings(step));
		}

		// Create wall consisting of vertical pillars
		Shape wall = new BoxShape(new Vec3(0.1f, 2.5f, 0.1f), 0.0f);
		for (int z = 0; z < 10; ++z)
		{
			BodyCreationSettings bcs = new(wall, new RVec3((Real)2.0, (Real)1.0, (Real)2.0 + (Real)0.2 * z), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
			_world.Add(new BodyCreationSettings(bcs));
		}

		// Create some dynamic boxes
		Shape box = new BoxShape(Vec3.sReplicate(0.25f));
		for (int x = 0; x < 10; ++x)
			for (int z = 0; z < 10; ++z)
			{
				BodyCreationSettings bcs = new(box, new RVec3((Real)4.0 * x - (Real)20.0, (Real)5.0, (Real)4.0 * z - (Real)20.0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
				bcs.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
				bcs.mMassPropertiesOverride.mMass = 1.0f;
				_world.Add(new BodyCreationSettings(bcs));
			}

		return true;
	}

	public override void StartTest(PhysicsSystem physicsSystem, EMotionQuality motionQuality)
	{
		// Construct bodies
		BodyInterface bi = physicsSystem.GetBodyInterface();
		foreach (BodyCreationSettings bcs in _world)
			if (bcs.mMotionType == EMotionType.Dynamic)
			{
				bcs.mMotionQuality = motionQuality;
				bi.CreateAndAddBody(bcs, EActivation.Activate);
			}
			else
				bi.CreateAndAddBody(bcs, EActivation.DontActivate);

		// Construct characters
		CharacterID.sSetNextCharacterID();
		Shape standingShape = new RotatedTranslatedShapeSettings(new Vec3(0, 0.5f * cCharacterHeightStanding + cCharacterRadiusStanding, 0), Quat.sIdentity(), new CapsuleShape(0.5f * cCharacterHeightStanding, cCharacterRadiusStanding)).Create().Get();
		Shape innerStandingShape = new RotatedTranslatedShapeSettings(new Vec3(0, 0.5f * cCharacterHeightStanding + cCharacterRadiusStanding, 0), Quat.sIdentity(), new CapsuleShape(0.5f * cInnerShapeFraction * cCharacterHeightStanding, cInnerShapeFraction * cCharacterRadiusStanding)).Create().Get();
		for (int y = 0; y < cNumCharactersY; ++y)
			for (int x = 0; x < cNumCharactersX; ++x)
			{
				CharacterVirtualSettings settings = new();
				settings.mShape = standingShape;
				settings.mSupportingVolume = new Plane(Vec3.sAxisY(), -cCharacterRadiusStanding); // Accept contacts that touch the lower sphere of the capsule
				settings.mInnerBodyShape = innerStandingShape;
				settings.mInnerBodyLayer = Layers.MOVING;
				CharacterVirtual character = new(settings, new RVec3((Real)4.0 * x - (Real)20.0, (Real)2.0, (Real)4.0 * y - (Real)20.0), Quat.sIdentity(), 0, physicsSystem);
				character.SetCharacterVsCharacterCollision(_characterVsCharacterCollision);
				character.SetListener(_listener);
				_characters.Add(character);
				_characterVsCharacterCollision.Add(character);
			}

		// Start at time 0
		_time = 0.0f;
		_hash = HashBytes(ReadOnlySpan<byte>.Empty);
	}

	public override void UpdateTest(PhysicsSystem physicsSystem, TempAllocator tempAllocator, float deltaTime)
	{
		// Change direction every 2 seconds
		_time += deltaTime;
		uint64 count = (uint64)(_time / 2.0f) * (uint64)cNumCharactersX * (uint64)cNumCharactersY;

		foreach (CharacterVirtual ch in _characters)
		{
			// Calculate new vertical velocity
			Vec3 newVelocity;
			if (ch.GetGroundState() == CharacterVirtual.EGroundState.OnGround	// If on ground
				&& ch.GetLinearVelocity().GetY() < 0.1f)						// And not moving away from ground
				newVelocity = Vec3.sZero();
			else
				newVelocity = ch.GetLinearVelocity() * new Vec3(0, 1, 0);
			newVelocity += physicsSystem.GetGravity() * deltaTime;

			// Deterministic random input
			uint64 hash = Hash(count);
			int x = (int)(hash % 10);
			int y = (int)((hash / 10) % 10);
			int speed = (int)((hash / 100) % 10);

			// Determine target position
			RVec3 target = new((Real)4.0 * x - (Real)20.0, (Real)5.0, (Real)4.0 * y - (Real)20.0);

			// Determine new character velocity
			Vec3 direction = ((Vec3)(target - ch.GetPosition())).NormalizedOr(Vec3.sZero());
			direction.SetY(0);
			newVelocity += (5.0f + 0.5f * speed) * direction;
			ch.SetLinearVelocity(newVelocity);

			// Update the character position
			CharacterVirtual.ExtendedUpdateSettings updateSettings = new();
			ch.ExtendedUpdate(deltaTime,
				physicsSystem.GetGravity(),
				updateSettings,
				physicsSystem.GetDefaultBroadPhaseLayerFilter(Layers.MOVING),
				physicsSystem.GetDefaultLayerFilter(Layers.MOVING),
				new BodyFilter(),
				new ShapeFilter(),
				tempAllocator);

			++count;
		}
	}

	public override void UpdateHash(ref uint64 hash)
	{
		// Hash the contact callback hash
		HashCombine(ref hash, _hash);

		// Hash the state of all characters
		foreach (CharacterVirtual ch in _characters)
			HashCombine(ref hash, ch.GetPosition());
	}

	public override void StopTest(PhysicsSystem physicsSystem)
	{
		foreach (CharacterVirtual ch in _characters)
			_characterVsCharacterCollision.Remove(ch);
		_characters.Clear();
	}

	// See: CharacterContactListener
	public void OnContactAdded(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings)
	{
		HashCombine(ref _hash, 1);
		HashCombine(ref _hash, character.GetID());
		HashCombine(ref _hash, contact.mBodyB);
		HashCombine(ref _hash, contact.mSubShapeIDB.GetValue());
		HashCombine(ref _hash, contact.mPosition);
		HashCombine(ref _hash, contact.mContactNormal);
	}
	public void OnContactPersisted(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings)
	{
		HashCombine(ref _hash, 2);
		HashCombine(ref _hash, character.GetID());
		HashCombine(ref _hash, contact.mBodyB);
		HashCombine(ref _hash, contact.mSubShapeIDB.GetValue());
		HashCombine(ref _hash, contact.mPosition);
		HashCombine(ref _hash, contact.mContactNormal);
	}
	public void OnContactRemoved(CharacterVirtual character, in BodyID bodyID2, in SubShapeID subShapeID2)
	{
		HashCombine(ref _hash, 3);
		HashCombine(ref _hash, character.GetID());
		HashCombine(ref _hash, bodyID2);
		HashCombine(ref _hash, subShapeID2.GetValue());
	}
	public void OnCharacterContactAdded(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings)
	{
		HashCombine(ref _hash, 4);
		HashCombine(ref _hash, character.GetID());
		HashCombine(ref _hash, contact.mCharacterB.GetID());
		HashCombine(ref _hash, contact.mSubShapeIDB.GetValue());
		HashCombine(ref _hash, contact.mPosition);
		HashCombine(ref _hash, contact.mContactNormal);
	}
	public void OnCharacterContactPersisted(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings)
	{
		HashCombine(ref _hash, 5);
		HashCombine(ref _hash, character.GetID());
		HashCombine(ref _hash, contact.mCharacterB.GetID());
		HashCombine(ref _hash, contact.mSubShapeIDB.GetValue());
		HashCombine(ref _hash, contact.mPosition);
		HashCombine(ref _hash, contact.mContactNormal);
	}
	public void OnCharacterContactRemoved(CharacterVirtual character, in CharacterID otherCharacterID, in SubShapeID subShapeID2)
	{
		HashCombine(ref _hash, 6);
		HashCombine(ref _hash, character.GetID());
		HashCombine(ref _hash, otherCharacterID);
		HashCombine(ref _hash, subShapeID2.GetValue());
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
		private readonly CharacterVirtualScene _scene;

		public ContactListener(CharacterVirtualScene scene) { _scene = scene; }

		public override void OnContactAdded(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings) => _scene.OnContactAdded(character, contact, ref settings);
		public override void OnContactPersisted(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings) => _scene.OnContactPersisted(character, contact, ref settings);
		public override void OnContactRemoved(CharacterVirtual character, in BodyID bodyID2, in SubShapeID subShapeID2) => _scene.OnContactRemoved(character, bodyID2, subShapeID2);
		public override void OnCharacterContactAdded(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings) => _scene.OnCharacterContactAdded(character, contact, ref settings);
		public override void OnCharacterContactPersisted(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings) => _scene.OnCharacterContactPersisted(character, contact, ref settings);
		public override void OnCharacterContactRemoved(CharacterVirtual character, in CharacterID otherCharacterID, in SubShapeID subShapeID2) => _scene.OnCharacterContactRemoved(character, otherCharacterID, subShapeID2);
	}

	public CharacterVirtualScene() { _listener = new ContactListener(this); }

	private readonly CharacterContactListener _listener;
	private float _time = 0.0f;
	private uint64 _hash = 0;
	private readonly List<BodyCreationSettings> _world = new();
	private readonly List<CharacterVirtual> _characters = new();
	private readonly CharacterVsCharacterCollisionSimple _characterVsCharacterCollision = new();
}
