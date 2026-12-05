// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

internal class CharacterGatheringTest : Test, IDisposable
{
	// PORT-TODO(destructor): the source destructor removes each character from the physics system and clears the list; confirm the base Test has no Dispose to override
	public void Dispose()
	{
		foreach (Character c in mCharacters)
			c.RemoveFromPhysicsSystem();
		mCharacters.Clear();
	}

	// Description of the test
	public override string GetDescription()
	{
		return	"Creates a lot of Characters that will start moving towards the origin as a stress test";
	}

	// Initialize the test
	public override void Initialize()
	{
		const int n = 128;
		const float cell_size = 1.0f;
		const float max_height = 5.0f;

		// Create height field
		List<float> terrain = new List<float>();
		terrain.Resize(n * n);
		for (int y = 0; y < n; ++y)
			for (int x = 0; x < n; ++x)
				terrain[y * n + x] = max_height * PerlinNoise3((float)x * 8.0f / n, 0, (float)y * 8.0f / n, 256, 256, 256);
		Vec3 terrain_offset = new Vec3(-0.5f * cell_size * n, -2.0f, -0.5f * cell_size * n);
		Vec3 terrain_scale = new Vec3(cell_size, 1.0f, cell_size);
		// PORT-TODO(other): HeightFieldShapeSettings takes a sample count after the height span; the count is kept as written until the type map rule for const T * with count is confirmed against the callee
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new HeightFieldShapeSettings(CollectionsMarshal.AsSpan(terrain), terrain_offset, terrain_scale, n), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Create characters
		Shape character_shape = new RotatedTranslatedShapeSettings(new Vec3(0, 0.5f * cCharacterHeightStanding + cCharacterRadiusStanding, 0), Quat.sIdentity(), new CapsuleShape(0.5f * cCharacterHeightStanding, cCharacterRadiusStanding)).Create().Get();
		for (int y = 0; y < cNumCharactersY; ++y)
			for (int x = 0; x < cNumCharactersX; ++x)
			{
				CharacterSettings csettings = new CharacterSettings();
				csettings.mLayer = Layers.MOVING;
				csettings.mShape = character_shape;
				csettings.mSupportingVolume = new Plane(Vec3.sAxisY(), -cCharacterRadiusStanding); // Accept contacts that touch the lower sphere of the capsule

				Character c = new Character(csettings, new RVec3((Real)5.0 * (x - cNumCharactersX / 2), (Real)2.0, (Real)5.0 * (y - cNumCharactersY / 2)), Quat.sIdentity(), 0, mPhysicsSystem);
				c.AddToPhysicsSystem(EActivation.Activate);
				mCharacters.Add(c);
			}
	}

	// Update the test, called before the physics update
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		foreach (Character c in mCharacters)
			if (c.IsSupported())
			{
				// Update velocity
				Vec3 current_velocity = c.GetLinearVelocity();
				Vec3 movement_direction = -new Vec3(c.GetPosition()).Normalized();
				Vec3 desired_velocity = sCharacterSpeed * movement_direction;
				desired_velocity.SetY(current_velocity.GetY());
				Vec3 new_velocity = 0.75f * current_velocity + 0.25f * desired_velocity;
				c.SetLinearVelocity(new_velocity);
			}
	}

	// Update the test, called after the physics update
	public override void PostPhysicsUpdate(float inDeltaTime)
	{
		// Fetch the new ground properties
		foreach (Character c in mCharacters)
			c.PostSimulation(cCollisionTolerance);
	}

	private const int cNumCharactersX = 20;
	private const int cNumCharactersY = 20;
	private const float sCharacterSpeed = 6.0f;
	private const float cCharacterHeightStanding = 1.35f;
	private const float cCharacterRadiusStanding = 0.3f;
	private const float cCollisionTolerance = 0.05f;

	private List<Character> mCharacters = new List<Character>();
}
