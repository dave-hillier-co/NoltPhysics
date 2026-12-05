// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class FrictionPerTriangleTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return	"Demonstrates how you can use a contact listener and your own material definition to get friction and restitution per triangle or per sub shape of a compound shape.\n" +
				"Friction increases while going down the slope. Box should eventually stop.";
	}

	// See: Test
	public override void Initialize()
	{
		const int num_sections = 5;
		const float section_size = 50.0f;

		// Create a strip of triangles
		TriangleList triangles = new TriangleList();
		for (int z = 0; z <= num_sections; ++z)
		{
			float z1 = section_size * (z - 0.5f * num_sections);
			float z2 = z1 + section_size;

			Float3 v1 = new Float3(-100.0f, 0, z1);
			Float3 v2 = new Float3(100.0f, 0, z1);
			Float3 v3 = new Float3(-100.0f, 0, z2);
			Float3 v4 = new Float3(100.0f, 0, z2);

			triangles.Add(new Triangle(v1, v3, v4, (uint)z));
			triangles.Add(new Triangle(v1, v4, v2, (uint)z));
		}

		// Create materials with increasing friction
		PhysicsMaterialList materials = new PhysicsMaterialList();
		for (uint i = 0; i <= num_sections; ++i)
		{
			float friction = (float)i / (float)num_sections;
			materials.Add(new MyMaterial("Friction " + ConvertToString(friction), Color.GetDistinctColor((int)i), friction, 0.0f));
		}

		// A ramp
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new MeshShapeSettings(triangles, materials), RVec3.Zero(), Quat.Rotation(Vec3.AxisX(), 0.2f * JPH_PI), MotionType.Static, Layers.NON_MOVING), Activation.DontActivate);

		// A box with friction 1 that slides down the ramp
		BoxShape box_shape = new BoxShape(new Vec3(2.0f, 2.0f, 2.0f), DefaultConvexRadius, new MyMaterial("Box Friction 1", Color.Yellow, 1.0f, 0.0f));
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(box_shape, new RVec3(0, 60.0f, -75.0f), Quat.Rotation(Vec3.AxisX(), 0.2f * JPH_PI), MotionType.Dynamic, Layers.MOVING), Activation.Activate);
	}

	/// <summary>
	/// A custom material implementation that stores its own friction and restitution
	/// Note: Make sure you set PhysicsMaterial::sDefault to something your application understands (explicitly check PhysicsMaterial::sDefault to prevent casting to the wrong type in sGetFrictionAndRestitution)
	/// </summary>
	public class MyMaterial : PhysicsMaterialSimple
	{
		// Note: Not implementing serialization because we don't serialize this material in this example!

		/// <summary>
		/// Constructor
		/// </summary>
		public MyMaterial(string inName, ColorArg inColor, float inFriction, float inRestitution) : base(inName, inColor)
		{
			mFriction = inFriction;
			mRestitution = inRestitution;
		}

		public float mFriction;
		public float mRestitution;
	}

	/// <summary>
	/// Extract custom friction and restitution from a body and sub shape ID
	/// </summary>
	public static void sGetFrictionAndRestitution(Body inBody, in SubShapeID inSubShapeID, out float outFriction, out float outRestitution)
	{
		// Get the material that corresponds to the sub shape ID
		PhysicsMaterial material = inBody.GetShape().GetMaterial(inSubShapeID);
		if (material == PhysicsMaterial.Default)
		{
			// This is the default material, use the settings from the body (note all bodies in our test have a material so this should not happen)
			outFriction = inBody.Friction;
			outRestitution = inBody.Restitution;
		}
		else
		{
			// If it's not the default material we know its a material that we created so we can cast it and get the values
			MyMaterial my_material = (MyMaterial)material;
			outFriction = my_material.mFriction;
			outRestitution = my_material.mRestitution;
		}
	}

	/// <summary>
	/// Calculates and overrides friction and restitution settings for a contact between two bodies
	/// </summary>
	public static void sOverrideContactSettings(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		// Get the custom friction and restitution for both bodies
		float friction1, friction2, restitution1, restitution2;
		sGetFrictionAndRestitution(inBody1, inManifold.SubShapeID1, out friction1, out restitution1);
		sGetFrictionAndRestitution(inBody2, inManifold.SubShapeID2, out friction2, out restitution2);

		// Use the default formulas for combining friction and restitution
		ioSettings.CombinedFriction = Sqrt(friction1 * friction2);
		ioSettings.CombinedRestitution = (restitution1 < restitution2 ? restitution2 : restitution1);
	}

	// If this test implements a contact listener, it should be returned here
	public override ContactListener GetContactListener()
	{
		mContactListener ??= new ContactListenerAdapter(this);
		return mContactListener;
	}

	// Forwards ContactListener callbacks to the test, since C# has a single base class
	private sealed class ContactListenerAdapter : ContactListener
	{
		private readonly FrictionPerTriangleTest mOwner;

		public ContactListenerAdapter(FrictionPerTriangleTest inOwner)
		{
			mOwner = inOwner;
		}

		public override void OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
		{
			mOwner.OnContactAdded(inBody1, inBody2, inManifold, ref ioSettings);
		}

		public override void OnContactPersisted(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
		{
			mOwner.OnContactPersisted(inBody1, inBody2, inManifold, ref ioSettings);
		}
	}

	private ContactListener? mContactListener;

	// See: ContactListener
	public void OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		sOverrideContactSettings(inBody1, inBody2, inManifold, ref ioSettings);
	}

	// See: ContactListener
	public void OnContactPersisted(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		sOverrideContactSettings(inBody1, inBody2, inManifold, ref ioSettings);
	}
}
