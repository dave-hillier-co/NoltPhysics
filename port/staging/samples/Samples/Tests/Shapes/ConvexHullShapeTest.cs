// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ConvexHullShapeTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Create tetrahedron
		List<Vec3> tetrahedron = new List<Vec3>();
		tetrahedron.Add(new Vec3(-5, 0, -5));
		tetrahedron.Add(new Vec3(0, 0, 5));
		tetrahedron.Add(new Vec3(5, 0, -5));
		tetrahedron.Add(new Vec3(0, -5, 0));

		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ConvexHullShapeSettings(tetrahedron), new RVec3(0, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Create box
		List<Vec3> box = new List<Vec3>();
		box.Add(new Vec3(5, 5, 5));
		box.Add(new Vec3(-5, 5, 5));
		box.Add(new Vec3(5, -5, 5));
		box.Add(new Vec3(-5, -5, 5));
		box.Add(new Vec3(5, 5, -5));
		box.Add(new Vec3(-5, 5, -5));
		box.Add(new Vec3(5, -5, -5));
		box.Add(new Vec3(-5, -5, -5));

		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ConvexHullShapeSettings(box), new RVec3(20, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Add a sphere of many points
		List<Vec3> sphere = new List<Vec3>();
		for (float theta = 0.0f; theta <= JPH_PI; theta += JPH_PI / 20.0f)
			for (float phi = 0.0f; phi <= 2.0f * JPH_PI; phi += 2.0f * JPH_PI / 20.0f)
				sphere.Add(5.0f * Vec3.sUnitSpherical(theta, phi));

		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ConvexHullShapeSettings(sphere), new RVec3(40, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Add a tapered cylinder of many points
		List<Vec3> tapered_cylinder = new List<Vec3>();
		for (float theta = 0.0f; theta <= 2.0f * JPH_PI; theta += JPH_PI / 128.0f)
		{
			tapered_cylinder.Add(4.0f * new Vec3(-0.1f, Sin(theta), Cos(theta)));
			tapered_cylinder.Add(4.5f * new Vec3(0.1f, Sin(theta), Cos(theta)));
		}

		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ConvexHullShapeSettings(tapered_cylinder), new RVec3(60, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Create convex hull with on one side nearly coplanar faces
		List<Vec3> coplanar = new List<Vec3>();
		coplanar.Add(new Vec3(1.04298747f, 4.68531752f, 0.858853102f));
		coplanar.Add(new Vec3(-1.00753999f, 4.63935566f, -0.959064901f));
		coplanar.Add(new Vec3(-1.01861656f, 4.72096348f, 0.846121550f));
		coplanar.Add(new Vec3(-2.37996006f, 1.26311386f, -1.10994697f));
		coplanar.Add(new Vec3(0.213164970f, 0.0198628306f, -1.70677519f));
		coplanar.Add(new Vec3(-2.27295995f, -0.899001241f, -0.472913086f));
		coplanar.Add(new Vec3(-1.85078228f, -1.25204790f, 2.42339849f));
		coplanar.Add(new Vec3(1.91183412f, -1.25204790f, 2.42339849f));
		coplanar.Add(new Vec3(-2.75279832f, 3.25019693f, 1.67055058f));
		coplanar.Add(new Vec3(-0.0697868019f, -2.78841114f, -0.422013819f));
		coplanar.Add(new Vec3(2.26410985f, -0.918261647f, -0.493922710f));
		coplanar.Add(new Vec3(0.765828013f, -2.82050991f, 1.91100550f));
		coplanar.Add(new Vec3(2.33326006f, 1.26643038f, -1.18808103f));
		coplanar.Add(new Vec3(-0.591650009f, 2.27845216f, -1.87628603f));
		coplanar.Add(new Vec3(-2.22145009f, 3.04359150f, 0.234738767f));
		coplanar.Add(new Vec3(-1.00753999f, 4.39097166f, -1.27783847f));
		coplanar.Add(new Vec3(0.995577991f, 4.39734173f, -1.27900386f));
		coplanar.Add(new Vec3(0.995577991f, 4.64572525f, -0.960230291f));
		coplanar.Add(new Vec3(2.74527335f, 3.06491613f, 1.77647924f));
		coplanar.Add(new Vec3(-1.53122997f, -2.18120861f, 2.31516361f));

		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ConvexHullShapeSettings(coplanar), new RVec3(80, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Bodies with random convex shapes
		// PORT-TODO(other): default_random_engine is constructed with no seed in the source; the brief maps it to Mt19937 with a seed only
		var random = new Mt19937();
		var hull_size = new UniformRealDistribution<float>(0.1f, 10.0f);
		for (int i = 0; i < 10; ++i)
		{
			// Create random points
			List<Vec3> points = new List<Vec3>();
			for (int j = 0; j < 20; ++j)
				points.Add(hull_size.Invoke(random) * Vec3.sRandom(random));

			mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ConvexHullShapeSettings(points), new RVec3(-90.0f + i * 18.0f, 10, 20), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
		}

		// Bodies with random convex polygons (this is not something you should be doing, but this tests the 2D convex hull shape generation and allows you to test the probe against them)
		for (int i = 0; i < 10; ++i)
		{
			// Create random points
			List<Vec3> points = new List<Vec3>();
			for (int j = 0; j < 20; ++j)
			{
				Vec3 v = hull_size.Invoke(random) * Vec3.sRandom(random);
				v.SetZ(0.0f);
				points.Add(v);
			}

			// Convex hull needs to be created with convex radius of 0 because the shape has no volume, so we cannot move the planes backwards to make space for the convex radius
			ShapeSettings shape_settings = new ConvexHullShapeSettings(points, 0.0f);

			BodyCreationSettings creation_settings = new BodyCreationSettings(shape_settings, new RVec3(-90.0f + i * 18.0f, 10, 40), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);

			// The polygon has no volume, so we need to provide a dummy mass and inertia for this shape
			creation_settings.mOverrideMassProperties = EOverrideMassProperties.MassAndInertiaProvided;
			creation_settings.mMassPropertiesOverride.mMass = 1.0f;
			creation_settings.mMassPropertiesOverride.mInertia = Mat44.sIdentity();

			mBodyInterface.CreateAndAddBody(creation_settings, EActivation.Activate);
		}
	}
}
