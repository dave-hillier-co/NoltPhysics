// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ScaledConvexHullShapeTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Create tetrahedron
		List<Vec3> tetrahedron = new List<Vec3>();
		tetrahedron.Add(Vec3.sZero());
		tetrahedron.Add(new Vec3(10, 0, 12.5f));
		tetrahedron.Add(new Vec3(15, 0, 2.5f));
		tetrahedron.Add(new Vec3(10, -5, 5));

		// Create vertices for box
		List<Vec3> box = new List<Vec3>();
		box.Add(new Vec3(1, 2, 3));
		box.Add(new Vec3(-1, 2, 3));
		box.Add(new Vec3(1, -2, 3));
		box.Add(new Vec3(-1, -2, 3));
		box.Add(new Vec3(1, 2, -3));
		box.Add(new Vec3(-1, 2, -3));
		box.Add(new Vec3(1, -2, -3));
		box.Add(new Vec3(-1, -2, -3));

		// Rotate and translate vertices
		Mat44 m = Mat44.sTranslation(new Vec3(3.0f, -2.0f, 1.0f)) * Mat44.sRotationY(0.2f * JPH_PI) * Mat44.sRotationZ(0.1f * JPH_PI);
		foreach (ref Vec3 v in CollectionsMarshal.AsSpan(box))
			v = m * v;

		// Create convex hulls
		ShapeSettings[] hull_shape = [new ConvexHullShapeSettings(tetrahedron), new ConvexHullShapeSettings(box)];

		for (int i = 0; i < 2; ++i)
		{
			// Original shape
			mBodyInterface.CreateAndAddBody(new BodyCreationSettings(hull_shape[i], new RVec3(-40, 10, i * 20.0f), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

			// Uniformly scaled shape
			mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(hull_shape[i], Vec3.sReplicate(0.25f)), new RVec3(-20, 10, i * 20.0f), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

			// Non-uniform scaled shape
			mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(hull_shape[i], new Vec3(0.25f, 0.5f, 1.5f)), new RVec3(0, 10, i * 20.0f), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

			// Flipped in 2 axis
			mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(hull_shape[i], new Vec3(-0.25f, 0.5f, -1.5f)), new RVec3(20, 10, i * 20.0f), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

			// Inside out
			mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(hull_shape[i], new Vec3(-0.25f, 0.5f, 1.5f)), new RVec3(40, 10, i * 20.0f), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
		}
	}
}
