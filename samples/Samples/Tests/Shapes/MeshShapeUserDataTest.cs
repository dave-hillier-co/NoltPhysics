// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

public class MeshShapeUserDataTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Shows how to store per triangle user data in a mesh shape and how to retrieve it.";
	}

	// See: Test
	public override void Initialize()
	{
		var random = new Mt19937();

		// Create regular grid of triangles
		uint32 user_data = 0;
		TriangleList[] triangles = new TriangleList[2];
		triangles[0] = new TriangleList();
		triangles[1] = new TriangleList();
		for (int x = -10; x < 10; ++x)
			for (int z = -10; z < 10; ++z)
			{
				float x1 = 10.0f * x;
				float z1 = 10.0f * z;
				float x2 = x1 + 10.0f;
				float z2 = z1 + 10.0f;

				Float3 v1 = new Float3(x1, 0, z1);
				Float3 v2 = new Float3(x2, 0, z1);
				Float3 v3 = new Float3(x1, 0, z2);
				Float3 v4 = new Float3(x2, 0, z2);

				triangles[random.Invoke() & 1].Add(new Triangle(v1, v3, v4, 0, user_data++));
				triangles[random.Invoke() & 1].Add(new Triangle(v1, v4, v2, 0, user_data++));
			}

		// Create a compound with 2 meshes
		StaticCompoundShapeSettings compound_settings = new StaticCompoundShapeSettings();
		// compound_settings.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
		foreach (TriangleList t in triangles)
		{
			// Shuffle the triangles
			PortAlgorithms.Shuffle(t, random);

			// Create mesh
			MeshShapeSettings mesh_settings = new MeshShapeSettings(t);
			mesh_settings.PerTriangleUserData = true;
			compound_settings.AddShape(Vec3.Zero(), Quat.Identity(), mesh_settings.Create().Get());
		}

		// Create body
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(compound_settings, RVec3.Zero(), Quat.Rotation(Vec3.AxisX(), 0.25f * JPH_PI), MotionType.Static, Layers.NON_MOVING), Activation.DontActivate);

		// 1 body with zero friction
		BodyCreationSettings bcs = new BodyCreationSettings(new BoxShape(Vec3.Replicate(2.0f)), new RVec3(0, 55.0f, -50.0f), Quat.Rotation(Vec3.AxisX(), 0.25f * JPH_PI), MotionType.Dynamic, Layers.MOVING);
		bcs.Friction = 0.0f;
		bcs.EnhancedInternalEdgeRemoval = true; // Needed because the 2 meshes have a lot of active edges
		mBodyInterface.CreateAndAddBody(bcs, Activation.Activate);
	}

	[SkipLocalsInit]
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Cast a ray
		RayCastResult hit = new RayCastResult();
		RRayCast ray = new RRayCast(inParams.mCameraState.mPos, inParams.mCameraState.mForward * 100.0f);
		mPhysicsSystem.GetNarrowPhaseQuery().CastRay(ray, ref hit);

		// Get body (if there was a hit)
		using var @lock = new BodyLockRead(mPhysicsSystem.BodyLockInterface, hit.BodyID);
		if (@lock.SucceededAndIsInBroadPhase())
		{
			// Get the leaf shape (mesh shape in this case)
			Unsafe.SkipInit(out SubShapeID remainder);
			Shape shape = @lock.GetBody().GetShape().GetLeafShape(hit.SubShapeID2, out remainder);
			if (shape.Type == ShapeType.Mesh)
			{
				// Get user data from the triangle that was hit
				uint32 user_data = ((MeshShape)shape).GetTriangleUserData(remainder);

				// Draw it on screen
				RVec3 hit_pos = ray.GetPointOnRay(hit.Fraction);
				mDebugRenderer.DrawText3D(hit_pos, string.Create(CultureInfo.InvariantCulture, $"UserData: {user_data}"));
			}
		}
	}
}
