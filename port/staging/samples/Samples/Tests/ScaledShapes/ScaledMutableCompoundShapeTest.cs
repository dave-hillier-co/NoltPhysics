// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ScaledMutableCompoundShapeTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Left end
		List<Vec3> end1 = new List<Vec3>();
		end1.Add(new Vec3(0, 0, 0));
		end1.Add(new Vec3(0, 0, 1));
		end1.Add(new Vec3(2, 0, 0));
		end1.Add(new Vec3(2, 0, 1));
		end1.Add(new Vec3(0, 1, 0));
		end1.Add(new Vec3(0, 1, 1));
		end1.Add(new Vec3(2, 1, 0));
		end1.Add(new Vec3(2, 1, 1));
		ShapeSettings end1_shape = new ConvexHullShapeSettings(end1);

		// Right end
		List<Vec3> end2 = new List<Vec3>();
		end2.Add(new Vec3(0, 0, 0));
		end2.Add(new Vec3(0, 0, 5));
		end2.Add(new Vec3(0, 1, 0));
		end2.Add(new Vec3(0, 1, 5));
		end2.Add(new Vec3(1, 0, 0));
		end2.Add(new Vec3(1, 0, 5));
		end2.Add(new Vec3(1, 1, 0));
		end2.Add(new Vec3(1, 1, 5));
		ShapeSettings end2_shape = new ConvexHullShapeSettings(end2);

		// Central part
		List<Vec3> center = new List<Vec3>();
		center.Add(new Vec3(0, 0, 0));
		center.Add(new Vec3(0, 0, 1));
		center.Add(new Vec3(0, 1, 0));
		center.Add(new Vec3(0, 1, 1));
		center.Add(new Vec3(10, 0, 0));
		center.Add(new Vec3(10, 0, 1));
		center.Add(new Vec3(10, 1, 0));
		center.Add(new Vec3(10, 1, 1));
		ShapeSettings center_shape = new ConvexHullShapeSettings(center);

		// Create compound
		MutableCompoundShapeSettings compound_shape = new MutableCompoundShapeSettings();
		compound_shape.AddShape(new Vec3(-5, -1.5f, -0.5f), Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI), end1_shape);
		compound_shape.AddShape(new Vec3(5, -0.5f, -0.5f), Quat.sIdentity(), end2_shape);
		compound_shape.AddShape(new Vec3(-5, -0.5f, -0.5f), Quat.sIdentity(), center_shape);

		// Original shape
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(compound_shape, new RVec3(-40, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Uniformly scaled shape
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(compound_shape, Vec3.sReplicate(0.25f)), new RVec3(-20, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Non-uniform scaled shape
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(compound_shape, new Vec3(0.25f, 0.5f, 1.5f)), new RVec3(0, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Flipped in 2 axis
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(compound_shape, new Vec3(-0.25f, 0.5f, -1.5f)), new RVec3(20, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Inside out
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(compound_shape, new Vec3(-0.25f, 0.5f, 1.5f)), new RVec3(40, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
	}
}
