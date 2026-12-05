// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Tests the RotatedTranslated shape
public class RotatedTranslatedShapeTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Create a cone centered on the origin with the point pointing upwards
		List<Vec3> points = new List<Vec3>();
		points.Add(new Vec3(0, 2.5f, 0));
		for (float a = 0; a < DegreesToRadians(360); a += DegreesToRadians(36))
			points.Add(new Vec3(Sin(a), -2.5f, Cos(a)));
		ConvexHullShapeSettings convex_hull = new ConvexHullShapeSettings(points);

		// Offset and rotate so that the cone is upside down on its point
		RotatedTranslatedShapeSettings rot_trans = new RotatedTranslatedShapeSettings(new Vec3(0, 2.5f, 0), Quat.sRotation(Vec3.sAxisX(), JPH_PI), convex_hull);

		// Place at 0 so that the point touches the floor
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(rot_trans, RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
	}
}
