// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Renders pairs of objects and their collisions. Use Z, X, C keys to control distance.
public class InteractivePairsTest : Test
{
	// Process input
	public override void ProcessInput(in ProcessInputParams inParams)
	{
		// Keyboard controls
		if (inParams.mKeyboard.IsKeyPressed(EKey.Z))
		{
			mKeyboardMode = true;
			mDistance -= inParams.mDeltaTime;
		}
		else if (inParams.mKeyboard.IsKeyPressed(EKey.C))
		{
			mKeyboardMode = true;
			mDistance += inParams.mDeltaTime;
		}
		else if (inParams.mKeyboard.IsKeyPressed(EKey.X))
		{
			mKeyboardMode = false;
		}

		// Auto update
		if (!mKeyboardMode)
			mDistance -= inParams.mDeltaTime;

		// Clamp distance
		if (mDistance < -4.0f)
			mDistance = 4.0f;
		if (mDistance > 4.0f)
			mDistance = -4.0f;
	}

	// Update the test, called before the physics update
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		float z = 0.0f;

		const float r1 = 0.25f * JPH_PI;
		float r2 = ATan(1.0f / Sqrt(2.0f)); // When rotating cube by 45 degrees the one axis becomes sqrt(2) long while the other stays at length 1

		for (int i = 0; i < 2; ++i)
		{
			float cvx_radius = i == 0 ? 0.0f : 0.1f; // First round without convex radius, second with
			float edge_len = 1.0f - cvx_radius;
			AABox b = new AABox(new Vec3(-edge_len, -edge_len, -edge_len), new Vec3(edge_len, edge_len, edge_len));

			// Face vs face
			TestBoxVsBox(new Vec3(0, 0, z), new Vec3(0, 0, 0), cvx_radius, b, new Vec3(mDistance, 0, z), new Vec3(0, 0, 0), cvx_radius, b);
			z += 4;
			TestBoxVsBox(new Vec3(0, 0, z), new Vec3(0, 0, 0), cvx_radius, b, new Vec3(mDistance, 0, z), new Vec3(r1, 0, 0), cvx_radius, b);
			z += 4;

			// Face vs edge
			TestBoxVsBox(new Vec3(0, 0, z), new Vec3(0, 0, 0), cvx_radius, b, new Vec3(mDistance, 0, z), new Vec3(0, r1, 0), cvx_radius, b);
			z += 4;
			TestBoxVsBox(new Vec3(0, 0, z), new Vec3(0, 0, 0), cvx_radius, b, new Vec3(mDistance, 0, z), new Vec3(0, 0, r1), cvx_radius, b);
			z += 4;

			// Face vs vertex
			TestBoxVsBox(new Vec3(0, 0, z), new Vec3(0, 0, 0), cvx_radius, b, new Vec3(mDistance, 0, z), new Vec3(0, r2, r1), cvx_radius, b);
			z += 4;

			// Edge vs edge
			TestBoxVsBox(new Vec3(0, 0, z), new Vec3(0, r1, 0), cvx_radius, b, new Vec3(mDistance, 0, z), new Vec3(0, r1, 0), cvx_radius, b);
			z += 4;
			TestBoxVsBox(new Vec3(0, 0, z), new Vec3(0, 0, r1), cvx_radius, b, new Vec3(mDistance, 0, z), new Vec3(0, r1, 0), cvx_radius, b);
			z += 4;

			// Edge vs vertex
			TestBoxVsBox(new Vec3(0, 0, z), new Vec3(0, r2, r1), cvx_radius, b, new Vec3(mDistance, 0, z), new Vec3(0, r2, r1), cvx_radius, b);
			z += 4;

			// Sphere vs face
			TestSphereVsBox(new Vec3(0, 0, z), 1.0f, new Vec3(mDistance, 0, z), new Vec3(0, 0, 0), cvx_radius, b);
			z += 4;
			TestSphereVsBox(new Vec3(0, 0, z), 1.0f, new Vec3(mDistance, 0, z), new Vec3(r1, 0, 0), cvx_radius, b);
			z += 4;

			// Sphere vs edge
			TestSphereVsBox(new Vec3(0, 0, z), 1.0f, new Vec3(mDistance, 0, z), new Vec3(0, r1, 0), cvx_radius, b);
			z += 4;
			TestSphereVsBox(new Vec3(0, 0, z), 1.0f, new Vec3(mDistance, 0, z), new Vec3(0, 0, r1), cvx_radius, b);
			z += 4;

			// Sphere vs vertex
			TestSphereVsBox(new Vec3(0, 0, z), 1.0f, new Vec3(mDistance, 0, z), new Vec3(0, r2, r1), cvx_radius, b);
			z += 4;

			// Sphere vs sphere
			TestSphereVsSphere(new Vec3(0, 0, z), 1.0f, new Vec3(mDistance, 0, z), 1.0f, i == 1);
			z += 4;
		}
	}

	[SkipLocalsInit]
	private void TestBoxVsBox(Vec3Arg inTranslationA, Vec3Arg inRotationA, float inConvexRadiusA, in AABox inA, Vec3Arg inTranslationB, Vec3Arg inRotationB, float inConvexRadiusB, in AABox inB)
	{
		Mat44 mat_a = Mat44.Translation(inTranslationA) * Mat44.RotationX(inRotationA.GetX()) * Mat44.RotationY(inRotationA.GetY()) * Mat44.RotationZ(inRotationA.GetZ());
		scoped TransformedConvexObject<AABox> a = new TransformedConvexObject<AABox>(mat_a, inA);

		Mat44 mat_b = Mat44.Translation(inTranslationB) * Mat44.RotationX(inRotationB.GetX()) * Mat44.RotationY(inRotationB.GetY()) * Mat44.RotationZ(inRotationB.GetZ());
		scoped TransformedConvexObject<AABox> b = new TransformedConvexObject<AABox>(mat_b, inB);

		EPAPenetrationDepth pen_depth = new EPAPenetrationDepth();
		Vec3 v = Vec3.AxisX(), pa, pb;
		Unsafe.SkipInit(out pa);
		Unsafe.SkipInit(out pb);

		DrawBoxSP(mDebugRenderer, mat_a, inA, Color.White);

		AABox widened_a = inA;
		widened_a.ExpandBy(Vec3.Replicate(inConvexRadiusA));

		AABox widened_b = inB;
		widened_b.ExpandBy(Vec3.Replicate(inConvexRadiusB));

		DrawBoxSP(mDebugRenderer, mat_a, inA, Color.White);
		if (inConvexRadiusA > 0.0f)
			DrawWireBoxSP(mDebugRenderer, mat_a, widened_a, Color.White);

		scoped AddConvexRadius<TransformedConvexObject<AABox>> a_inc = new AddConvexRadius<TransformedConvexObject<AABox>>(a, inConvexRadiusA);
		scoped AddConvexRadius<TransformedConvexObject<AABox>> b_inc = new AddConvexRadius<TransformedConvexObject<AABox>>(b, inConvexRadiusB);

		if (pen_depth.GetPenetrationDepth(ref a, ref a_inc, inConvexRadiusA, ref b, ref b_inc, inConvexRadiusB, 1.0e-4f, FLT_EPSILON, ref v, out pa, out pb))
		{
			DrawBoxSP(mDebugRenderer, mat_b, inB, Color.Red);
			if (inConvexRadiusB > 0.0f)
				DrawWireBoxSP(mDebugRenderer, mat_b, widened_b, Color.Red);
			DrawMarkerSP(mDebugRenderer, pa, Color.Yellow, 2.0f);
			DrawMarkerSP(mDebugRenderer, pb, Color.Cyan, 2.0f);
		}
		else
		{
			DrawBoxSP(mDebugRenderer, mat_b, inB, Color.Green);
			if (inConvexRadiusB > 0.0f)
				DrawWireBoxSP(mDebugRenderer, mat_b, widened_b, Color.Green);
		}
		DrawArrowSP(mDebugRenderer, inTranslationB + new Vec3(0, 2, 0), inTranslationB + v + new Vec3(0, 2, 0), Color.Orange, 0.05f);
	}

	[SkipLocalsInit]
	private void TestSphereVsBox(Vec3Arg inTranslationA, float inRadiusA, Vec3Arg inTranslationB, Vec3Arg inRotationB, float inConvexRadiusB, in AABox inB)
	{
		Sphere s = new Sphere(inTranslationA, inRadiusA);
		Mat44 mat_b = Mat44.Translation(inTranslationB) * Mat44.RotationX(inRotationB.GetX()) * Mat44.RotationY(inRotationB.GetY()) * Mat44.RotationZ(inRotationB.GetZ());
		scoped TransformedConvexObject<AABox> b = new TransformedConvexObject<AABox>(mat_b, inB);

		AABox widened_b = inB;
		widened_b.ExpandBy(Vec3.Replicate(inConvexRadiusB));

		EPAPenetrationDepth pen_depth = new EPAPenetrationDepth();
		Vec3 v = Vec3.AxisX(), pa, pb;
		Unsafe.SkipInit(out pa);
		Unsafe.SkipInit(out pb);

		DrawSphereSP(mDebugRenderer, inTranslationA, inRadiusA, Color.White);

		scoped AddConvexRadius<TransformedConvexObject<AABox>> b_inc = new AddConvexRadius<TransformedConvexObject<AABox>>(b, inConvexRadiusB);

		if (pen_depth.GetPenetrationDepth(ref s, ref s, 0.0f, ref b, ref b_inc, inConvexRadiusB, 1.0e-4f, FLT_EPSILON, ref v, out pa, out pb))
		{
			DrawBoxSP(mDebugRenderer, mat_b, inB, Color.Red);
			if (inConvexRadiusB > 0.0f)
				DrawWireBoxSP(mDebugRenderer, mat_b, widened_b, Color.Red);
			DrawMarkerSP(mDebugRenderer, pa, Color.Yellow, 2.0f);
			DrawMarkerSP(mDebugRenderer, pb, Color.Cyan, 2.0f);
		}
		else
		{
			DrawBoxSP(mDebugRenderer, mat_b, inB, Color.Green);
			if (inConvexRadiusB > 0.0f)
				DrawWireBoxSP(mDebugRenderer, mat_b, widened_b, Color.Green);
		}
		DrawArrowSP(mDebugRenderer, inTranslationB + new Vec3(0, 2, 0), inTranslationB + v + new Vec3(0, 2, 0), Color.Orange, 0.05f);
	}

	[SkipLocalsInit]
	private void TestSphereVsSphere(Vec3Arg inTranslationA, float inRadiusA, Vec3Arg inTranslationB, float inRadiusB, bool inTreatSphereAsPointWithConvexRadius)
	{
		Sphere s1 = new Sphere(inTranslationA, inRadiusA);
		Sphere s2 = new Sphere(inTranslationB, inRadiusB);

		if (inTreatSphereAsPointWithConvexRadius)
			DrawWireSphereSP(mDebugRenderer, s1.GetCenter(), s1.Radius, Color.White);
		else
			DrawSphereSP(mDebugRenderer, s1.GetCenter(), s1.Radius, Color.White);

		bool intersects;
		EPAPenetrationDepth pen_depth = new EPAPenetrationDepth();
		Vec3 v = Vec3.AxisX(), pa, pb;
		Unsafe.SkipInit(out pa);
		Unsafe.SkipInit(out pb);
		if (inTreatSphereAsPointWithConvexRadius)
		{
			PointConvexSupport point_a = new PointConvexSupport { Point = inTranslationA };
			PointConvexSupport point_b = new PointConvexSupport { Point = inTranslationB };
			intersects = pen_depth.GetPenetrationDepth(ref point_a, ref s1, inRadiusA, ref point_b, ref s2, inRadiusB, 1.0e-4f, FLT_EPSILON, ref v, out pa, out pb);
		}
		else
			intersects = pen_depth.GetPenetrationDepth(ref s1, ref s1, 0.0f, ref s2, ref s2, 0.0f, 1.0e-4f, FLT_EPSILON, ref v, out pa, out pb);

		if (intersects)
		{
			if (inTreatSphereAsPointWithConvexRadius)
				DrawWireSphereSP(mDebugRenderer, s2.GetCenter(), s2.Radius, Color.Red);
			else
				DrawSphereSP(mDebugRenderer, s2.GetCenter(), s2.Radius, Color.Red);
			DrawMarkerSP(mDebugRenderer, pa, Color.Yellow, 2.0f);
			DrawMarkerSP(mDebugRenderer, pb, Color.Cyan, 2.0f);
		}
		else
		{
			if (inTreatSphereAsPointWithConvexRadius)
				DrawWireSphereSP(mDebugRenderer, s2.GetCenter(), s2.Radius, Color.Green);
			else
				DrawSphereSP(mDebugRenderer, s2.GetCenter(), s2.Radius, Color.Green);
		}
		DrawArrowSP(mDebugRenderer, inTranslationB + new Vec3(0, 2, 0), inTranslationB + v + new Vec3(0, 2, 0), Color.Orange, 0.05f);
	}

	private bool mKeyboardMode = false;
	private float mDistance = 3.0f;
}
