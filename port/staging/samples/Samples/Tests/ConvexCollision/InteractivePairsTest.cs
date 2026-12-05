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
		Mat44 mat_a = Mat44.sTranslation(inTranslationA) * Mat44.sRotationX(inRotationA.GetX()) * Mat44.sRotationY(inRotationA.GetY()) * Mat44.sRotationZ(inRotationA.GetZ());
		TransformedConvexObject<AABox> a = new TransformedConvexObject<AABox>(mat_a, inA);

		Mat44 mat_b = Mat44.sTranslation(inTranslationB) * Mat44.sRotationX(inRotationB.GetX()) * Mat44.sRotationY(inRotationB.GetY()) * Mat44.sRotationZ(inRotationB.GetZ());
		TransformedConvexObject<AABox> b = new TransformedConvexObject<AABox>(mat_b, inB);

		EPAPenetrationDepth pen_depth = new EPAPenetrationDepth();
		Vec3 v = Vec3.sAxisX(), pa, pb;
		Unsafe.SkipInit(out pa);
		Unsafe.SkipInit(out pb);

		DrawBoxSP(mDebugRenderer, mat_a, inA, Color.sWhite);

		AABox widened_a = inA;
		widened_a.ExpandBy(Vec3.sReplicate(inConvexRadiusA));

		AABox widened_b = inB;
		widened_b.ExpandBy(Vec3.sReplicate(inConvexRadiusB));

		DrawBoxSP(mDebugRenderer, mat_a, inA, Color.sWhite);
		if (inConvexRadiusA > 0.0f)
			DrawWireBoxSP(mDebugRenderer, mat_a, widened_a, Color.sWhite);

		AddConvexRadius<TransformedConvexObject<AABox>> a_inc = new AddConvexRadius<TransformedConvexObject<AABox>>(a, inConvexRadiusA);
		AddConvexRadius<TransformedConvexObject<AABox>> b_inc = new AddConvexRadius<TransformedConvexObject<AABox>>(b, inConvexRadiusB);

		if (pen_depth.GetPenetrationDepth(a, a_inc, inConvexRadiusA, b, b_inc, inConvexRadiusB, 1.0e-4f, FLT_EPSILON, v, pa, pb))
		{
			DrawBoxSP(mDebugRenderer, mat_b, inB, Color.sRed);
			if (inConvexRadiusB > 0.0f)
				DrawWireBoxSP(mDebugRenderer, mat_b, widened_b, Color.sRed);
			DrawMarkerSP(mDebugRenderer, pa, Color.sYellow, 2.0f);
			DrawMarkerSP(mDebugRenderer, pb, Color.sCyan, 2.0f);
		}
		else
		{
			DrawBoxSP(mDebugRenderer, mat_b, inB, Color.sGreen);
			if (inConvexRadiusB > 0.0f)
				DrawWireBoxSP(mDebugRenderer, mat_b, widened_b, Color.sGreen);
		}
		DrawArrowSP(mDebugRenderer, inTranslationB + new Vec3(0, 2, 0), inTranslationB + v + new Vec3(0, 2, 0), Color.sOrange, 0.05f);
	}

	[SkipLocalsInit]
	private void TestSphereVsBox(Vec3Arg inTranslationA, float inRadiusA, Vec3Arg inTranslationB, Vec3Arg inRotationB, float inConvexRadiusB, in AABox inB)
	{
		Sphere s = new Sphere(inTranslationA, inRadiusA);
		Mat44 mat_b = Mat44.sTranslation(inTranslationB) * Mat44.sRotationX(inRotationB.GetX()) * Mat44.sRotationY(inRotationB.GetY()) * Mat44.sRotationZ(inRotationB.GetZ());
		TransformedConvexObject<AABox> b = new TransformedConvexObject<AABox>(mat_b, inB);

		AABox widened_b = inB;
		widened_b.ExpandBy(Vec3.sReplicate(inConvexRadiusB));

		EPAPenetrationDepth pen_depth = new EPAPenetrationDepth();
		Vec3 v = Vec3.sAxisX(), pa, pb;
		Unsafe.SkipInit(out pa);
		Unsafe.SkipInit(out pb);

		DrawSphereSP(mDebugRenderer, inTranslationA, inRadiusA, Color.sWhite);

		AddConvexRadius<TransformedConvexObject<AABox>> b_inc = new AddConvexRadius<TransformedConvexObject<AABox>>(b, inConvexRadiusB);

		if (pen_depth.GetPenetrationDepth(s, s, 0.0f, b, b_inc, inConvexRadiusB, 1.0e-4f, FLT_EPSILON, v, pa, pb))
		{
			DrawBoxSP(mDebugRenderer, mat_b, inB, Color.sRed);
			if (inConvexRadiusB > 0.0f)
				DrawWireBoxSP(mDebugRenderer, mat_b, widened_b, Color.sRed);
			DrawMarkerSP(mDebugRenderer, pa, Color.sYellow, 2.0f);
			DrawMarkerSP(mDebugRenderer, pb, Color.sCyan, 2.0f);
		}
		else
		{
			DrawBoxSP(mDebugRenderer, mat_b, inB, Color.sGreen);
			if (inConvexRadiusB > 0.0f)
				DrawWireBoxSP(mDebugRenderer, mat_b, widened_b, Color.sGreen);
		}
		DrawArrowSP(mDebugRenderer, inTranslationB + new Vec3(0, 2, 0), inTranslationB + v + new Vec3(0, 2, 0), Color.sOrange, 0.05f);
	}

	[SkipLocalsInit]
	private void TestSphereVsSphere(Vec3Arg inTranslationA, float inRadiusA, Vec3Arg inTranslationB, float inRadiusB, bool inTreatSphereAsPointWithConvexRadius)
	{
		Sphere s1 = new Sphere(inTranslationA, inRadiusA);
		Sphere s2 = new Sphere(inTranslationB, inRadiusB);

		if (inTreatSphereAsPointWithConvexRadius)
			DrawWireSphereSP(mDebugRenderer, s1.GetCenter(), s1.GetRadius(), Color.sWhite);
		else
			DrawSphereSP(mDebugRenderer, s1.GetCenter(), s1.GetRadius(), Color.sWhite);

		bool intersects;
		EPAPenetrationDepth pen_depth = new EPAPenetrationDepth();
		Vec3 v = Vec3.sAxisX(), pa, pb;
		Unsafe.SkipInit(out pa);
		Unsafe.SkipInit(out pb);
		if (inTreatSphereAsPointWithConvexRadius)
			// PORT-TODO(other): PointConvexSupport { x } is aggregate initialisation; its member name is not in the brief, so the constructor form is assumed
			intersects = pen_depth.GetPenetrationDepth(new PointConvexSupport(inTranslationA), s1, inRadiusA, new PointConvexSupport(inTranslationB), s2, inRadiusB, 1.0e-4f, FLT_EPSILON, v, pa, pb);
		else
			intersects = pen_depth.GetPenetrationDepth(s1, s1, 0.0f, s2, s2, 0.0f, 1.0e-4f, FLT_EPSILON, v, pa, pb);

		if (intersects)
		{
			if (inTreatSphereAsPointWithConvexRadius)
				DrawWireSphereSP(mDebugRenderer, s2.GetCenter(), s2.GetRadius(), Color.sRed);
			else
				DrawSphereSP(mDebugRenderer, s2.GetCenter(), s2.GetRadius(), Color.sRed);
			DrawMarkerSP(mDebugRenderer, pa, Color.sYellow, 2.0f);
			DrawMarkerSP(mDebugRenderer, pb, Color.sCyan, 2.0f);
		}
		else
		{
			if (inTreatSphereAsPointWithConvexRadius)
				DrawWireSphereSP(mDebugRenderer, s2.GetCenter(), s2.GetRadius(), Color.sGreen);
			else
				DrawSphereSP(mDebugRenderer, s2.GetCenter(), s2.GetRadius(), Color.sGreen);
		}
		DrawArrowSP(mDebugRenderer, inTranslationB + new Vec3(0, 2, 0), inTranslationB + v + new Vec3(0, 2, 0), Color.sOrange, 0.05f);
	}

	private bool mKeyboardMode = false;
	private float mDistance = 3.0f;
}
