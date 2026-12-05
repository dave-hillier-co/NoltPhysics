// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

// Tests a lot of random rays against convex shapes
public class RandomRayTest : Test
{
	// Update the test, called before the physics update
	[SkipLocalsInit]
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		{
			RVec3 render_offset = new RVec3(0, 0, 0);
			Sphere sphere = new Sphere(new Vec3(0.1f, 0.2f, 0.3f), 1.1f);
			mDebugRenderer.DrawSphere(render_offset + sphere.GetCenter(), sphere.GetRadius(), Color.sYellow);
			// PORT-TODO(template): compare lambda passed as a function pointer, see TestRay
			TestRay<Sphere, Sphere>("Sphere", render_offset, ref sphere, sphere, (in Sphere inSphere, Vec3Arg inRayOrigin, Vec3Arg inRayDirection) => {
				return RaySphere(inRayOrigin, inRayDirection, inSphere.GetCenter(), inSphere.GetRadius());
			});
		}

		{
			RVec3 render_offset = new RVec3(5, 0, 0);
			SphereShape sphere_shape = new SphereShape(1.1f);
		#if JPH_DEBUG_RENDERER
			sphere_shape.Draw(mDebugRenderer, RMat44.sTranslation(render_offset), Vec3.sOne(), Color.sYellow, false, false);
		#endif // JPH_DEBUG_RENDERER
			ConvexShape.SupportBuffer buffer;
			Unsafe.SkipInit(out buffer);
			ConvexShape.Support support = sphere_shape.GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, buffer, Vec3.sOne());
			// PORT-TODO(template): compare lambda passed as a function pointer, see TestRay
			TestRay<ConvexShape.Support, SphereShape>("Sphere Shape", render_offset, ref support, sphere_shape, (SphereShape inSphere, Vec3Arg inRayOrigin, Vec3Arg inRayDirection) => {
				return RaySphere(inRayOrigin, inRayDirection, Vec3.sZero(), inSphere.GetRadius());
			});
		}

		{
			RVec3 render_offset = new RVec3(10, 0, 0);
			AABox box = new AABox(new Vec3(-0.9f, -1.0f, -1.1f), new Vec3(0.8f, 0.9f, 1.0f));
			mDebugRenderer.DrawBox(box.Transformed(Mat44.sTranslation((Vec3)render_offset)), Color.sYellow);
			// PORT-TODO(template): compare lambda passed as a function pointer, see TestRay
			TestRay<AABox, AABox>("Box", render_offset, ref box, box, (in AABox inBox, Vec3Arg inRayOrigin, Vec3Arg inRayDirection) => {
				float fraction = RayAABox(inRayOrigin, new RayInvDirection(inRayDirection), inBox.mMin, inBox.mMax);
				return (fraction < 0.0f ? 0.0f : fraction);
			});
		}

		{
			RVec3 render_offset = new RVec3(15, 0, 0);
			BoxShape box_shape = new BoxShape(new Vec3(0.9f, 1.0f, 1.1f), 0.0f);
		#if JPH_DEBUG_RENDERER
			box_shape.Draw(mDebugRenderer, RMat44.sTranslation(render_offset), Vec3.sOne(), Color.sYellow, false, false);
		#endif // JPH_DEBUG_RENDERER
			ConvexShape.SupportBuffer buffer;
			Unsafe.SkipInit(out buffer);
			ConvexShape.Support support = box_shape.GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, buffer, Vec3.sOne());
			// PORT-TODO(template): compare lambda passed as a function pointer, see TestRay
			TestRay<ConvexShape.Support, BoxShape>("Box Shape", render_offset, ref support, box_shape, (BoxShape inBox, Vec3Arg inRayOrigin, Vec3Arg inRayDirection) => {
				float fraction = RayAABox(inRayOrigin, new RayInvDirection(inRayDirection), -inBox.GetHalfExtent(), inBox.GetHalfExtent());
				return (fraction < 0.0f ? 0.0f : fraction);
			});
		}

		{
			RVec3 render_offset = new RVec3(20, 0, 0);
			CapsuleShape capsule_shape = new CapsuleShape(1.1f, 0.6f);
		#if JPH_DEBUG_RENDERER
			capsule_shape.Draw(mDebugRenderer, RMat44.sTranslation(render_offset), Vec3.sOne(), Color.sYellow, false, false);
		#endif // JPH_DEBUG_RENDERER
			ConvexShape.SupportBuffer buffer;
			Unsafe.SkipInit(out buffer);
			ConvexShape.Support support = capsule_shape.GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, buffer, Vec3.sOne());
			// PORT-TODO(template): compare lambda passed as a function pointer, see TestRay
			TestRay<ConvexShape.Support, CapsuleShape>("Capsule Shape", render_offset, ref support, capsule_shape, (CapsuleShape inCapsule, Vec3Arg inRayOrigin, Vec3Arg inRayDirection) => {
				return RayCapsule(inRayOrigin, inRayDirection, inCapsule.GetHalfHeightOfCylinder(), inCapsule.GetRadius());
			});
		}

		{
			RVec3 render_offset = new RVec3(25, 0, 0);
			CylinderShape cylinder_shape = new CylinderShape(1.5f, 0.6f, 0.0f);
		#if JPH_DEBUG_RENDERER
			cylinder_shape.Draw(mDebugRenderer, RMat44.sTranslation(render_offset), Vec3.sOne(), Color.sYellow, false, false);
		#endif // JPH_DEBUG_RENDERER
			ConvexShape.SupportBuffer buffer;
			Unsafe.SkipInit(out buffer);
			ConvexShape.Support support = cylinder_shape.GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, buffer, Vec3.sOne());
			// PORT-TODO(template): compare lambda passed as a function pointer, see TestRay
			TestRay<ConvexShape.Support, CylinderShape>("Cylinder Shape", render_offset, ref support, cylinder_shape, (CylinderShape inCylinder, Vec3Arg inRayOrigin, Vec3Arg inRayDirection) => {
				return RayCylinder(inRayOrigin, inRayDirection, inCylinder.GetHalfHeight(), inCylinder.GetRadius());
			});
		}

		{
			RVec3 render_offset = new RVec3(30, 0, 0);
			TriangleConvexSupport triangle = new TriangleConvexSupport(new Vec3(0.1f, 0.9f, 0.3f), new Vec3(-0.9f, -0.5f, 0.2f), new Vec3(0.7f, -0.3f, -0.1f));
			mDebugRenderer.DrawTriangle(render_offset + triangle.mV1, render_offset + triangle.mV2, render_offset + triangle.mV3, Color.sYellow);
			// PORT-TODO(template): compare lambda passed as a function pointer, see TestRay
			TestRay<TriangleConvexSupport, TriangleConvexSupport>("Triangle", render_offset, ref triangle, triangle, (in TriangleConvexSupport inTriangle, Vec3Arg inRayOrigin, Vec3Arg inRayDirection) => {
				return RayTriangle(inRayOrigin, inRayDirection, inTriangle.mV1, inTriangle.mV2, inTriangle.mV3);
			});
		}
	}

	//-----------------------------------------------------------------------------
	// Tests the CastRay function
	//-----------------------------------------------------------------------------
	// PORT-TODO(template): Context has no contract in the brief and inCompareFunc is a callback over it; lambdas do not convert to delegate*, so the callback form is open
	[SkipLocalsInit]
	private void TestRay<A, Context>(string inTestName, RVec3Arg inRenderOffset, ref A inA, in Context inContext, delegate*<in Context, Vec3Arg, Vec3Arg, float> inCompareFunc) where A : ISupport, allows ref struct
	{
		var random = new Mt19937(12345);
		var random_scale = new UniformRealDistribution<float>(-2.0f, 2.0f);

	#if DEBUG
		const int count = 1000;
	#else
		const int count = 10000;
	#endif

		int mismatches = 0;
		int nonzero_hits = 0;
		int zero_hits = 0;
		float total_error = 0;
		int total_error_count = 0;
		float min_error = FLT_MAX;
		float max_error = 0;

		GJKClosestPoint gjk;
		Unsafe.SkipInit(out gjk);

		Trace($"Starting: {inTestName}");

		for (int i = 0; i < count; ++i)
		{
			Vec3 from = new Vec3(random_scale.Invoke(random), random_scale.Invoke(random), random_scale.Invoke(random));
			Vec3 to = new Vec3(random_scale.Invoke(random), random_scale.Invoke(random), random_scale.Invoke(random));
			Vec3 direction = to - from;

			// Use GJK to cast a ray
			float fraction1 = 1.0f + FLT_EPSILON;
			if (!gjk.CastRay(from, direction, 1.0e-4f, ref inA, ref fraction1))
				fraction1 = FLT_MAX;

			// Use the comparison function
			float fraction2 = inCompareFunc(inContext, from, direction);

			// The comparison functions work with infinite rays, so a fraction > 1 means a miss
			if (fraction2 > 1.0f)
				fraction2 = FLT_MAX;

			float error = MathF.Abs(fraction1 - fraction2);
			if (error > 0.005f)
			{
				Trace(string.Create(CultureInfo.InvariantCulture, $"Mismatch iteration: {i} ({(double)fraction1:F6} vs {(double)fraction2:F6}, diff: {(double)MathF.Abs(fraction2 - fraction1):F6})"));
				++mismatches;

				Color c;
				if (fraction2 == FLT_MAX)
				{
					c = Color.sRed;
					mDebugRenderer.DrawMarker(inRenderOffset + from + fraction1 * direction, Color.sRed, 0.1f);
				}
				else if (fraction1 == FLT_MAX)
				{
					c = Color.sBlue;
					mDebugRenderer.DrawMarker(inRenderOffset + from + fraction2 * direction, Color.sBlue, 0.1f);
				}
				else
				{
					total_error += MathF.Abs(fraction2 - fraction1);
					total_error_count++;
					c = Color.sGreen;
					mDebugRenderer.DrawMarker(inRenderOffset + from + fraction1 * direction, Color.sCyan, 0.1f);
					mDebugRenderer.DrawMarker(inRenderOffset + from + fraction2 * direction, Color.sGreen, 0.1f);
				}
				mDebugRenderer.DrawArrow(inRenderOffset + from, inRenderOffset + to, c, 0.1f);
			}
			else if (fraction1 != FLT_MAX)
			{
				mDebugRenderer.DrawMarker(inRenderOffset + from + fraction1 * direction, Color.sYellow, 0.02f);
			}

			if (fraction1 != FLT_MAX && fraction2 != FLT_MAX)
			{
				total_error += error;
				total_error_count++;
				min_error = (error < min_error ? error : min_error);
				max_error = (max_error < error ? error : max_error);
			}

			if (fraction2 == 0.0f)
				++zero_hits;
			else if (fraction2 > 0 && fraction2 <= 1.0f)
				++nonzero_hits;
		}

		Trace($"Report for: {inTestName}");
		Trace(string.Create(CultureInfo.InvariantCulture, $"Mismatches: {mismatches} ({100.0 * mismatches / count:F1}%)"));
		Trace(string.Create(CultureInfo.InvariantCulture, $"Hits (fraction = 0): {zero_hits} ({100.0 * zero_hits / count:F1}%)"));
		Trace(string.Create(CultureInfo.InvariantCulture, $"Hits (fraction > 0 and fraction <= 1): {nonzero_hits} ({100.0 * nonzero_hits / count:F1}%)"));
		Trace(string.Create(CultureInfo.InvariantCulture, $"Fraction error: Avg {(total_error_count > 0 ? (double)(total_error / total_error_count) : 0.0):F6}, Min {(double)min_error:F6}, Max {(double)max_error:F6}"));
	}
}
