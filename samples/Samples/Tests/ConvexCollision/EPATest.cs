// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

// Does a single box vs sphere test without convex radius for visually debugging the EPA algorithm
public class EPATest : Test
{
	// Update the test, called before the physics update
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		AABox box = new AABox(new Vec3(1, 1, -2), new Vec3(2, 2, 2));
		Sphere sphere = new Sphere(new Vec3(4, 4, 0), Sqrt(8.0f) + 0.01f);
		Mat44 matrix = Mat44.RotationTranslation(Quat.Rotation(new Vec3(1, 1, 1).Normalized(), 0.25f * JPH_PI), new Vec3(1, 2, 3));
		bool intersecting = CollideBoxSphere(matrix, box, sphere);
		JPH.Assert(intersecting);
		_ = intersecting; // For when asserts are off
	}

	private bool CollideBoxSphere(Mat44Arg inMatrix, in AABox inBox, in Sphere inSphere)
	{
		// Draw the box and shere
		DrawBoxSP(mDebugRenderer, inMatrix, inBox, Color.Grey);
		DrawSphereSP(mDebugRenderer, inMatrix * inSphere.GetCenter(), inSphere.Radius, Color.Grey);

		// Transform the box and sphere according to inMatrix
		TransformedConvexObject<AABox> transformed_box = new TransformedConvexObject<AABox>(inMatrix, inBox);
		TransformedConvexObject<Sphere> transformed_sphere = new TransformedConvexObject<Sphere>(inMatrix, inSphere);

		// Run the EPA algorithm
		EPAPenetrationDepth epa = new EPAPenetrationDepth();
		Vec3 v1 = Vec3.AxisX();
		bool intersect1 = epa.GetPenetrationDepth(ref transformed_box, ref transformed_box, 0.0f, ref transformed_sphere, ref transformed_sphere, 0.0f, 1.0e-2f, FLT_EPSILON, ref v1, out Vec3 pa1, out Vec3 pb1);

		// Draw iterative solution
		if (intersect1)
		{
			DrawMarkerSP(mDebugRenderer, pa1, Color.Red, 1.0f);
			DrawMarkerSP(mDebugRenderer, pb1, Color.Green, 1.0f);
			DrawArrowSP(mDebugRenderer, pb1 + new Vec3(0, 1, 0), pb1 + new Vec3(0, 1, 0) + v1, Color.Yellow, 0.1f);
		}

		// Calculate analytical solution
		Vec3 pa2 = inBox.GetClosestPoint(inSphere.GetCenter());
		Vec3 v2 = inSphere.GetCenter() - pa2;
		bool intersect2 = v2.LengthSq() <= Square(inSphere.Radius);

		JPH.Assert(intersect1 == intersect2);
		if (intersect1 && intersect2)
		{
			Vec3 pb2 = inSphere.GetCenter() - inSphere.Radius * v2.NormalizedOr(Vec3.Zero());

			// Transform analytical solution
			v2 = inMatrix.Multiply3x3(v2);
			pa2 = inMatrix * pa2;
			pb2 = inMatrix * pb2;

			// Draw analytical solution
			DrawMarkerSP(mDebugRenderer, pa2, Color.Orange, 1.0f);
			DrawMarkerSP(mDebugRenderer, pb2, Color.Yellow, 1.0f);

			// Check angle between v1 and v2
			float dot = v1.Dot(v2);
			float len = v1.Length() * v2.Length();
			float angle = RadiansToDegrees(ACos(dot / len));
			JPH.Assert(angle < 0.1f);
			Trace(string.Create(CultureInfo.InvariantCulture, $"Angle = {FormatG((double)angle, 9)}"));

			// Check delta between contact on A
			Vec3 dpa = pa2 - pa1;
			JPH.Assert(dpa.IsNearZero(Square(8.0e-4f)));
			Trace(string.Create(CultureInfo.InvariantCulture, $"Delta A = {FormatG((double)dpa.Length(), 9)}"));

			// Check delta between contact on B
			Vec3 dpb = pb2 - pb1;
			JPH.Assert(dpb.IsNearZero(Square(8.0e-4f)));
			Trace(string.Create(CultureInfo.InvariantCulture, $"Delta B = {FormatG((double)dpb.Length(), 9)}"));
		}

		return intersect1;
	}
}
