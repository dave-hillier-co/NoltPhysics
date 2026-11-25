// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class PlaneTests
{
	[Fact]
	public void TestPlaneSignedDistance()
	{
		Plane p = Plane.sFromPointAndNormal(new Vec3(0, 2, 0), new Vec3(0, 1, 0));
		CHECK(p.SignedDistance(new Vec3(5, 7, 0)) == 5.0f);
		CHECK(p.SignedDistance(new Vec3(5, -3, 0)) == -5.0f);
	}

	[Fact]
	public void TestPlaneGetTransformed()
	{
		Mat44 transform = Mat44.sRotationTranslation(Quat.sRotation(new Vec3(1.0f, 2.0f, 3.0f).Normalized(), 0.1f * JPH_PI), new Vec3(5.0f, -7.0f, 9.0f));

		Vec3 point = new Vec3(11.0f, 13.0f, 15.0f);
		Vec3 normal = new Vec3(-3.0f, 5.0f, -7.0f).Normalized();

		Plane p1 = Plane.sFromPointAndNormal(point, normal).GetTransformed(transform);
		Plane p2 = Plane.sFromPointAndNormal(transform * point, transform.Multiply3x3(normal));

		CHECK_APPROX_EQUAL(p1.GetNormal(), p2.GetNormal());
		CHECK_APPROX_EQUAL(p1.GetConstant(), p2.GetConstant(), 2.0e-6f);
	}

	[Fact]
	public void TestPlaneIntersectPlanes()
	{
		Plane p1 = Plane.sFromPointAndNormal(new Vec3(0, 2, 0), new Vec3(0, 1, 0));
		Plane p2 = Plane.sFromPointAndNormal(new Vec3(3, 0, 0), new Vec3(1, 0, 0));
		Plane p3 = Plane.sFromPointAndNormal(new Vec3(0, 0, 4), new Vec3(0, 0, 1));

		{
			Vec3 point;
			bool found = Plane.sIntersectPlanes(p1, p2, p3, out point);
			CHECK(found);
			CHECK(point == new Vec3(3, 2, 4));
		}

		{
			Plane p4 = Plane.sFromPointAndNormal(new Vec3(0, 3, 0), new Vec3(0, 1, 0));
			Vec3 point;
			bool found = Plane.sIntersectPlanes(p1, p2, p4, out point);
			CHECK_FALSE(found);
		}
	}
}
