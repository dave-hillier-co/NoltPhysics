// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Test that interactively shows the algorithms from the ClosestPoints namespace
internal class ClosestPointTest : Test
{
	// Update the test, called before the physics update
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		Vec3 pos = inParams.mCameraState.mPos;

		{
			// Normal tetrahedron
			Vec3 a = new Vec3(2, 0, 0);
			Vec3 b = new Vec3(1, 0, 1);
			Vec3 c = new Vec3(2, 0, 1);
			Vec3 d = new Vec3(1, 1, 0);

			TestTetra(pos, a, b, c, d);
		}

		{
			// Inside out tetrahedron
			Vec3 a = new Vec3(2, -2, 0);
			Vec3 b = new Vec3(1, -2, 1);
			Vec3 c = new Vec3(2, -2, 1);
			Vec3 d = new Vec3(1, -3, 0);

			TestTetra(pos, a, b, c, d);
		}

		{
			// Degenerate tetrahedron
			Vec3 a = new Vec3(2, 3, 0);
			Vec3 b = a;
			Vec3 c = new Vec3(2, 3, 1);
			Vec3 d = new Vec3(1, 4, 0);

			TestTetra(pos, a, b, c, d);
		}

		{
			// Degenerate tetrahedron
			Vec3 a = new Vec3(2, 6, 0);
			Vec3 b = new Vec3(1, 6, 1);
			Vec3 c = a;
			Vec3 d = new Vec3(1, 7, 0);

			TestTetra(pos, a, b, c, d);
		}

		{
			// Degenerate tetrahedron
			Vec3 a = new Vec3(2, 9, 0);
			Vec3 b = new Vec3(1, 9, 1);
			Vec3 c = new Vec3(2, 9, 1);
			Vec3 d = a;

			TestTetra(pos, a, b, c, d);
		}

		{
			// Degenerate tetrahedron
			Vec3 a = new Vec3(2, 12, 0);
			Vec3 b = new Vec3(1, 12, 1);
			Vec3 c = b;
			Vec3 d = new Vec3(1, 13, 0);

			TestTetra(pos, a, b, c, d);
		}

		{
			// Degenerate tetrahedron
			Vec3 a = new Vec3(2, 15, 0);
			Vec3 b = new Vec3(1, 15, 1);
			Vec3 c = new Vec3(2, 15, 1);
			Vec3 d = b;

			TestTetra(pos, a, b, c, d);
		}

		{
			// Degenerate tetrahedron
			Vec3 a = new Vec3(2, 18, 0);
			Vec3 b = new Vec3(1, 18, 1);
			Vec3 c = new Vec3(2, 18, 1);
			Vec3 d = c;

			TestTetra(pos, a, b, c, d);
		}

		{
			// Normal tri
			Vec3 a = new Vec3(5, 0, 0);
			Vec3 b = new Vec3(4, 0, 1);
			Vec3 c = new Vec3(5, 0, 1);

			TestTri(pos, a, b, c);
		}

		{
			// Degenerate tri
			Vec3 a = new Vec3(5, 3, 0);
			Vec3 b = a;
			Vec3 c = new Vec3(5, 3, 1);

			TestTri(pos, a, b, c);
		}

		{
			// Degenerate tri
			Vec3 a = new Vec3(5, 6, 0);
			Vec3 b = new Vec3(4, 6, 1);
			Vec3 c = a;

			TestTri(pos, a, b, c);
		}

		{
			// Degenerate tri
			Vec3 a = new Vec3(5, 9, 0);
			Vec3 b = new Vec3(4, 9, 1);
			Vec3 c = b;

			TestTri(pos, a, b, c);
		}

		{
			// Normal line
			Vec3 a = new Vec3(10, 0, 0);
			Vec3 b = new Vec3(9, 0, 1);
			TestLine(pos, a, b);
		}

		{
			// Degenerate line
			Vec3 a = new Vec3(10, 3, 0);
			Vec3 b = a;
			TestLine(pos, a, b);
		}
	}

	private void TestLine(Vec3Arg inPosition, Vec3Arg inA, Vec3Arg inB)
	{
		Vec3 a = inA - inPosition;
		Vec3 b = inB - inPosition;

		uint32 set = default;
		Vec3 closest = ClosestPoint.GetClosestPointOnLine(a, b, set) + inPosition;

		DrawLineSP(mDebugRenderer, inA, inB, Color.sWhite);

		DrawMarkerSP(mDebugRenderer, closest, Color.sRed, 0.1f);

		if ((set & 0b0001) != 0)
			DrawMarkerSP(mDebugRenderer, inA, Color.sYellow, 0.5f);
		if ((set & 0b0010) != 0)
			DrawMarkerSP(mDebugRenderer, inB, Color.sYellow, 0.5f);

		Vec3 a2 = inA - closest;
		Vec3 b2 = inB - closest;

		float u = default, v = default;
		ClosestPoint.GetBaryCentricCoordinates(a2, b2, u, v);
		DrawWireSphereSP(mDebugRenderer, u * inA + v * inB, 0.05f, Color.sGreen);

		DrawText3DSP(mDebugRenderer, inA, "a");
		DrawText3DSP(mDebugRenderer, inB, "b");
	}

	private void TestTri(Vec3Arg inPosition, Vec3Arg inA, Vec3Arg inB, Vec3Arg inC)
	{
		Vec3 a = inA - inPosition;
		Vec3 b = inB - inPosition;
		Vec3 c = inC - inPosition;

		uint32 set = default;
		Vec3 closest = ClosestPoint.GetClosestPointOnTriangle(a, b, c, set) + inPosition;

		DrawLineSP(mDebugRenderer, inA, inB, Color.sWhite);
		DrawLineSP(mDebugRenderer, inA, inC, Color.sWhite);
		DrawLineSP(mDebugRenderer, inB, inC, Color.sWhite);

		DrawTriangleSP(mDebugRenderer, inA, inB, inC, Color.sGrey);

		DrawMarkerSP(mDebugRenderer, closest, Color.sRed, 0.1f);

		if ((set & 0b0001) != 0)
			DrawMarkerSP(mDebugRenderer, inA, Color.sYellow, 0.5f);
		if ((set & 0b0010) != 0)
			DrawMarkerSP(mDebugRenderer, inB, Color.sYellow, 0.5f);
		if ((set & 0b0100) != 0)
			DrawMarkerSP(mDebugRenderer, inC, Color.sYellow, 0.5f);

		Vec3 a2 = inA - closest;
		Vec3 b2 = inB - closest;
		Vec3 c2 = inC - closest;

		float u = default, v = default, w = default;
		ClosestPoint.GetBaryCentricCoordinates(a2, b2, c2, u, v, w);
		DrawWireSphereSP(mDebugRenderer, u * inA + v * inB + w * inC, 0.05f, Color.sGreen);

		DrawText3DSP(mDebugRenderer, inA, "a");
		DrawText3DSP(mDebugRenderer, inB, "b");
		DrawText3DSP(mDebugRenderer, inC, "c");
	}

	private void TestTetra(Vec3Arg inPosition, Vec3Arg inA, Vec3Arg inB, Vec3Arg inC, Vec3Arg inD)
	{
		Vec3 a = inA - inPosition;
		Vec3 b = inB - inPosition;
		Vec3 c = inC - inPosition;
		Vec3 d = inD - inPosition;

		uint32 set = default;
		Vec3 closest = ClosestPoint.GetClosestPointOnTetrahedron(a, b, c, d, set) + inPosition;

		DrawLineSP(mDebugRenderer, inA, inB, Color.sWhite);
		DrawLineSP(mDebugRenderer, inA, inC, Color.sWhite);
		DrawLineSP(mDebugRenderer, inA, inD, Color.sWhite);
		DrawLineSP(mDebugRenderer, inB, inC, Color.sWhite);
		DrawLineSP(mDebugRenderer, inB, inD, Color.sWhite);
		DrawLineSP(mDebugRenderer, inC, inD, Color.sWhite);

		DrawTriangleSP(mDebugRenderer, inA, inC, inB, Color.sGrey);
		DrawTriangleSP(mDebugRenderer, inA, inD, inC, Color.sGrey);
		DrawTriangleSP(mDebugRenderer, inA, inB, inD, Color.sGrey);
		DrawTriangleSP(mDebugRenderer, inB, inC, inD, Color.sGrey);

		DrawMarkerSP(mDebugRenderer, closest, Color.sRed, 0.1f);

		if ((set & 0b0001) != 0)
			DrawMarkerSP(mDebugRenderer, inA, Color.sYellow, 0.5f);
		if ((set & 0b0010) != 0)
			DrawMarkerSP(mDebugRenderer, inB, Color.sYellow, 0.5f);
		if ((set & 0b0100) != 0)
			DrawMarkerSP(mDebugRenderer, inC, Color.sYellow, 0.5f);
		if ((set & 0b1000) != 0)
			DrawMarkerSP(mDebugRenderer, inD, Color.sYellow, 0.5f);

		DrawText3DSP(mDebugRenderer, inA, "a");
		DrawText3DSP(mDebugRenderer, inB, "b");
		DrawText3DSP(mDebugRenderer, inC, "c");
		DrawText3DSP(mDebugRenderer, inD, "d");
	}
}
