// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class ShapeCreator
{
	/// <summary>
	/// Create a mesh shape in the shape of a torus
	/// @param inTorusRadius Radius of the torus ring
	/// @param inTubeRadius Radius of the torus tube
	/// @param inTorusSegments Number of segments around the torus
	/// @param inTubeSegments Number of segments around the tube of the torus
	/// @return The mesh shape
	/// </summary>
	[SkipLocalsInit]
	public static ShapeRefC CreateTorusMesh(float inTorusRadius, float inTubeRadius, uint inTorusSegments = 16, uint inTubeSegments = 16)
	{
		uint cNumVertices = inTorusSegments * inTubeSegments;

		// Create torus
		MeshShapeSettings mesh = new MeshShapeSettings();
		mesh.TriangleVertices.EnsureCapacity((int)cNumVertices);
		mesh.IndexedTriangles.EnsureCapacity((int)(cNumVertices * 2));
		for (uint torus_segment = 0; torus_segment < inTorusSegments; ++torus_segment)
		{
			Mat44 rotation = Mat44.Rotation(Vec3.AxisY(), (float)((float)torus_segment * 2.0f * JPH_PI / inTorusSegments));
			for (uint tube_segment = 0; tube_segment < inTubeSegments; ++tube_segment)
			{
				// Create vertices
				float tube_angle = (float)((float)tube_segment * 2.0f * JPH_PI / inTubeSegments);
				Vec3 pos = rotation * new Vec3(inTorusRadius + inTubeRadius * Sin(tube_angle), inTubeRadius * Cos(tube_angle), 0);
				Float3 v;
				Unsafe.SkipInit(out v);
				pos.StoreFloat3(out v);
				mesh.TriangleVertices.Add(v);

				// Create indices
				uint start_idx = torus_segment * inTubeSegments + tube_segment;
				mesh.IndexedTriangles.Add(new IndexedTriangle(start_idx, (start_idx + 1) % cNumVertices, (start_idx + inTubeSegments) % cNumVertices));
				mesh.IndexedTriangles.Add(new IndexedTriangle((start_idx + 1) % cNumVertices, (start_idx + inTubeSegments + 1) % cNumVertices, (start_idx + inTubeSegments) % cNumVertices));
			}
		}
		return mesh.Create().Get();
	}
}
