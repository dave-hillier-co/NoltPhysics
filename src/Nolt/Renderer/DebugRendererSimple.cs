// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#if JPH_DEBUG_RENDERER

namespace Nolt;

/// <summary>
/// Inherit from this class to simplify implementing a debug renderer, start with this implementation:
///
///		class MyDebugRenderer : public JPH::DebugRendererSimple
///		{
///		public:
///			virtual void DrawLine(JPH::RVec3Arg inFrom, JPH::RVec3Arg inTo, JPH::ColorArg inColor) override
///			{
///				// Implement
///			}
///
///			virtual void DrawTriangle(JPH::RVec3Arg inV1, JPH::RVec3Arg inV2, JPH::RVec3Arg inV3, JPH::ColorArg inColor, ECastShadow inCastShadow) override
///			{
///				// Implement
///			}
///
///			virtual void DrawText3D(JPH::RVec3Arg inPosition, const string_view &amp;inString, JPH::ColorArg inColor, float inHeight) override
///			{
///				// Implement
///			}
///		};
///
/// Note that this class is meant to be a quick start for implementing a debug renderer, it is not the most efficient way to implement a debug renderer.
/// </summary>
public abstract class DebugRendererSimple : DebugRenderer
{
	/// <summary>
	/// Constructor
	/// </summary>
	public DebugRendererSimple()
	{
		Initialize();
	}

	/// <summary>
	/// Should be called every frame by the application to provide the camera position.
	/// This is used to determine the correct LOD for rendering.
	/// </summary>
	public void SetCameraPos(RVec3Arg cameraPos)
	{
		_cameraPos = cameraPos;
		_cameraPosSet = true;
	}

	/// <summary>
	/// Fallback implementation that uses DrawLine to draw a triangle (override this if you have a version that renders solid triangles)
	/// </summary>
	public override void DrawTriangle(RVec3Arg v1, RVec3Arg v2, RVec3Arg v3, ColorArg color, ECastShadow castShadow)
	{
		DrawLine(v1, v2, color);
		DrawLine(v2, v3, color);
		DrawLine(v3, v1, color);
	}

	/// <summary>
	/// Implementation of DebugRenderer interface
	/// </summary>
	public override RefTargetVirtual CreateTriangleBatch(ReadOnlySpan<Triangle> triangles)
	{
		BatchImpl batch = new BatchImpl();
		if (triangles.IsEmpty)
			return batch;

		batch.mTriangles.Assign(triangles);
		return batch;
	}

	public override RefTargetVirtual CreateTriangleBatch(ReadOnlySpan<Vertex> vertices, ReadOnlySpan<uint32> indices)
	{
		BatchImpl batch = new BatchImpl();
		if (vertices.IsEmpty || indices.IsEmpty)
			return batch;

		// Convert indexed triangle list to triangle list
		batch.mTriangles.Resize(indices.Length / 3);
		for (size_t t = 0; t < (size_t)batch.mTriangles.Count; ++t)
		{
			ref Triangle triangle = ref CollectionsMarshal.AsSpan(batch.mTriangles)[(int)t];
			triangle.mV[0] = vertices[(int)indices[(int)(t * 3 + 0)]];
			triangle.mV[1] = vertices[(int)indices[(int)(t * 3 + 1)]];
			triangle.mV[2] = vertices[(int)indices[(int)(t * 3 + 2)]];
		}

		return batch;
	}

	public override void DrawGeometry(RMat44Arg modelMatrix, in AABox worldSpaceBounds, float lodScaleSq, ColorArg modelColor, Geometry geometry, ECullMode cullMode, ECastShadow castShadow, EDrawMode drawMode)
	{
		// Figure out which LOD to use
		LOD lod = MemoryMarshal.GetReference(CollectionsMarshal.AsSpan(geometry.mLODs));
		if (_cameraPosSet)
			lod = geometry.GetLOD((Vec3)_cameraPos, worldSpaceBounds, lodScaleSq);

		// Draw the batch
		BatchImpl batch = (BatchImpl)lod.mTriangleBatch;
		foreach (Triangle triangle in batch.mTriangles)
		{
			RVec3 v0 = modelMatrix * new Vec3(triangle.mV[0].mPosition);
			RVec3 v1 = modelMatrix * new Vec3(triangle.mV[1].mPosition);
			RVec3 v2 = modelMatrix * new Vec3(triangle.mV[2].mPosition);
			Color color = modelColor * triangle.mV[0].mColor;

			switch (drawMode)
			{
			case EDrawMode.Wireframe:
				DrawLine(v0, v1, color);
				DrawLine(v1, v2, color);
				DrawLine(v2, v0, color);
				break;

			case EDrawMode.Solid:
				DrawTriangle(v0, v1, v2, color, castShadow);
				break;
			}
		}
	}

	/// <summary>
	/// Implementation specific batch object
	/// </summary>
	private class BatchImpl : RefTargetVirtual
	{
		public List<Triangle> mTriangles = new List<Triangle>();
	}

	/// <summary>
	/// Last provided camera position
	/// </summary>
	private RVec3 _cameraPos;
	private bool _cameraPosSet = false;
}

#endif // JPH_DEBUG_RENDERER
