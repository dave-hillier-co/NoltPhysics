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
	public void SetCameraPos(RVec3Arg inCameraPos)
	{
		mCameraPos = inCameraPos;
		mCameraPosSet = true;
	}

	/// <summary>
	/// Fallback implementation that uses DrawLine to draw a triangle (override this if you have a version that renders solid triangles)
	/// </summary>
	public override void DrawTriangle(RVec3Arg inV1, RVec3Arg inV2, RVec3Arg inV3, ColorArg inColor, ECastShadow inCastShadow)
	{
		DrawLine(inV1, inV2, inColor);
		DrawLine(inV2, inV3, inColor);
		DrawLine(inV3, inV1, inColor);
	}

	/// <summary>
	/// Implementation of DebugRenderer interface
	/// </summary>
	public override RefTargetVirtual CreateTriangleBatch(ReadOnlySpan<Triangle> inTriangles)
	{
		BatchImpl batch = new BatchImpl();
		if (inTriangles.IsEmpty)
			return batch;

		batch.mTriangles.Assign(inTriangles);
		return batch;
	}

	public override RefTargetVirtual CreateTriangleBatch(ReadOnlySpan<Vertex> inVertices, ReadOnlySpan<uint32> inIndices)
	{
		BatchImpl batch = new BatchImpl();
		if (inVertices.IsEmpty || inIndices.IsEmpty)
			return batch;

		// Convert indexed triangle list to triangle list
		batch.mTriangles.Resize(inIndices.Length / 3);
		for (size_t t = 0; t < (size_t)batch.mTriangles.Count; ++t)
		{
			ref Triangle triangle = ref CollectionsMarshal.AsSpan(batch.mTriangles)[(int)t];
			triangle.mV[0] = inVertices[(int)inIndices[(int)(t * 3 + 0)]];
			triangle.mV[1] = inVertices[(int)inIndices[(int)(t * 3 + 1)]];
			triangle.mV[2] = inVertices[(int)inIndices[(int)(t * 3 + 2)]];
		}

		return batch;
	}

	public override void DrawGeometry(RMat44Arg inModelMatrix, in AABox inWorldSpaceBounds, float inLODScaleSq, ColorArg inModelColor, Geometry inGeometry, ECullMode inCullMode, ECastShadow inCastShadow, EDrawMode inDrawMode)
	{
		// Figure out which LOD to use
		LOD lod = MemoryMarshal.GetReference(CollectionsMarshal.AsSpan(inGeometry.mLODs));
		if (mCameraPosSet)
			lod = inGeometry.GetLOD((Vec3)mCameraPos, inWorldSpaceBounds, inLODScaleSq);

		// Draw the batch
		BatchImpl batch = (BatchImpl)lod.mTriangleBatch;
		foreach (Triangle triangle in batch.mTriangles)
		{
			RVec3 v0 = inModelMatrix * new Vec3(triangle.mV[0].mPosition);
			RVec3 v1 = inModelMatrix * new Vec3(triangle.mV[1].mPosition);
			RVec3 v2 = inModelMatrix * new Vec3(triangle.mV[2].mPosition);
			Color color = inModelColor * triangle.mV[0].mColor;

			switch (inDrawMode)
			{
			case EDrawMode.Wireframe:
				DrawLine(v0, v1, color);
				DrawLine(v1, v2, color);
				DrawLine(v2, v0, color);
				break;

			case EDrawMode.Solid:
				DrawTriangle(v0, v1, v2, color, inCastShadow);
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
	private RVec3 mCameraPos;
	private bool mCameraPosSet = false;
}

#endif // JPH_DEBUG_RENDERER
