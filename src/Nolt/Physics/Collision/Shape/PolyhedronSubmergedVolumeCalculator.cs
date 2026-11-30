// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// This class calculates the intersection between a fluid surface and a polyhedron and returns the submerged volume and its center of buoyancy
/// Construct this class and then one by one add all faces of the polyhedron using the AddFace function. After all faces have been added the result
/// can be gotten through GetResult.
/// </summary>
public struct PolyhedronSubmergedVolumeCalculator
{
	public PolyhedronSubmergedVolumeCalculator()
	{
	}

	// Calculate submerged volume * 6 and center of mass * 4 for a tetrahedron with 4 vertices submerged
	// inV1 .. inV4 are submerged
	private static void sTetrahedronVolume4(Vec3Arg v1, Vec3Arg v2, Vec3Arg v3, Vec3Arg v4, out float volumeTimes6, out Vec3 centerTimes4)
	{
		// Calculate center of mass and mass of this tetrahedron,
		// see: https://en.wikipedia.org/wiki/Tetrahedron#Volume
		volumeTimes6 = (((v1 - v4).Dot((v2 - v4).Cross(v3 - v4)) < 0.0f) ? 0.0f : (v1 - v4).Dot((v2 - v4).Cross(v3 - v4))); // All contributions should be positive because we use a reference point that is on the surface of the hull
		centerTimes4 = v1 + v2 + v3 + v4;
	}

	// Get the intersection point with a plane.
	// inV1 is inD1 distance away from the plane, inV2 is inD2 distance away from the plane
	private static Vec3 sGetPlaneIntersection(Vec3Arg v1, float d1, Vec3Arg v2, float d2)
	{
		JPH.Assert(Sign(d1) != Sign(d2), "Assuming both points are on opposite ends of the plane");
		float delta = d1 - d2;
		if (MathF.Abs(delta) < 1.0e-6f)
			return v1; // Parallel to plane, just pick a point
		else
			return v1 + d1 * (v2 - v1) / delta;
	}

	// Calculate submerged volume * 6 and center of mass * 4 for a tetrahedron with 1 vertex submerged
	// inV1 is submerged, inV2 .. inV4 are not
	// inD1 .. inD4 are the distances from the points to the plane
	private
#if !JPH_DEBUG_RENDERER
		static
#endif
		void sTetrahedronVolume1(Vec3Arg v1, float d1, Vec3Arg inV2, float d2, Vec3Arg inV3, float d3, Vec3Arg inV4, float d4, out float volumeTimes6, out Vec3 centerTimes4)
	{
		// A tetrahedron with 1 point submerged is cut along 3 edges forming a new tetrahedron
		Vec3 v2 = sGetPlaneIntersection(v1, d1, inV2, d2);
		Vec3 v3 = sGetPlaneIntersection(v1, d1, inV3, d3);
		Vec3 v4 = sGetPlaneIntersection(v1, d1, inV4, d4);

#if JPH_DEBUG_RENDERER
		// Draw intersection between tetrahedron and surface
		if (Shape.sDrawSubmergedVolumes)
		{
			RVec3 v2w = mBaseOffset + v2;
			RVec3 v3w = mBaseOffset + v3;
			RVec3 v4w = mBaseOffset + v4;

			DebugRenderer.sInstance.DrawTriangle(v4w, v3w, v2w, Color.sGreen);
			DebugRenderer.sInstance.DrawWireTriangle(v4w, v3w, v2w, Color.sWhite);
		}
#endif // JPH_DEBUG_RENDERER

		sTetrahedronVolume4(v1, v2, v3, v4, out volumeTimes6, out centerTimes4);
	}

	// Calculate submerged volume * 6 and center of mass * 4 for a tetrahedron with 2 vertices submerged
	// inV1, inV2 are submerged, inV3, inV4 are not
	// inD1 .. inD4 are the distances from the points to the plane
	private
#if !JPH_DEBUG_RENDERER
		static
#endif
		void sTetrahedronVolume2(Vec3Arg v1, float d1, Vec3Arg v2, float d2, Vec3Arg v3, float d3, Vec3Arg v4, float d4, out float volumeTimes6, out Vec3 centerTimes4)
	{
		// A tetrahedron with 2 points submerged is cut along 4 edges forming a quad
		Vec3 c = sGetPlaneIntersection(v1, d1, v3, d3);
		Vec3 d = sGetPlaneIntersection(v1, d1, v4, d4);
		Vec3 e = sGetPlaneIntersection(v2, d2, v4, d4);
		Vec3 f = sGetPlaneIntersection(v2, d2, v3, d3);

#if JPH_DEBUG_RENDERER
		// Draw intersection between tetrahedron and surface
		if (Shape.sDrawSubmergedVolumes)
		{
			RVec3 cw = mBaseOffset + c;
			RVec3 dw = mBaseOffset + d;
			RVec3 ew = mBaseOffset + e;
			RVec3 fw = mBaseOffset + f;

			DebugRenderer.sInstance.DrawTriangle(cw, ew, dw, Color.sGreen);
			DebugRenderer.sInstance.DrawTriangle(cw, fw, ew, Color.sGreen);
			DebugRenderer.sInstance.DrawWireTriangle(cw, ew, dw, Color.sWhite);
			DebugRenderer.sInstance.DrawWireTriangle(cw, fw, ew, Color.sWhite);
		}
#endif // JPH_DEBUG_RENDERER

		// We pick point c as reference (which is on the cut off surface)
		// This leaves us with three tetrahedrons to sum up (any faces that are in the same plane as c will have zero volume)
		Vec3 center1, center2, center3;
		float volume1, volume2, volume3;
		sTetrahedronVolume4(e, f, v2, c, out volume1, out center1);
		sTetrahedronVolume4(e, v1, d, c, out volume2, out center2);
		sTetrahedronVolume4(e, v2, v1, c, out volume3, out center3);

		// Tally up the totals
		volumeTimes6 = volume1 + volume2 + volume3;
		centerTimes4 = volumeTimes6 > 0.0f? (volume1 * center1 + volume2 * center2 + volume3 * center3) / volumeTimes6 : Vec3.sZero();
	}

	// Calculate submerged volume * 6 and center of mass * 4 for a tetrahedron with 3 vertices submerged
	// inV1, inV2, inV3 are submerged, inV4 is not
	// inD1 .. inD4 are the distances from the points to the plane
	private
#if !JPH_DEBUG_RENDERER
		static
#endif
		void sTetrahedronVolume3(Vec3Arg inV1, float d1, Vec3Arg inV2, float d2, Vec3Arg inV3, float d3, Vec3Arg v4, float d4, out float volumeTimes6, out Vec3 centerTimes4)
	{
		// A tetrahedron with 1 point above the surface is cut along 3 edges forming a new tetrahedron
		Vec3 v1 = sGetPlaneIntersection(inV1, d1, v4, d4);
		Vec3 v2 = sGetPlaneIntersection(inV2, d2, v4, d4);
		Vec3 v3 = sGetPlaneIntersection(inV3, d3, v4, d4);

#if JPH_DEBUG_RENDERER
		// Draw intersection between tetrahedron and surface
		if (Shape.sDrawSubmergedVolumes)
		{
			RVec3 v1w = mBaseOffset + v1;
			RVec3 v2w = mBaseOffset + v2;
			RVec3 v3w = mBaseOffset + v3;

			DebugRenderer.sInstance.DrawTriangle(v3w, v2w, v1w, Color.sGreen);
			DebugRenderer.sInstance.DrawWireTriangle(v3w, v2w, v1w, Color.sWhite);
		}
#endif // JPH_DEBUG_RENDERER

		Vec3 dry_center, total_center;
		float dry_volume, total_volume;

		// We first calculate the part that is above the surface
		sTetrahedronVolume4(v1, v2, v3, v4, out dry_volume, out dry_center);

		// Calculate the total volume
		sTetrahedronVolume4(inV1, inV2, inV3, v4, out total_volume, out total_center);

		// From this we can calculate the center and volume of the submerged part
		volumeTimes6 = ((total_volume - dry_volume) < 0.0f ? 0.0f : (total_volume - dry_volume));
		centerTimes4 = volumeTimes6 > 0.0f? (total_center * total_volume - dry_center * dry_volume) / volumeTimes6 : Vec3.sZero();
	}

	/// <summary>
	/// A helper class that contains cached information about a polyhedron vertex
	/// </summary>
	public struct Point
	{
		/// <summary>
		/// World space position of vertex
		/// </summary>
		public Vec3 mPosition;

		/// <summary>
		/// Signed distance to the surface (&gt; 0 is above, &lt; 0 is below)
		/// </summary>
		public float mDistanceToSurface;

		/// <summary>
		/// If the point is above the surface (mDistanceToSurface &gt; 0)
		/// </summary>
		public bool mAboveSurface;
	}

	/// <summary>
	/// Constructor
	/// @param inTransform Transform to transform all incoming points with
	/// @param inPoints Array of points that are part of the polyhedron
	/// @param inPointStride Amount of bytes between each point (should usually be sizeof(Vec3))
	/// @param inNumPoints The amount of points
	/// @param inSurface The plane that forms the fluid surface (normal should point up)
	/// @param ioBuffer A temporary buffer of Point's that should have inNumPoints entries and should stay alive while this class is alive
#if JPH_DEBUG_RENDERER
	/// @param inBaseOffset The offset to transform inTransform to world space (in double precision mode this can be used to shift the whole operation closer to the origin). Only used for debug drawing.
#endif // JPH_DEBUG_RENDERER
	/// </summary>
	public PolyhedronSubmergedVolumeCalculator(in Mat44 transform, ReadOnlySpan<Vec3> points, int pointStride, in Plane surface, Point[] buffer
#if JPH_DEBUG_RENDERER // Not using JPH_IF_DEBUG_RENDERER for Doxygen
		, RVec3 baseOffset
#endif // JPH_DEBUG_RENDERER
		)
	{
		// Member initialisers from the source
		mPoints = buffer;
#if JPH_DEBUG_RENDERER
		mBaseOffset = baseOffset;
#endif

		// Convert the points to world space and determine the distance to the surface
		float reference_dist = FLT_MAX;
		int ioBufferIdx = 0;
		for (int p = 0; p < points.Length; ++p)
		{
			// Calculate values
			Vec3 transformed_point = transform * MemoryMarshal.Read<Vec3>(MemoryMarshal.AsBytes(points).Slice(p * pointStride));
			float dist = surface.SignedDistance(transformed_point);
			bool above = dist >= 0.0f;

			// Keep track if all are above or below
			mAllAbove &= above;
			mAllBelow &= !above;

			// Calculate lowest point, we use this to create tetrahedrons out of all faces
			if (reference_dist > dist)
			{
				mReferencePointIdx = p;
				reference_dist = dist;
			}

			// Store values
			buffer[ioBufferIdx].mPosition = transformed_point;
			buffer[ioBufferIdx].mDistanceToSurface = dist;
			buffer[ioBufferIdx].mAboveSurface = above;
			++ioBufferIdx;
		}
	}

	/// <summary>
	/// Check if all points are above the surface. Should be used as early out.
	/// </summary>
	public readonly bool AreAllAbove() => mAllAbove;

	/// <summary>
	/// Check if all points are below the surface. Should be used as early out.
	/// </summary>
	public readonly bool AreAllBelow() => mAllBelow;

	/// <summary>
	/// Get the lowest point of the polyhedron. Used to form the 4th vertex to make a tetrahedron out of a polyhedron face.
	/// </summary>
	public readonly int GetReferencePointIdx() => mReferencePointIdx;

	/// <summary>
	/// Add a polyhedron face. Supply the indices of the points that form the face (in counter clockwise order).
	/// </summary>
	public void AddFace(int idx1, int idx2, int idx3)
	{
		JPH.Assert(idx1 != mReferencePointIdx && idx2 != mReferencePointIdx && idx3 != mReferencePointIdx, "A face using the reference point will not contribute to the volume");

		// Find the points
		ref readonly Point @ref = ref mPoints[mReferencePointIdx];
		ref readonly Point p1 = ref mPoints[idx1];
		ref readonly Point p2 = ref mPoints[idx2];
		ref readonly Point p3 = ref mPoints[idx3];

		// Determine which vertices are submerged
		uint code = (uint)((p1.mAboveSurface? 0 : 0b001) | (p2.mAboveSurface? 0 : 0b010) | (p3.mAboveSurface? 0 : 0b100));

		float volume;
		Vec3 center;
		switch (code)
		{
		case 0b000:
			// One point submerged
			sTetrahedronVolume1(@ref.mPosition, @ref.mDistanceToSurface, p3.mPosition, p3.mDistanceToSurface, p2.mPosition, p2.mDistanceToSurface, p1.mPosition, p1.mDistanceToSurface, out volume, out center);
			break;

		case 0b001:
			// Two points submerged
			sTetrahedronVolume2(@ref.mPosition, @ref.mDistanceToSurface, p1.mPosition, p1.mDistanceToSurface, p3.mPosition, p3.mDistanceToSurface, p2.mPosition, p2.mDistanceToSurface, out volume, out center);
			break;

		case 0b010:
			// Two points submerged
			sTetrahedronVolume2(@ref.mPosition, @ref.mDistanceToSurface, p2.mPosition, p2.mDistanceToSurface, p1.mPosition, p1.mDistanceToSurface, p3.mPosition, p3.mDistanceToSurface, out volume, out center);
			break;

		case 0b100:
			// Two points submerged
			sTetrahedronVolume2(@ref.mPosition, @ref.mDistanceToSurface, p3.mPosition, p3.mDistanceToSurface, p2.mPosition, p2.mDistanceToSurface, p1.mPosition, p1.mDistanceToSurface, out volume, out center);
			break;

		case 0b011:
			// Three points submerged
			sTetrahedronVolume3(@ref.mPosition, @ref.mDistanceToSurface, p2.mPosition, p2.mDistanceToSurface, p1.mPosition, p1.mDistanceToSurface, p3.mPosition, p3.mDistanceToSurface, out volume, out center);
			break;

		case 0b101:
			// Three points submerged
			sTetrahedronVolume3(@ref.mPosition, @ref.mDistanceToSurface, p1.mPosition, p1.mDistanceToSurface, p3.mPosition, p3.mDistanceToSurface, p2.mPosition, p2.mDistanceToSurface, out volume, out center);
			break;

		case 0b110:
			// Three points submerged
			sTetrahedronVolume3(@ref.mPosition, @ref.mDistanceToSurface, p3.mPosition, p3.mDistanceToSurface, p2.mPosition, p2.mDistanceToSurface, p1.mPosition, p1.mDistanceToSurface, out volume, out center);
			break;

		case 0b111:
			// Four points submerged
			sTetrahedronVolume4(@ref.mPosition, p3.mPosition, p2.mPosition, p1.mPosition, out volume, out center);
			break;

		default:
			// Should not be possible
			JPH.Assert(false);
			volume = 0.0f;
			center = Vec3.sZero();
			break;
		}

		mSubmergedVolume += volume;
		mCenterOfBuoyancy += volume * center;
	}

	/// <summary>
	/// Call after all faces have been added. Returns the submerged volume and the center of buoyancy for the submerged volume.
	/// </summary>
	public readonly void GetResult(out float submergedVolume, out Vec3 centerOfBuoyancy)
	{
		centerOfBuoyancy = mSubmergedVolume > 0.0f? mCenterOfBuoyancy / (4.0f * mSubmergedVolume) : Vec3.sZero(); // Do this before dividing submerged volume by 6 to get correct weight factor
		submergedVolume = mSubmergedVolume / 6.0f;
	}

	// The precalculated points for this polyhedron
	private readonly Point[] mPoints;

	// If all points are above/below the surface
	private readonly bool mAllBelow = true;
	private readonly bool mAllAbove = true;

	// The lowest point
	private readonly int mReferencePointIdx = 0;

	// Aggregator for submerged volume and center of buoyancy
	private float mSubmergedVolume = 0.0f;
	private Vec3 mCenterOfBuoyancy = Vec3.sZero();

#if JPH_DEBUG_RENDERER
	// Base offset used for drawing
	private RVec3 mBaseOffset;
#endif
}
