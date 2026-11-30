// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// The path for a path constraint. It allows attaching two bodies to each other while giving the second body the freedom to move along a path relative to the first.
/// </summary>
public abstract class PathConstraintPath : SerializableObject
{
	// using PathResult = Result<Ref<PathConstraintPath>>;

	/// <summary>
	/// Virtual destructor to ensure that derived types get their destructors called
	/// </summary>

	/// <summary>
	/// Gets the max fraction along the path. I.e. sort of the length of the path.
	/// </summary>
	public abstract float GetPathMaxFraction();

	/// <summary>
	/// Get the globally closest point on the curve (Could be slow!)
	/// @param inPosition Position to find closest point for
	/// @param inFractionHint Last known fraction along the path (can be used to speed up the search)
	/// @return Fraction of closest point along the path
	/// </summary>
	public abstract float GetClosestPoint(Vec3Arg position, float fractionHint);

	/// <summary>
	/// Given the fraction along the path, get the point, tangent and normal.
	/// @param inFraction Fraction along the path [0, GetPathMaxFraction()].
	/// @param outPathPosition Returns the closest position to inSearchPosition on the path.
	/// @param outPathTangent Returns the tangent to the path at outPathPosition (the vector that follows the direction of the path)
	/// @param outPathNormal Return the normal to the path at outPathPosition (a vector that's perpendicular to outPathTangent)
	/// @param outPathBinormal Returns the binormal to the path at outPathPosition (a vector so that normal cross tangent = binormal)
	/// </summary>
	public abstract void GetPointOnPath(float fraction, out Vec3 pathPosition, out Vec3 pathTangent, out Vec3 pathNormal, out Vec3 pathBinormal);

	/// <summary>
	/// If the path is looping or not. If a path is looping, the first and last point are automatically connected to each other. They should not be the same points.
	/// </summary>
	public void SetIsLooping(bool isLooping) => mIsLooping = isLooping;
	public bool IsLooping() => mIsLooping;

#if JPH_DEBUG_RENDERER
	// Helper function to transform the results of GetPointOnPath to world space
	private static void sTransformPathPoint(RMat44Arg transform, Vec3Arg inPosition, out RVec3 outPosition, ref Vec3 normal, ref Vec3 binormal)
	{
		outPosition = transform * inPosition;
		normal = transform.Multiply3x3(normal);
		binormal = transform.Multiply3x3(binormal);
	}

	// Helper function to draw a path segment
	private static void sDrawPathSegment(DebugRenderer renderer, RVec3Arg prevPosition, RVec3Arg position, Vec3Arg normal, Vec3Arg binormal)
	{
		renderer.DrawLine(prevPosition, position, Color.sWhite);
		renderer.DrawArrow(position, position + 0.1f * normal, Color.sRed, 0.02f);
		renderer.DrawArrow(position, position + 0.1f * binormal, Color.sGreen, 0.02f);
	}

	/// <summary>
	/// Draw the path relative to inBaseTransform. Used for debug purposes.
	/// </summary>
	public void DrawPath(DebugRenderer renderer, RMat44Arg baseTransform)
	{
		// Calculate first point
		Vec3 lfirst_pos, first_tangent, first_normal, first_binormal;
		GetPointOnPath(0.0f, out lfirst_pos, out first_tangent, out first_normal, out first_binormal);
		RVec3 first_pos;
		sTransformPathPoint(baseTransform, lfirst_pos, out first_pos, ref first_normal, ref first_binormal);

		float t_max = GetPathMaxFraction();

		// Draw the segments
		RVec3 prev_pos = first_pos;
		for (float t = 0.1f; t < t_max; t += 0.1f)
		{
			Vec3 lpos, tangent, normal, binormal;
			GetPointOnPath(t, out lpos, out tangent, out normal, out binormal);
			RVec3 pos;
			sTransformPathPoint(baseTransform, lpos, out pos, ref normal, ref binormal);
			sDrawPathSegment(renderer, prev_pos, pos, normal, binormal);
			prev_pos = pos;
		}

		// Draw last point
		{
			Vec3 lpos, tangent, normal, binormal;
			GetPointOnPath(t_max, out lpos, out tangent, out normal, out binormal);
			RVec3 pos;
			sTransformPathPoint(baseTransform, lpos, out pos, ref normal, ref binormal);
			sDrawPathSegment(renderer, prev_pos, pos, normal, binormal);
		}
	}
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// Saves the contents of the path in binary form to inStream.
	/// </summary>
	public virtual void SaveBinaryState(StreamOut stream)
	{
		stream.Write(PortRTTI.GetHash(GetType()));
		stream.Write(mIsLooping);
	}

	/// <summary>
	/// Creates a Shape of the correct type and restores its contents from the binary stream inStream.
	/// </summary>
	public static Result<PathConstraintPath> sRestoreFromBinaryState(StreamIn stream) => StreamUtils.RestoreObject<PathConstraintPath>(stream, (PathConstraintPath inObject, StreamIn restoreStream) => inObject.RestoreBinaryState(restoreStream));

	/// <summary>
	/// Don't allow (copy) constructing this base class, but allow derived classes to (copy) construct themselves
	/// </summary>

	/// <summary>
	/// This function should not be called directly, it is used by sRestoreFromBinaryState.
	/// </summary>
	protected virtual void RestoreBinaryState(StreamIn stream) =>
		// Type hash read by sRestoreFromBinaryState
		stream.Read(ref mIsLooping);

	/// <summary>
	/// If the path is looping or not. If a path is looping, the first and last point are automatically connected to each other. They should not be the same points.
	/// </summary>
	private bool mIsLooping = false;
}
