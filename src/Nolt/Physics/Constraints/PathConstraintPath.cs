// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// The path for a path constraint. It allows attaching two bodies to each other while giving the second body the freedom to move along a path relative to the first.
/// </summary>
public abstract class PathConstraintPath : SerializableObject
{
	/// <summary>
	/// Virtual destructor to ensure that derived types get their destructors called
	/// </summary>

	/// <summary>
	/// Gets the max fraction along the path. I.e. sort of the length of the path.
	/// </summary>
	public abstract float GetPathMaxFraction();

	/// <summary>
	/// Get the globally closest point on the curve (Could be slow!)
	/// </summary>
	/// <param name="position">Position to find closest point for</param>
	/// <param name="fractionHint">Last known fraction along the path (can be used to speed up the search)</param>
	/// <returns>Fraction of closest point along the path</returns>
	public abstract float GetClosestPoint(Vec3 position, float fractionHint);

	/// <summary>
	/// Given the fraction along the path, get the point, tangent and normal.
	/// </summary>
	/// <param name="fraction">Fraction along the path [0, GetPathMaxFraction()].</param>
	/// <param name="pathPosition">Returns the closest position to inSearchPosition on the path.</param>
	/// <param name="pathTangent">Returns the tangent to the path at pathPosition (the vector that follows the direction of the path)</param>
	/// <param name="pathNormal">Return the normal to the path at pathPosition (a vector that's perpendicular to outPathTangent)</param>
	/// <param name="pathBinormal">Returns the binormal to the path at pathPosition (a vector so that normal cross tangent = binormal)</param>
	public abstract void GetPointOnPath(float fraction, out Vec3 pathPosition, out Vec3 pathTangent, out Vec3 pathNormal, out Vec3 pathBinormal);

	/// <summary>
	/// If the path is looping or not. If a path is looping, the first and last point are automatically connected to each other. They should not be the same points.
	/// </summary>
	public bool IsLooping { get => _isLooping; set => _isLooping = value; }

#if JPH_DEBUG_RENDERER
	// Helper function to transform the results of GetPointOnPath to world space
	private static void TransformPathPoint(RMat44Arg transform, Vec3 inPosition, out RVec3 outPosition, ref Vec3 normal, ref Vec3 binormal)
	{
		outPosition = transform * inPosition;
		normal = transform.Multiply3x3(normal);
		binormal = transform.Multiply3x3(binormal);
	}

	// Helper function to draw a path segment
	private static void DrawPathSegment(DebugRenderer renderer, RVec3Arg prevPosition, RVec3Arg position, Vec3 normal, Vec3 binormal)
	{
		renderer.DrawLine(prevPosition, position, Color.White);
		renderer.DrawArrow(position, position + 0.1f * normal, Color.Red, 0.02f);
		renderer.DrawArrow(position, position + 0.1f * binormal, Color.Green, 0.02f);
	}

	/// <summary>
	/// Draw the path relative to baseTransform. Used for debug purposes.
	/// </summary>
	public void DrawPath(DebugRenderer renderer, RMat44Arg baseTransform)
	{
		// Calculate first point
		Vec3 lfirstPos, firstTangent, firstNormal, firstBinormal;
		GetPointOnPath(0.0f, out lfirstPos, out firstTangent, out firstNormal, out firstBinormal);
		RVec3 firstPos;
		TransformPathPoint(baseTransform, lfirstPos, out firstPos, ref firstNormal, ref firstBinormal);

		float tMax = GetPathMaxFraction();

		// Draw the segments
		RVec3 prevPos = firstPos;
		for (float t = 0.1f; t < tMax; t += 0.1f)
		{
			Vec3 lpos, tangent, normal, binormal;
			GetPointOnPath(t, out lpos, out tangent, out normal, out binormal);
			RVec3 pos;
			TransformPathPoint(baseTransform, lpos, out pos, ref normal, ref binormal);
			DrawPathSegment(renderer, prevPos, pos, normal, binormal);
			prevPos = pos;
		}

		// Draw last point
		{
			Vec3 lpos, tangent, normal, binormal;
			GetPointOnPath(tMax, out lpos, out tangent, out normal, out binormal);
			RVec3 pos;
			TransformPathPoint(baseTransform, lpos, out pos, ref normal, ref binormal);
			DrawPathSegment(renderer, prevPos, pos, normal, binormal);
		}
	}
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// Saves the contents of the path in binary form to stream.
	/// </summary>
	public virtual void SaveBinaryState(StreamOut stream)
	{
		stream.Write(PortRTTI.GetHash(GetType()));
		stream.Write(_isLooping);
	}

	/// <summary>
	/// Creates a Shape of the correct type and restores its contents from the binary stream stream.
	/// </summary>
	public static Result<PathConstraintPath> RestoreFromBinaryState(StreamIn stream) => StreamUtils.RestoreObject<PathConstraintPath>(stream, (PathConstraintPath inObject, StreamIn restoreStream) => inObject.RestoreBinaryState(restoreStream));

	/// <summary>
	/// Don't allow (copy) constructing this base class, but allow derived classes to (copy) construct themselves
	/// </summary>

	/// <summary>
	/// This function should not be called directly, it is used by RestoreFromBinaryState.
	/// </summary>
	protected virtual void RestoreBinaryState(StreamIn stream) =>
		// Type hash read by RestoreFromBinaryState
		stream.Read(ref _isLooping);

	/// <summary>
	/// If the path is looping or not. If a path is looping, the first and last point are automatically connected to each other. They should not be the same points.
	/// </summary>
	private bool _isLooping = false;
}
