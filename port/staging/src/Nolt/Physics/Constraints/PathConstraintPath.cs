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
	public abstract float GetClosestPoint(Vec3Arg inPosition, float inFractionHint);

	/// <summary>
	/// Given the fraction along the path, get the point, tangent and normal.
	/// @param inFraction Fraction along the path [0, GetPathMaxFraction()].
	/// @param outPathPosition Returns the closest position to inSearchPosition on the path.
	/// @param outPathTangent Returns the tangent to the path at outPathPosition (the vector that follows the direction of the path)
	/// @param outPathNormal Return the normal to the path at outPathPosition (a vector that's perpendicular to outPathTangent)
	/// @param outPathBinormal Returns the binormal to the path at outPathPosition (a vector so that normal cross tangent = binormal)
	/// </summary>
	public abstract void GetPointOnPath(float inFraction, out Vec3 outPathPosition, out Vec3 outPathTangent, out Vec3 outPathNormal, out Vec3 outPathBinormal);

	/// <summary>
	/// If the path is looping or not. If a path is looping, the first and last point are automatically connected to each other. They should not be the same points.
	/// </summary>
	public void SetIsLooping(bool inIsLooping) { mIsLooping = inIsLooping; }
	public bool IsLooping() { return mIsLooping; }

#if JPH_DEBUG_RENDERER
	// Helper function to transform the results of GetPointOnPath to world space
	private static void sTransformPathPoint(RMat44Arg inTransform, Vec3Arg inPosition, out RVec3 outPosition, ref Vec3 ioNormal, ref Vec3 ioBinormal)
	{
		outPosition = inTransform * inPosition;
		ioNormal = inTransform.Multiply3x3(ioNormal);
		ioBinormal = inTransform.Multiply3x3(ioBinormal);
	}

	// Helper function to draw a path segment
	private static void sDrawPathSegment(DebugRenderer inRenderer, RVec3Arg inPrevPosition, RVec3Arg inPosition, Vec3Arg inNormal, Vec3Arg inBinormal)
	{
		inRenderer.DrawLine(inPrevPosition, inPosition, Color.sWhite);
		inRenderer.DrawArrow(inPosition, inPosition + 0.1f * inNormal, Color.sRed, 0.02f);
		inRenderer.DrawArrow(inPosition, inPosition + 0.1f * inBinormal, Color.sGreen, 0.02f);
	}

	/// <summary>
	/// Draw the path relative to inBaseTransform. Used for debug purposes.
	/// </summary>
	public void DrawPath(DebugRenderer inRenderer, RMat44Arg inBaseTransform)
	{
		// Calculate first point
		Vec3 lfirst_pos, first_tangent, first_normal, first_binormal;
		GetPointOnPath(0.0f, out lfirst_pos, out first_tangent, out first_normal, out first_binormal);
		RVec3 first_pos;
		sTransformPathPoint(inBaseTransform, lfirst_pos, out first_pos, ref first_normal, ref first_binormal);

		float t_max = GetPathMaxFraction();

		// Draw the segments
		RVec3 prev_pos = first_pos;
		for (float t = 0.1f; t < t_max; t += 0.1f)
		{
			Vec3 lpos, tangent, normal, binormal;
			GetPointOnPath(t, out lpos, out tangent, out normal, out binormal);
			RVec3 pos;
			sTransformPathPoint(inBaseTransform, lpos, out pos, ref normal, ref binormal);
			sDrawPathSegment(inRenderer, prev_pos, pos, normal, binormal);
			prev_pos = pos;
		}

		// Draw last point
		// PORT-TODO(other): C# does not allow the locals lpos, tangent, normal, binormal and pos to be declared in this block when the same names are declared in the loop body above (CS0136); rename or scope them when the gate reports it
		Vec3 lpos, tangent, normal, binormal;
		GetPointOnPath(t_max, out lpos, out tangent, out normal, out binormal);
		RVec3 pos;
		sTransformPathPoint(inBaseTransform, lpos, out pos, ref normal, ref binormal);
		sDrawPathSegment(inRenderer, prev_pos, pos, normal, binormal);
	}
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// Saves the contents of the path in binary form to inStream.
	/// </summary>
	public virtual void SaveBinaryState(StreamOut inStream)
	{
		inStream.Write(PortRTTI.GetHash(GetType()));
		inStream.Write(mIsLooping);
	}

	/// <summary>
	/// Creates a Shape of the correct type and restores its contents from the binary stream inStream.
	/// </summary>
	public static Result<PathConstraintPath> sRestoreFromBinaryState(StreamIn inStream)
	{
		// PORT-TODO(other): &PathConstraintPath::RestoreBinaryState is a member pointer to an instance method passed to StreamUtils::RestoreObject; its C# delegate form is not given in the brief and a static method cannot name the instance method
		return StreamUtils.RestoreObject<PathConstraintPath>(inStream, RestoreBinaryState);
	}

	/// <summary>
	/// Don't allow (copy) constructing this base class, but allow derived classes to (copy) construct themselves
	/// </summary>

	/// <summary>
	/// This function should not be called directly, it is used by sRestoreFromBinaryState.
	/// </summary>
	protected virtual void RestoreBinaryState(StreamIn inStream)
	{
		// Type hash read by sRestoreFromBinaryState
		inStream.Read(mIsLooping);
	}

	/// <summary>
	/// If the path is looping or not. If a path is looping, the first and last point are automatically connected to each other. They should not be the same points.
	/// </summary>
	private bool mIsLooping = false;
}
