// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

#if JPH_DEBUG_RENDERER

// class OrientedBox;

/// <summary>
/// Simple triangle renderer for debugging purposes.
///
/// Inherit from this class to provide your own implementation.
///
/// Implement the following virtual functions:
/// - DrawLine
/// - DrawTriangle
/// - DrawText3D
/// - CreateTriangleBatch
/// - DrawGeometry
///
/// Make sure you call Initialize() from the constructor of your implementation.
///
/// The CreateTriangleBatch is used to prepare a batch of triangles to be drawn by a single DrawGeometry call,
/// which means that Jolt can render a complex scene much more efficiently than when each triangle in that scene would have been drawn through DrawTriangle.
///
/// Note that an implementation that implements CreateTriangleBatch and DrawGeometry is provided by DebugRendererSimple which can be used to start quickly.
/// </summary>
public abstract class DebugRenderer : IDisposable
{
	/// <summary>
	/// Constructor
	/// </summary>
	public DebugRenderer()
	{
		// Store singleton
		JPH.Assert(sInstance == null);
		sInstance = this;
	}

	// PORT-TODO(destructor): destructor body resets the singleton; the owner must call Dispose explicitly
	public virtual void Dispose()
	{
		JPH.Assert(sInstance == this);
		sInstance = null;
	}

	/// <summary>
	/// Call once after frame is complete. Releases unused dynamically generated geometry assets.
	/// </summary>
	public void NextFrame()
	{
		mPrevSwingConeLimits.Clear();
		(mSwingConeLimits, mPrevSwingConeLimits) = (mPrevSwingConeLimits, mSwingConeLimits);

		mPrevSwingPyramidLimits.Clear();
		(mSwingPyramidLimits, mPrevSwingPyramidLimits) = (mPrevSwingPyramidLimits, mSwingPyramidLimits);

		mPrevPieLimits.Clear();
		(mPieLimits, mPrevPieLimits) = (mPrevPieLimits, mPieLimits);

		mPrevTaperedCylinders.Clear();
		(mTaperedCylinders, mPrevTaperedCylinders) = (mPrevTaperedCylinders, mTaperedCylinders);
	}

	/// <summary>
	/// Draw line
	/// </summary>
	public abstract void DrawLine(RVec3Arg inFrom, RVec3Arg inTo, ColorArg inColor);

	/// <summary>
	/// Draw wireframe box
	/// </summary>
	public void DrawWireBox(in AABox inBox, ColorArg inColor)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("DrawWireBox");
#endif

		// 8 vertices
		RVec3 v1 = new RVec3((Real)inBox.mMin.GetX(), (Real)inBox.mMin.GetY(), (Real)inBox.mMin.GetZ());
		RVec3 v2 = new RVec3((Real)inBox.mMin.GetX(), (Real)inBox.mMin.GetY(), (Real)inBox.mMax.GetZ());
		RVec3 v3 = new RVec3((Real)inBox.mMin.GetX(), (Real)inBox.mMax.GetY(), (Real)inBox.mMin.GetZ());
		RVec3 v4 = new RVec3((Real)inBox.mMin.GetX(), (Real)inBox.mMax.GetY(), (Real)inBox.mMax.GetZ());
		RVec3 v5 = new RVec3((Real)inBox.mMax.GetX(), (Real)inBox.mMin.GetY(), (Real)inBox.mMin.GetZ());
		RVec3 v6 = new RVec3((Real)inBox.mMax.GetX(), (Real)inBox.mMin.GetY(), (Real)inBox.mMax.GetZ());
		RVec3 v7 = new RVec3((Real)inBox.mMax.GetX(), (Real)inBox.mMax.GetY(), (Real)inBox.mMin.GetZ());
		RVec3 v8 = new RVec3((Real)inBox.mMax.GetX(), (Real)inBox.mMax.GetY(), (Real)inBox.mMax.GetZ());

		// 12 edges
		DrawLine(v1, v2, inColor);
		DrawLine(v1, v3, inColor);
		DrawLine(v1, v5, inColor);
		DrawLine(v2, v4, inColor);
		DrawLine(v2, v6, inColor);
		DrawLine(v3, v4, inColor);
		DrawLine(v3, v7, inColor);
		DrawLine(v4, v8, inColor);
		DrawLine(v5, v6, inColor);
		DrawLine(v5, v7, inColor);
		DrawLine(v6, v8, inColor);
		DrawLine(v7, v8, inColor);
	}

	public void DrawWireBox(in OrientedBox inBox, ColorArg inColor)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("DrawWireBox");
#endif

		// 8 vertices
		RVec3 v1 = inBox.mOrientation * new Vec3(-inBox.mHalfExtents.GetX(), -inBox.mHalfExtents.GetY(), -inBox.mHalfExtents.GetZ());
		RVec3 v2 = inBox.mOrientation * new Vec3(-inBox.mHalfExtents.GetX(), -inBox.mHalfExtents.GetY(), inBox.mHalfExtents.GetZ());
		RVec3 v3 = inBox.mOrientation * new Vec3(-inBox.mHalfExtents.GetX(), inBox.mHalfExtents.GetY(), -inBox.mHalfExtents.GetZ());
		RVec3 v4 = inBox.mOrientation * new Vec3(-inBox.mHalfExtents.GetX(), inBox.mHalfExtents.GetY(), inBox.mHalfExtents.GetZ());
		RVec3 v5 = inBox.mOrientation * new Vec3(inBox.mHalfExtents.GetX(), -inBox.mHalfExtents.GetY(), -inBox.mHalfExtents.GetZ());
		RVec3 v6 = inBox.mOrientation * new Vec3(inBox.mHalfExtents.GetX(), -inBox.mHalfExtents.GetY(), inBox.mHalfExtents.GetZ());
		RVec3 v7 = inBox.mOrientation * new Vec3(inBox.mHalfExtents.GetX(), inBox.mHalfExtents.GetY(), -inBox.mHalfExtents.GetZ());
		RVec3 v8 = inBox.mOrientation * new Vec3(inBox.mHalfExtents.GetX(), inBox.mHalfExtents.GetY(), inBox.mHalfExtents.GetZ());

		// 12 edges
		DrawLine(v1, v2, inColor);
		DrawLine(v1, v3, inColor);
		DrawLine(v1, v5, inColor);
		DrawLine(v2, v4, inColor);
		DrawLine(v2, v6, inColor);
		DrawLine(v3, v4, inColor);
		DrawLine(v3, v7, inColor);
		DrawLine(v4, v8, inColor);
		DrawLine(v5, v6, inColor);
		DrawLine(v5, v7, inColor);
		DrawLine(v6, v8, inColor);
		DrawLine(v7, v8, inColor);
	}

	public void DrawWireBox(RMat44Arg inMatrix, in AABox inBox, ColorArg inColor)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("DrawWireBox");
#endif

		// 8 vertices
		RVec3 v1 = inMatrix * new Vec3(inBox.mMin.GetX(), inBox.mMin.GetY(), inBox.mMin.GetZ());
		RVec3 v2 = inMatrix * new Vec3(inBox.mMin.GetX(), inBox.mMin.GetY(), inBox.mMax.GetZ());
		RVec3 v3 = inMatrix * new Vec3(inBox.mMin.GetX(), inBox.mMax.GetY(), inBox.mMin.GetZ());
		RVec3 v4 = inMatrix * new Vec3(inBox.mMin.GetX(), inBox.mMax.GetY(), inBox.mMax.GetZ());
		RVec3 v5 = inMatrix * new Vec3(inBox.mMax.GetX(), inBox.mMin.GetY(), inBox.mMin.GetZ());
		RVec3 v6 = inMatrix * new Vec3(inBox.mMax.GetX(), inBox.mMin.GetY(), inBox.mMax.GetZ());
		RVec3 v7 = inMatrix * new Vec3(inBox.mMax.GetX(), inBox.mMax.GetY(), inBox.mMin.GetZ());
		RVec3 v8 = inMatrix * new Vec3(inBox.mMax.GetX(), inBox.mMax.GetY(), inBox.mMax.GetZ());

		// 12 edges
		DrawLine(v1, v2, inColor);
		DrawLine(v1, v3, inColor);
		DrawLine(v1, v5, inColor);
		DrawLine(v2, v4, inColor);
		DrawLine(v2, v6, inColor);
		DrawLine(v3, v4, inColor);
		DrawLine(v3, v7, inColor);
		DrawLine(v4, v8, inColor);
		DrawLine(v5, v6, inColor);
		DrawLine(v5, v7, inColor);
		DrawLine(v6, v8, inColor);
		DrawLine(v7, v8, inColor);
	}

	/// <summary>
	/// Draw a marker on a position
	/// </summary>
	public void DrawMarker(RVec3Arg inPosition, ColorArg inColor, float inSize)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("DrawMarker");
#endif

		Vec3 dx = new Vec3(inSize, 0, 0);
		Vec3 dy = new Vec3(0, inSize, 0);
		Vec3 dz = new Vec3(0, 0, inSize);
		DrawLine(inPosition - dy, inPosition + dy, inColor);
		DrawLine(inPosition - dx, inPosition + dx, inColor);
		DrawLine(inPosition - dz, inPosition + dz, inColor);
	}

	/// <summary>
	/// Draw an arrow
	/// </summary>
	public void DrawArrow(RVec3Arg inFrom, RVec3Arg inTo, ColorArg inColor, float inSize)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("DrawArrow");
#endif

		// Draw base line
		DrawLine(inFrom, inTo, inColor);

		if (inSize > 0.0f)
		{
			// Draw arrow head
			Vec3 dir = (Vec3)(inTo - inFrom);
			float len = dir.Length();
			if (len != 0.0f)
				dir = dir * (inSize / len);
			else
				dir = new Vec3(inSize, 0, 0);
			Vec3 perp = inSize * dir.GetNormalizedPerpendicular();
			DrawLine(inTo - dir + perp, inTo, inColor);
			DrawLine(inTo - dir - perp, inTo, inColor);
		}
	}

	/// <summary>
	/// Draw coordinate system (3 arrows, x = red, y = green, z = blue)
	/// </summary>
	public void DrawCoordinateSystem(RMat44Arg inTransform, float inSize = 1.0f)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("DrawCoordinateSystem");
#endif

		DrawArrow(inTransform.GetTranslation(), inTransform * new Vec3(inSize, 0, 0), Color.sRed, 0.1f * inSize);
		DrawArrow(inTransform.GetTranslation(), inTransform * new Vec3(0, inSize, 0), Color.sGreen, 0.1f * inSize);
		DrawArrow(inTransform.GetTranslation(), inTransform * new Vec3(0, 0, inSize), Color.sBlue, 0.1f * inSize);
	}

	/// <summary>
	/// Draw a plane through inPoint with normal inNormal
	/// </summary>
	public void DrawPlane(RVec3Arg inPoint, Vec3Arg inNormal, ColorArg inColor, float inSize)
	{
		// Create orthogonal basis
		Vec3 perp1 = inNormal.Cross(Vec3.sAxisY()).NormalizedOr(Vec3.sAxisX());
		Vec3 perp2 = perp1.Cross(inNormal).Normalized();
		perp1 = inNormal.Cross(perp2);

		// Calculate corners
		RVec3 corner1 = inPoint + inSize * (perp1 + perp2);
		RVec3 corner2 = inPoint + inSize * (perp1 - perp2);
		RVec3 corner3 = inPoint + inSize * (-perp1 - perp2);
		RVec3 corner4 = inPoint + inSize * (-perp1 + perp2);

		// Draw cross
		DrawLine(corner1, corner3, inColor);
		DrawLine(corner2, corner4, inColor);

		// Draw square
		DrawLine(corner1, corner2, inColor);
		DrawLine(corner2, corner3, inColor);
		DrawLine(corner3, corner4, inColor);
		DrawLine(corner4, corner1, inColor);

		// Draw normal
		DrawArrow(inPoint, inPoint + inSize * inNormal, inColor, 0.1f * inSize);
	}

	/// <summary>
	/// Draw wireframe triangle
	/// </summary>
	public void DrawWireTriangle(RVec3Arg inV1, RVec3Arg inV2, RVec3Arg inV3, ColorArg inColor)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("DrawWireTriangle");
#endif

		DrawLine(inV1, inV2, inColor);
		DrawLine(inV2, inV3, inColor);
		DrawLine(inV3, inV1, inColor);
	}

	/// <summary>
	/// Draw a wireframe polygon
	/// </summary>
	public void DrawWirePolygon<VERTEX_ARRAY>(RMat44Arg inTransform, ref VERTEX_ARRAY inVertices, ColorArg inColor, float inArrowSize = 0.0f) where VERTEX_ARRAY : IList<Vec3>, allows ref struct
	{
		for (int i = 0; i < inVertices.Count; ++i)
			DrawArrow(inTransform * inVertices[i], inTransform * inVertices[(i + 1) % inVertices.Count], inColor, inArrowSize);
	}

	/// <summary>
	/// Draw wireframe sphere
	/// </summary>
	public void DrawWireSphere(RVec3Arg inCenter, float inRadius, ColorArg inColor, int inLevel = 3)
	{
		RMat44 matrix = RMat44.sTranslation(inCenter) * Mat44.sScale(inRadius);

		DrawWireUnitSphere(matrix, inColor, inLevel);
	}

	public void DrawWireUnitSphere(RMat44Arg inMatrix, ColorArg inColor, int inLevel = 3)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("DrawWireUnitSphere");
#endif

		DrawWireUnitSphereRecursive(inMatrix, inColor, Vec3.sAxisX(), Vec3.sAxisY(), Vec3.sAxisZ(), inLevel);
		DrawWireUnitSphereRecursive(inMatrix, inColor, -Vec3.sAxisX(), Vec3.sAxisY(), Vec3.sAxisZ(), inLevel);
		DrawWireUnitSphereRecursive(inMatrix, inColor, Vec3.sAxisX(), -Vec3.sAxisY(), Vec3.sAxisZ(), inLevel);
		DrawWireUnitSphereRecursive(inMatrix, inColor, -Vec3.sAxisX(), -Vec3.sAxisY(), Vec3.sAxisZ(), inLevel);
		DrawWireUnitSphereRecursive(inMatrix, inColor, Vec3.sAxisX(), Vec3.sAxisY(), -Vec3.sAxisZ(), inLevel);
		DrawWireUnitSphereRecursive(inMatrix, inColor, -Vec3.sAxisX(), Vec3.sAxisY(), -Vec3.sAxisZ(), inLevel);
		DrawWireUnitSphereRecursive(inMatrix, inColor, Vec3.sAxisX(), -Vec3.sAxisY(), -Vec3.sAxisZ(), inLevel);
		DrawWireUnitSphereRecursive(inMatrix, inColor, -Vec3.sAxisX(), -Vec3.sAxisY(), -Vec3.sAxisZ(), inLevel);
	}

	/// <summary>
	/// Enum that determines if a shadow should be cast or not
	/// </summary>
	public enum ECastShadow
	{
		/// <summary>
		/// This shape should cast a shadow
		/// </summary>
		On,
		/// <summary>
		/// This shape should not cast a shadow
		/// </summary>
		Off
	}

	/// <summary>
	/// Determines how triangles are drawn
	/// </summary>
	public enum EDrawMode
	{
		/// <summary>
		/// Draw as a solid shape
		/// </summary>
		Solid,
		/// <summary>
		/// Draw as wireframe
		/// </summary>
		Wireframe,
	}

	/// <summary>
	/// Draw a single back face culled triangle
	/// </summary>
	public abstract void DrawTriangle(RVec3Arg inV1, RVec3Arg inV2, RVec3Arg inV3, ColorArg inColor, ECastShadow inCastShadow = ECastShadow.Off);

	/// <summary>
	/// Draw a box
	/// </summary>
	public void DrawBox(in AABox inBox, ColorArg inColor, ECastShadow inCastShadow = ECastShadow.On, EDrawMode inDrawMode = EDrawMode.Solid)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("DrawBox");
#endif

		RMat44 m = RMat44.sScale(Vec3.sMax(inBox.GetExtent(), Vec3.sReplicate(1.0e-6f))); // Prevent div by zero when one of the edges has length 0
		m.SetTranslation((RVec3)inBox.GetCenter());
		DrawGeometry(m, inColor, mBox, ECullMode.CullBackFace, inCastShadow, inDrawMode);
	}

	public void DrawBox(RMat44Arg inMatrix, in AABox inBox, ColorArg inColor, ECastShadow inCastShadow = ECastShadow.On, EDrawMode inDrawMode = EDrawMode.Solid)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("DrawBox");
#endif

		Mat44 m = Mat44.sScale(Vec3.sMax(inBox.GetExtent(), Vec3.sReplicate(1.0e-6f))); // Prevent div by zero when one of the edges has length 0
		m.SetTranslation(inBox.GetCenter());
		DrawGeometry(inMatrix * m, inColor, mBox, ECullMode.CullBackFace, inCastShadow, inDrawMode);
	}

	/// <summary>
	/// Draw a sphere
	/// </summary>
	public void DrawSphere(RVec3Arg inCenter, float inRadius, ColorArg inColor, ECastShadow inCastShadow = ECastShadow.On, EDrawMode inDrawMode = EDrawMode.Solid)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("DrawSphere");
#endif

		RMat44 matrix = RMat44.sTranslation(inCenter) * Mat44.sScale(inRadius);

		DrawUnitSphere(matrix, inColor, inCastShadow, inDrawMode);
	}

	public void DrawUnitSphere(RMat44Arg inMatrix, ColorArg inColor, ECastShadow inCastShadow = ECastShadow.On, EDrawMode inDrawMode = EDrawMode.Solid)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("DrawUnitSphere");
#endif

		DrawGeometry(inMatrix, inColor, mSphere, ECullMode.CullBackFace, inCastShadow, inDrawMode);
	}

	/// <summary>
	/// Draw a capsule with one half sphere at (0, -inHalfHeightOfCylinder, 0) and the other half sphere at (0, inHalfHeightOfCylinder, 0) and radius inRadius.
	/// The capsule will be transformed by inMatrix.
	/// </summary>
	public void DrawCapsule(RMat44Arg inMatrix, float inHalfHeightOfCylinder, float inRadius, ColorArg inColor, ECastShadow inCastShadow = ECastShadow.On, EDrawMode inDrawMode = EDrawMode.Solid)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("DrawCapsule");
#endif

		Mat44 scale_matrix = Mat44.sScale(inRadius);

		// Calculate world space bounding box
		AABox local_bounds = new AABox(new Vec3(-inRadius, -inHalfHeightOfCylinder - inRadius, -inRadius), new Vec3(inRadius, inHalfHeightOfCylinder + inRadius, inRadius));
		AABox world_bounds = local_bounds.Transformed(inMatrix);

		float radius_sq = Square(inRadius);

		// Draw bottom half sphere
		RMat44 bottom_matrix = inMatrix * Mat44.sTranslation(new Vec3(0, -inHalfHeightOfCylinder, 0)) * scale_matrix;
		DrawGeometry(bottom_matrix, world_bounds, radius_sq, inColor, mCapsuleBottom, ECullMode.CullBackFace, inCastShadow, inDrawMode);

		// Draw top half sphere
		RMat44 top_matrix = inMatrix * Mat44.sTranslation(new Vec3(0, inHalfHeightOfCylinder, 0)) * scale_matrix;
		DrawGeometry(top_matrix, world_bounds, radius_sq, inColor, mCapsuleTop, ECullMode.CullBackFace, inCastShadow, inDrawMode);

		// Draw middle part
		DrawGeometry(inMatrix * Mat44.sScale(new Vec3(inRadius, inHalfHeightOfCylinder, inRadius)), world_bounds, radius_sq, inColor, mCapsuleMid, ECullMode.CullBackFace, inCastShadow, inDrawMode);
	}

	/// <summary>
	/// Draw a cylinder with top (0, inHalfHeight, 0) and bottom (0, -inHalfHeight, 0) and radius inRadius.
	/// The cylinder will be transformed by inMatrix
	/// </summary>
	public void DrawCylinder(RMat44Arg inMatrix, float inHalfHeight, float inRadius, ColorArg inColor, ECastShadow inCastShadow = ECastShadow.On, EDrawMode inDrawMode = EDrawMode.Solid)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("DrawCylinder");
#endif

		Mat44 local_transform = new Mat44(new Vec4(inRadius, 0, 0, 0), new Vec4(0, inHalfHeight, 0, 0), new Vec4(0, 0, inRadius, 0), new Vec4(0, 0, 0, 1));
		RMat44 transform = inMatrix * local_transform;

		DrawGeometry(transform, mCylinder.mBounds.Transformed(transform), Square(inRadius), inColor, mCylinder, ECullMode.CullBackFace, inCastShadow, inDrawMode);
	}

	/// <summary>
	/// Draw a bottomless cone.
	/// @param inTop Top of cone, center of base is at inTop + inAxis.
	/// @param inAxis Height and direction of cone
	/// @param inPerpendicular Perpendicular vector to inAxis.
	/// @param inHalfAngle Specifies the cone angle in radians (angle measured between inAxis and cone surface).
	/// @param inLength The length of the cone.
	/// @param inColor Color to use for drawing the cone.
	/// @param inCastShadow determines if this geometry should cast a shadow or not.
	/// @param inDrawMode determines if we draw the geometry solid or in wireframe.
	/// </summary>
	public void DrawOpenCone(RVec3Arg inTop, Vec3Arg inAxis, Vec3Arg inPerpendicular, float inHalfAngle, float inLength, ColorArg inColor, ECastShadow inCastShadow = ECastShadow.On, EDrawMode inDrawMode = EDrawMode.Solid)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("DrawOpenCone");
#endif

		JPH.Assert(inAxis.IsNormalized(1.0e-4f));
		JPH.Assert(inPerpendicular.IsNormalized(1.0e-4f));
		JPH.Assert(MathF.Abs(inPerpendicular.Dot(inAxis)) < 1.0e-4f);

		Vec3 axis = Sign(inHalfAngle) * inLength * inAxis;
		float scale = inLength * Tan(MathF.Abs(inHalfAngle));
		if (scale != 0.0f)
		{
			Vec3 perp1 = scale * inPerpendicular;
			Vec3 perp2 = scale * inAxis.Cross(inPerpendicular);
			RMat44 transform = new RMat44(new Vec4(perp1, 0), new Vec4(axis, 0), new Vec4(perp2, 0), inTop);
			DrawGeometry(transform, inColor, mOpenCone, ECullMode.Off, inCastShadow, inDrawMode);
		}
	}

	/// <summary>
	/// Draws cone rotation limits as used by the SwingTwistConstraintPart.
	/// @param inMatrix Matrix that transforms from constraint space to world space
	/// @param inSwingYHalfAngle See SwingTwistConstraintPart
	/// @param inSwingZHalfAngle See SwingTwistConstraintPart
	/// @param inEdgeLength Size of the edge of the cone shape
	/// @param inColor Color to use for drawing the cone.
	/// @param inCastShadow determines if this geometry should cast a shadow or not.
	/// @param inDrawMode determines if we draw the geometry solid or in wireframe.
	/// </summary>
	public void DrawSwingConeLimits(RMat44Arg inMatrix, float inSwingYHalfAngle, float inSwingZHalfAngle, float inEdgeLength, ColorArg inColor, ECastShadow inCastShadow = ECastShadow.On, EDrawMode inDrawMode = EDrawMode.Solid)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("DrawSwingConeLimits");
#endif

		// Assert sane input
		JPH.Assert(inSwingYHalfAngle >= 0.0f && inSwingYHalfAngle <= JPH_PI);
		JPH.Assert(inSwingZHalfAngle >= 0.0f && inSwingZHalfAngle <= JPH_PI);
		JPH.Assert(inEdgeLength > 0.0f);

		// Check cache
		SwingConeLimits limits = new SwingConeLimits { mSwingYHalfAngle = inSwingYHalfAngle, mSwingZHalfAngle = inSwingZHalfAngle };
		ref Geometry geometry = ref CollectionsMarshal.GetValueRefOrAddDefault(mSwingConeLimits, limits, out _);
		if (geometry == null)
		{
			if (mPrevSwingConeLimits.TryGetValue(limits, out var v))
				geometry = v;
		}
		if (geometry == null)
		{
			// Number of segments to draw the cone with
			const int num_segments = 64;
			int half_num_segments = num_segments / 2;

			// The y and z values of the quaternion are limited to an ellipse, e1 and e2 are the radii of this ellipse
			float e1 = Sin(0.5f * inSwingZHalfAngle);
			float e2 = Sin(0.5f * inSwingYHalfAngle);

			// Check if the limits will draw something
			if ((e1 <= 0.0f && e2 <= 0.0f) || (e2 >= 1.0f && e1 >= 1.0f))
				return;

			// Calculate squared values
			float e1_sq = Square(e1);
			float e2_sq = Square(e2);

			// Calculate local space vertices for shape
			Span<Vec3> ls_vertices = stackalloc Vec3[num_segments];
			int tgt_vertex = 0;
			for (int side_iter = 0; side_iter < 2; ++side_iter)
				for (int segment_iter = 0; segment_iter < half_num_segments; ++segment_iter)
				{
					float y, z;
					if (e2_sq > e1_sq)
					{
						// Trace the y value of the quaternion
						y = e2 - 2.0f * segment_iter * e2 / half_num_segments;

						// Calculate the corresponding z value of the quaternion
						float z_sq = e1_sq - e1_sq / e2_sq * Square(y);
						z = z_sq <= 0.0f ? 0.0f : Sqrt(z_sq);
					}
					else
					{
						// Trace the z value of the quaternion
						z = -e1 + 2.0f * segment_iter * e1 / half_num_segments;

						// Calculate the corresponding y value of the quaternion
						float y_sq = e2_sq - e2_sq / e1_sq * Square(z);
						y = y_sq <= 0.0f ? 0.0f : Sqrt(y_sq);
					}

					// If we're tracing the opposite side, flip the values
					if (side_iter == 1)
					{
						z = -z;
						y = -y;
					}

					// Create quaternion
					Vec3 q_xyz = new Vec3(0, y, z);
					float w = Sqrt(1.0f - q_xyz.LengthSq());
					Quat q = new Quat(new Vec4(q_xyz, w));

					// Store vertex
					ls_vertices[tgt_vertex++] = q.RotateAxisX();
				}

			geometry = CreateSwingLimitGeometry(num_segments, ls_vertices);
		}

		DrawGeometry(inMatrix * Mat44.sScale(inEdgeLength), inColor, geometry, ECullMode.Off, inCastShadow, inDrawMode);
	}

	/// <summary>
	/// Draws rotation limits as used by the SwingTwistConstraintPart.
	/// @param inMatrix Matrix that transforms from constraint space to world space
	/// @param inMinSwingYAngle See SwingTwistConstraintPart
	/// @param inMaxSwingYAngle See SwingTwistConstraintPart
	/// @param inMinSwingZAngle See SwingTwistConstraintPart
	/// @param inMaxSwingZAngle See SwingTwistConstraintPart
	/// @param inEdgeLength Size of the edge of the cone shape
	/// @param inColor Color to use for drawing the cone.
	/// @param inCastShadow determines if this geometry should cast a shadow or not.
	/// @param inDrawMode determines if we draw the geometry solid or in wireframe.
	/// </summary>
	public void DrawSwingPyramidLimits(RMat44Arg inMatrix, float inMinSwingYAngle, float inMaxSwingYAngle, float inMinSwingZAngle, float inMaxSwingZAngle, float inEdgeLength, ColorArg inColor, ECastShadow inCastShadow = ECastShadow.On, EDrawMode inDrawMode = EDrawMode.Solid)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("DrawSwingPyramidLimits");
#endif

		// Assert sane input
		JPH.Assert(inMinSwingYAngle <= inMaxSwingYAngle && inMinSwingZAngle <= inMaxSwingZAngle);
		JPH.Assert(inEdgeLength > 0.0f);

		// Check cache
		SwingPyramidLimits limits = new SwingPyramidLimits { mMinSwingYAngle = inMinSwingYAngle, mMaxSwingYAngle = inMaxSwingYAngle, mMinSwingZAngle = inMinSwingZAngle, mMaxSwingZAngle = inMaxSwingZAngle };
		ref Geometry geometry = ref CollectionsMarshal.GetValueRefOrAddDefault(mSwingPyramidLimits, limits, out _);
		if (geometry == null)
		{
			if (mPrevSwingPyramidLimits.TryGetValue(limits, out var v))
				geometry = v;
		}
		if (geometry == null)
		{
			// Number of segments to draw the cone with
			const int num_segments = 64;
			int quarter_num_segments = num_segments / 4;

			// Note that this is q = Quat::sRotation(Vec3::sAxisZ(), z) * Quat::sRotation(Vec3::sAxisY(), y) with q.x set to zero so we don't introduce twist
			// This matches the calculation in SwingTwistConstraintPart::ClampSwingTwist
			var get_axis = (float inY, float inZ) => {
				float hy = 0.5f * inY;
				float hz = 0.5f * inZ;
				float cos_hy = Cos(hy);
				float cos_hz = Cos(hz);
				return new Quat(0, Sin(hy) * cos_hz, cos_hy * Sin(hz), cos_hy * cos_hz).Normalized().RotateAxisX();
			};

			// Calculate local space vertices for shape
			Span<Vec3> ls_vertices = stackalloc Vec3[num_segments];
			int tgt_vertex = 0;
			for (int segment_iter = 0; segment_iter < quarter_num_segments; ++segment_iter)
				ls_vertices[tgt_vertex++] = get_axis(inMinSwingYAngle, inMaxSwingZAngle - (inMaxSwingZAngle - inMinSwingZAngle) * segment_iter / quarter_num_segments);
			for (int segment_iter = 0; segment_iter < quarter_num_segments; ++segment_iter)
				ls_vertices[tgt_vertex++] = get_axis(inMinSwingYAngle + (inMaxSwingYAngle - inMinSwingYAngle) * segment_iter / quarter_num_segments, inMinSwingZAngle);
			for (int segment_iter = 0; segment_iter < quarter_num_segments; ++segment_iter)
				ls_vertices[tgt_vertex++] = get_axis(inMaxSwingYAngle, inMinSwingZAngle + (inMaxSwingZAngle - inMinSwingZAngle) * segment_iter / quarter_num_segments);
			for (int segment_iter = 0; segment_iter < quarter_num_segments; ++segment_iter)
				ls_vertices[tgt_vertex++] = get_axis(inMaxSwingYAngle - (inMaxSwingYAngle - inMinSwingYAngle) * segment_iter / quarter_num_segments, inMaxSwingZAngle);

			geometry = CreateSwingLimitGeometry(num_segments, ls_vertices);
		}

		DrawGeometry(inMatrix * Mat44.sScale(inEdgeLength), inColor, geometry, ECullMode.Off, inCastShadow, inDrawMode);
	}

	/// <summary>
	/// Draw a pie (part of a circle).
	/// @param inCenter The center of the circle.
	/// @param inRadius Radius of the circle.
	/// @param inNormal The plane normal in which the pie resides.
	/// @param inAxis The axis that defines an angle of 0 radians.
	/// @param inMinAngle The pie will be drawn between [inMinAngle, inMaxAngle] (in radians).
	/// @param inMaxAngle The pie will be drawn between [inMinAngle, inMaxAngle] (in radians).
	/// @param inColor Color to use for drawing the pie.
	/// @param inCastShadow determines if this geometry should cast a shadow or not.
	/// @param inDrawMode determines if we draw the geometry solid or in wireframe.
	/// </summary>
	public void DrawPie(RVec3Arg inCenter, float inRadius, Vec3Arg inNormal, Vec3Arg inAxis, float inMinAngle, float inMaxAngle, ColorArg inColor, ECastShadow inCastShadow = ECastShadow.On, EDrawMode inDrawMode = EDrawMode.Solid)
	{
		if (inMinAngle >= inMaxAngle)
			return;

#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("DrawPie");
#endif

		JPH.Assert(inAxis.IsNormalized(1.0e-4f));
		JPH.Assert(inNormal.IsNormalized(1.0e-4f));
		JPH.Assert(MathF.Abs(inNormal.Dot(inAxis)) < 1.0e-4f);

		// Pies have a unique batch based on the difference between min and max angle
		float delta_angle = inMaxAngle - inMinAngle;
		ref Geometry geometry = ref CollectionsMarshal.GetValueRefOrAddDefault(mPieLimits, delta_angle, out _);
		if (geometry == null)
		{
			if (mPrevPieLimits.TryGetValue(delta_angle, out var v))
				geometry = v;
		}
		if (geometry == null)
		{
			int num_parts = (int)MathF.Ceiling(64.0f * delta_angle / (2.0f * JPH_PI));

			Float3 normal = new Float3(0, 1, 0);
			Float3 center = new Float3(0, 0, 0);

			// Allocate space for vertices
			int num_vertices = num_parts + 2;
			Span<Vertex> vertices_start = stackalloc Vertex[num_vertices];
			Span<Vertex> vertices = vertices_start;

			// Center of circle
			vertices[0] = new Vertex { mPosition = center, mNormal = normal, mUV = new Float2(0, 0), mColor = Color.sWhite };
			vertices = vertices.Slice(1);

			// Outer edge of pie
			for (int i = 0; i <= num_parts; ++i)
			{
				float angle = (float)i / (float)num_parts * delta_angle;

				Float3 pos = new Float3(Cos(angle), 0, Sin(angle));
				vertices[0] = new Vertex { mPosition = pos, mNormal = normal, mUV = new Float2(0, 0), mColor = Color.sWhite };
				vertices = vertices.Slice(1);
			}

			// Allocate space for indices
			int num_indices = num_parts * 3;
			Span<uint32> indices_start = stackalloc uint32[num_indices];
			Span<uint32> indices = indices_start;

			for (int i = 0; i < num_parts; ++i)
			{
				indices[0] = 0;
				indices = indices.Slice(1);
				indices[0] = (uint32)(i + 1);
				indices = indices.Slice(1);
				indices[0] = (uint32)(i + 2);
				indices = indices.Slice(1);
			}

			// Convert to triangle batch
			geometry = new Geometry(CreateTriangleBatch(vertices_start, indices_start), sCalculateBounds(vertices_start));
		}

		// Construct matrix that transforms pie into world space
		RMat44 matrix = new RMat44(new Vec4(inRadius * inAxis, 0), new Vec4(inRadius * inNormal, 0), new Vec4(inRadius * inNormal.Cross(inAxis), 0), inCenter) * Mat44.sRotationY(-inMinAngle);

		DrawGeometry(matrix, inColor, geometry, ECullMode.Off, inCastShadow, inDrawMode);
	}

	/// <summary>
	/// Draw a tapered cylinder
	/// @param inMatrix Matrix that transforms the cylinder to world space.
	/// @param inTop Top of cylinder (along Y axis)
	/// @param inBottom Bottom of cylinder (along Y axis)
	/// @param inTopRadius Radius at the top
	/// @param inBottomRadius Radius at the bottom
	/// @param inColor Color to use for drawing the pie.
	/// @param inCastShadow determines if this geometry should cast a shadow or not.
	/// @param inDrawMode determines if we draw the geometry solid or in wireframe.
	/// </summary>
	public void DrawTaperedCylinder(RMat44Arg inMatrix, float inTop, float inBottom, float inTopRadius, float inBottomRadius, ColorArg inColor, ECastShadow inCastShadow = ECastShadow.On, EDrawMode inDrawMode = EDrawMode.Solid)
	{
		TaperedCylinder tapered_cylinder = new TaperedCylinder { mTop = inTop, mBottom = inBottom, mTopRadius = inTopRadius, mBottomRadius = inBottomRadius };

		ref Geometry geometry = ref CollectionsMarshal.GetValueRefOrAddDefault(mTaperedCylinders, tapered_cylinder, out _);
		if (geometry == null)
		{
			if (mPrevTaperedCylinders.TryGetValue(tapered_cylinder, out var v))
				geometry = v;
		}
		if (geometry == null)
		{
			float max_radius = (inTopRadius < inBottomRadius ? inBottomRadius : inTopRadius);
			geometry = new Geometry(new AABox(new Vec3(-max_radius, inBottom, -max_radius), new Vec3(max_radius, inTop, max_radius)));

			for (int level = sMaxLevel; level >= 1; --level)
				geometry.mLODs.Add(new LOD { mTriangleBatch = CreateCylinder(inTop, inBottom, inTopRadius, inBottomRadius, level), mDistance = sLODDistanceForLevel[sMaxLevel - level] });
		}

		DrawGeometry(inMatrix, inColor, geometry, ECullMode.CullBackFace, inCastShadow, inDrawMode);
	}

	/// <summary>
	/// Singleton instance
	/// </summary>
	public static DebugRenderer sInstance = null;

	// Number of LOD levels to create
	private const int sMaxLevel = 4;

	// Distance for each LOD level, these are tweaked for an object of approx. size 1. Use the lod scale to scale these distances.
	private static readonly float[] sLODDistanceForLevel = [5.0f, 10.0f, 40.0f, cLargeFloat];

	/// <summary>
	/// Vertex format used by the triangle renderer
	/// </summary>
	public struct Vertex
	{
		public Float3 mPosition;
		public Float3 mNormal;
		public Float2 mUV;
		public Color mColor;
	}

	/// <summary>
	/// A single triangle
	/// </summary>
	public struct Triangle
	{
		public Triangle(Vec3Arg inV1, Vec3Arg inV2, Vec3Arg inV3, ColorArg inColor)
		{
			// Set position
			inV1.StoreFloat3(mV[0].mPosition);
			inV2.StoreFloat3(mV[1].mPosition);
			inV3.StoreFloat3(mV[2].mPosition);

			// Set color
			mV[0].mColor = mV[1].mColor = mV[2].mColor = inColor;

			// Calculate normal
			Vec3 normal = (inV2 - inV1).Cross(inV3 - inV1);
			float normal_len = normal.Length();
			if (normal_len > 0.0f)
				normal /= normal_len;
			Float3 normal3;
			normal.StoreFloat3(normal3);
			mV[0].mNormal = mV[1].mNormal = mV[2].mNormal = normal3;

			// Reset UV's
			mV[0].mUV = mV[1].mUV = mV[2].mUV = new Float2(0, 0);
		}

		public Triangle(Vec3Arg inV1, Vec3Arg inV2, Vec3Arg inV3, ColorArg inColor, Vec3Arg inUVOrigin, Vec3Arg inUVDirection)
		{
			// Set position
			inV1.StoreFloat3(mV[0].mPosition);
			inV2.StoreFloat3(mV[1].mPosition);
			inV3.StoreFloat3(mV[2].mPosition);

			// Set color
			mV[0].mColor = mV[1].mColor = mV[2].mColor = inColor;

			// Calculate normal
			Vec3 normal = (inV2 - inV1).Cross(inV3 - inV1).Normalized();
			Float3 normal3;
			normal.StoreFloat3(normal3);
			mV[0].mNormal = mV[1].mNormal = mV[2].mNormal = normal3;

			// Set UV's
			Vec3 uv1 = inV1 - inUVOrigin;
			Vec3 uv2 = inV2 - inUVOrigin;
			Vec3 uv3 = inV3 - inUVOrigin;
			Vec3 axis2 = normal.Cross(inUVDirection);
			mV[0].mUV = new Float2(inUVDirection.Dot(uv1), axis2.Dot(uv1));
			mV[1].mUV = new Float2(inUVDirection.Dot(uv2), axis2.Dot(uv2));
			mV[2].mUV = new Float2(inUVDirection.Dot(uv3), axis2.Dot(uv3));
		}

		[System.Runtime.CompilerServices.InlineArray(3)]
		public struct mV_Array
		{
			private Vertex mElement0;
		}
		public mV_Array mV;
	}

	// Handle for a batch of triangles
	// using Batch = Ref<RefTargetVirtual>;

	/// <summary>
	/// A single level of detail
	/// </summary>
	public struct LOD
	{
		public RefTargetVirtual mTriangleBatch;
		public float mDistance;
	}

	/// <summary>
	/// A geometry primitive containing triangle batches for various lods
	/// </summary>
	public class Geometry
	{
		/// <summary>
		/// Constructor
		/// </summary>
		public Geometry(in AABox inBounds)
		{
			mBounds = inBounds;
		}

		public Geometry(RefTargetVirtual inBatch, in AABox inBounds)
		{
			mBounds = inBounds;
			mLODs.Add(new LOD { mTriangleBatch = inBatch, mDistance = cLargeFloat });
		}

		/// <summary>
		/// Determine which LOD to render
		/// @param inCameraPosition Current position of the camera
		/// @param inWorldSpaceBounds World space bounds for this geometry (transform mBounds by model space matrix)
		/// @param inLODScaleSq is the squared scale of the model matrix, it is multiplied with the LOD distances in inGeometry to calculate the real LOD distance (so a number &gt; 1 will force a higher LOD).
		/// @return The selected LOD.
		/// </summary>
		public ref readonly LOD GetLOD(Vec3Arg inCameraPosition, in AABox inWorldSpaceBounds, float inLODScaleSq)
		{
			float dist_sq = inWorldSpaceBounds.GetSqDistanceTo(inCameraPosition);
			foreach (ref readonly LOD lod in CollectionsMarshal.AsSpan(mLODs))
				if (dist_sq <= inLODScaleSq * Square(lod.mDistance))
					return ref lod;

			return ref CollectionsMarshal.AsSpan(mLODs)[^1];
		}

		/// <summary>
		/// All level of details for this mesh
		/// </summary>
		public List<LOD> mLODs = new List<LOD>();

		/// <summary>
		/// Bounding box that encapsulates all LODs
		/// </summary>
		public AABox mBounds;

		// Memberwise copy constructor required by the conventions for a class kind without virtual methods
		public Geometry(Geometry inRHS)
		{
			mLODs = new List<LOD>(inRHS.mLODs);
			mBounds = inRHS.mBounds;
		}
	}

	// Handle for a lodded triangle batch
	// using GeometryRef = Ref<Geometry>;

	/// <summary>
	/// Calculate bounding box for a batch of triangles
	/// </summary>
	public static AABox sCalculateBounds(ReadOnlySpan<Vertex> inVertices)
	{
		AABox bounds = new AABox();
		for (int v = 0, v_end = inVertices.Length; v < v_end; ++v)
			bounds.Encapsulate(new Vec3(inVertices[v].mPosition));
		return bounds;
	}

	/// <summary>
	/// Create a batch of triangles that can be drawn efficiently
	/// </summary>
	public abstract RefTargetVirtual CreateTriangleBatch(ReadOnlySpan<Triangle> inTriangles);
	public abstract RefTargetVirtual CreateTriangleBatch(ReadOnlySpan<Vertex> inVertices, ReadOnlySpan<uint32> inIndices);
	public RefTargetVirtual CreateTriangleBatch(List<Triangle> inTriangles) { return CreateTriangleBatch(CollectionsMarshal.AsSpan(inTriangles)); }
	public RefTargetVirtual CreateTriangleBatch(List<Vertex> inVertices, List<uint32> inIndices) { return CreateTriangleBatch(CollectionsMarshal.AsSpan(inVertices), CollectionsMarshal.AsSpan(inIndices)); }
	public RefTargetVirtual CreateTriangleBatch(ReadOnlySpan<Float3> inVertices, ReadOnlySpan<IndexedTriangleNoMaterial> inTriangles)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CreateTriangleBatch");
#endif

		List<Vertex> vertices = new List<Vertex>();

		// Create render vertices
		vertices.Resize(inVertices.Length);
		for (int v = 0; v < inVertices.Length; ++v)
		{
			CollectionsMarshal.AsSpan(vertices)[v].mPosition = inVertices[v];
			CollectionsMarshal.AsSpan(vertices)[v].mNormal = new Float3(0, 0, 0);
			CollectionsMarshal.AsSpan(vertices)[v].mUV = new Float2(0, 0);
			CollectionsMarshal.AsSpan(vertices)[v].mColor = Color.sWhite;
		}

		// Calculate normals
		for (int i = 0; i < inTriangles.Length; ++i)
		{
			ref readonly IndexedTriangleNoMaterial tri = ref inTriangles[i];

			// Calculate normal of face
			Span<Vec3> vtx = stackalloc Vec3[3];
			for (int j = 0; j < 3; ++j)
				vtx[j] = Vec3.sLoadFloat3Unsafe(vertices[(int)tri.mIdx[j]].mPosition);
			Vec3 normal = ((vtx[1] - vtx[0]).Cross(vtx[2] - vtx[0])).Normalized();

			// Add normal to all vertices in face
			for (int j = 0; j < 3; ++j)
				(Vec3.sLoadFloat3Unsafe(vertices[(int)tri.mIdx[j]].mNormal) + normal).StoreFloat3(CollectionsMarshal.AsSpan(vertices)[(int)tri.mIdx[j]].mNormal);
		}

		// Renormalize vertex normals
		for (size_t i = 0; i < (size_t)vertices.Count; ++i)
			Vec3.sLoadFloat3Unsafe(vertices[(int)i].mNormal).Normalized().StoreFloat3(CollectionsMarshal.AsSpan(vertices)[(int)i].mNormal);

		// PORT-TODO(cast): &inTriangles[0].mIdx[0] with 3 * inTriangleCount reinterprets the triangle span as flat uint32; assumes IndexedTriangleNoMaterial is exactly three uint32
		return CreateTriangleBatch(CollectionsMarshal.AsSpan(vertices), MemoryMarshal.Cast<IndexedTriangleNoMaterial, uint32>(inTriangles));
	}
	public RefTargetVirtual CreateTriangleBatch(VertexList inVertices, IndexedTriangleNoMaterialList inTriangles) { return CreateTriangleBatch(CollectionsMarshal.AsSpan(inVertices), CollectionsMarshal.AsSpan(inTriangles)); }

	// Create a primitive for a convex shape using its support function
	// using SupportFunction = function<Vec3 (Vec3Arg inDirection)>;
	// PORT-TODO(type): outBounds is a pointer to a struct kind that is tested against nullptr; modelled as ref with Unsafe.NullRef for nullptr, default was nullptr
	public RefTargetVirtual CreateTriangleBatchForConvex(Func<Vec3Arg, Vec3> inGetSupport, int inLevel, ref AABox outBounds /* = nullptr */)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CreateTriangleBatchForConvex");
#endif

		List<Vertex> vertices = new List<Vertex>();
		List<uint32> indices = new List<uint32>();
		Create8thSphere(ref indices, ref vertices, Vec3.sAxisX(), Vec3.sAxisY(), Vec3.sAxisZ(), new Float2(0.25f, 0.25f), inGetSupport, inLevel);
		Create8thSphere(ref indices, ref vertices, Vec3.sAxisY(), -Vec3.sAxisX(), Vec3.sAxisZ(), new Float2(0.25f, 0.75f), inGetSupport, inLevel);
		Create8thSphere(ref indices, ref vertices, -Vec3.sAxisY(), Vec3.sAxisX(), Vec3.sAxisZ(), new Float2(0.25f, 0.75f), inGetSupport, inLevel);
		Create8thSphere(ref indices, ref vertices, -Vec3.sAxisX(), -Vec3.sAxisY(), Vec3.sAxisZ(), new Float2(0.25f, 0.25f), inGetSupport, inLevel);
		Create8thSphere(ref indices, ref vertices, Vec3.sAxisY(), Vec3.sAxisX(), -Vec3.sAxisZ(), new Float2(0.25f, 0.75f), inGetSupport, inLevel);
		Create8thSphere(ref indices, ref vertices, -Vec3.sAxisX(), Vec3.sAxisY(), -Vec3.sAxisZ(), new Float2(0.25f, 0.25f), inGetSupport, inLevel);
		Create8thSphere(ref indices, ref vertices, Vec3.sAxisX(), -Vec3.sAxisY(), -Vec3.sAxisZ(), new Float2(0.25f, 0.25f), inGetSupport, inLevel);
		Create8thSphere(ref indices, ref vertices, -Vec3.sAxisY(), -Vec3.sAxisX(), -Vec3.sAxisZ(), new Float2(0.25f, 0.75f), inGetSupport, inLevel);

		if (!Unsafe.IsNullRef(ref outBounds))
			outBounds = sCalculateBounds(CollectionsMarshal.AsSpan(vertices));

		return CreateTriangleBatch(vertices, indices);
	}

	public Geometry CreateTriangleGeometryForConvex(Func<Vec3Arg, Vec3> inGetSupport)
	{
		Geometry geometry = null;

		// Iterate over levels
		for (int level = sMaxLevel; level >= 1; --level)
		{
			// Determine at which distance this level should be active
			float distance = sLODDistanceForLevel[sMaxLevel - level];

			// Create triangle batch and only calculate bounds for highest LOD level
			AABox bounds = new AABox();
			// PORT-TODO(type): conditional nullptr for the outBounds pointer is modelled with Unsafe.NullRef
			RefTargetVirtual batch = CreateTriangleBatchForConvex(inGetSupport, level, ref (geometry == null ? ref bounds : ref Unsafe.NullRef<AABox>()));

			// Construct geometry in the first iteration
			if (geometry == null)
				geometry = new Geometry(bounds);

			// Add the LOD
			geometry.mLODs.Add(new LOD { mTriangleBatch = batch, mDistance = distance });
		}

		return geometry;
	}

	/// <summary>
	/// Determines which polygons are culled
	/// </summary>
	public enum ECullMode
	{
		/// <summary>
		/// Don't draw backfacing polygons
		/// </summary>
		CullBackFace,
		/// <summary>
		/// Don't draw front facing polygons
		/// </summary>
		CullFrontFace,
		/// <summary>
		/// Don't do culling and draw both sides
		/// </summary>
		Off
	}

	/// <summary>
	/// Draw some geometry
	/// @param inModelMatrix is the matrix that transforms the geometry to world space.
	/// @param inWorldSpaceBounds is the bounding box of the geometry after transforming it into world space.
	/// @param inLODScaleSq is the squared scale of the model matrix, it is multiplied with the LOD distances in inGeometry to calculate the real LOD distance (so a number &gt; 1 will force a higher LOD).
	/// @param inModelColor is the color with which to multiply the vertex colors in inGeometry.
	/// @param inGeometry The geometry to draw.
	/// @param inCullMode determines which polygons are culled.
	/// @param inCastShadow determines if this geometry should cast a shadow or not.
	/// @param inDrawMode determines if we draw the geometry solid or in wireframe.
	/// </summary>
	public abstract void DrawGeometry(RMat44Arg inModelMatrix, in AABox inWorldSpaceBounds, float inLODScaleSq, ColorArg inModelColor, Geometry inGeometry, ECullMode inCullMode = ECullMode.CullBackFace, ECastShadow inCastShadow = ECastShadow.On, EDrawMode inDrawMode = EDrawMode.Solid);
	public void DrawGeometry(RMat44Arg inModelMatrix, ColorArg inModelColor, Geometry inGeometry, ECullMode inCullMode = ECullMode.CullBackFace, ECastShadow inCastShadow = ECastShadow.On, EDrawMode inDrawMode = EDrawMode.Solid)
	{
		DrawGeometry(inModelMatrix, inGeometry.mBounds.Transformed(inModelMatrix),
			// max(max(x, y), z) expanded as (a < b ? b : a) at each level
			(((inModelMatrix.GetAxisX().LengthSq() < inModelMatrix.GetAxisY().LengthSq() ? inModelMatrix.GetAxisY().LengthSq() : inModelMatrix.GetAxisX().LengthSq()) < inModelMatrix.GetAxisZ().LengthSq())
				? inModelMatrix.GetAxisZ().LengthSq()
				: (inModelMatrix.GetAxisX().LengthSq() < inModelMatrix.GetAxisY().LengthSq() ? inModelMatrix.GetAxisY().LengthSq() : inModelMatrix.GetAxisX().LengthSq())),
			inModelColor, inGeometry, inCullMode, inCastShadow, inDrawMode);
	}

	// Draw text
	// PORT-TODO(other): default argument Color::sWhite is not a compile-time constant in C#; the default for inColor is dropped
	public abstract void DrawText3D(RVec3Arg inPosition, string inString, ColorArg inColor /* = Color::sWhite */, float inHeight = 0.5f);

	/// <summary>
	/// Initialize the system, must be called from the constructor of the DebugRenderer implementation
	/// </summary>
	protected void Initialize()
	{
		// Box
		{
			List<Vertex> box_vertices = new List<Vertex>();
			List<uint32> box_indices = new List<uint32>();

			// Get corner points
			Vec3 v0 = new Vec3(-1, 1, -1);
			Vec3 v1 = new Vec3(1, 1, -1);
			Vec3 v2 = new Vec3(1, 1, 1);
			Vec3 v3 = new Vec3(-1, 1, 1);
			Vec3 v4 = new Vec3(-1, -1, -1);
			Vec3 v5 = new Vec3(1, -1, -1);
			Vec3 v6 = new Vec3(1, -1, 1);
			Vec3 v7 = new Vec3(-1, -1, 1);

			// Top
			CreateQuad(ref box_indices, ref box_vertices, v0, v3, v2, v1);

			// Bottom
			CreateQuad(ref box_indices, ref box_vertices, v4, v5, v6, v7);

			// Left
			CreateQuad(ref box_indices, ref box_vertices, v0, v4, v7, v3);

			// Right
			CreateQuad(ref box_indices, ref box_vertices, v2, v6, v5, v1);

			// Front
			CreateQuad(ref box_indices, ref box_vertices, v3, v7, v6, v2);

			// Back
			CreateQuad(ref box_indices, ref box_vertices, v0, v1, v5, v4);

			mBox = new Geometry(CreateTriangleBatch(box_vertices, box_indices), new AABox(new Vec3(-1, -1, -1), new Vec3(1, 1, 1)));
		}

		// Support function that returns a unit sphere
		var sphere_support = (Vec3Arg inDirection) => { return inDirection; };

		// Construct geometries
		mSphere = new Geometry(new AABox(new Vec3(-1, -1, -1), new Vec3(1, 1, 1)));
		mCapsuleBottom = new Geometry(new AABox(new Vec3(-1, -1, -1), new Vec3(1, 0, 1)));
		mCapsuleTop = new Geometry(new AABox(new Vec3(-1, 0, -1), new Vec3(1, 1, 1)));
		mCapsuleMid = new Geometry(new AABox(new Vec3(-1, -1, -1), new Vec3(1, 1, 1)));
		mOpenCone = new Geometry(new AABox(new Vec3(-1, 0, -1), new Vec3(1, 1, 1)));
		mCylinder = new Geometry(new AABox(new Vec3(-1, -1, -1), new Vec3(1, 1, 1)));

		// Iterate over levels
		for (int level = sMaxLevel; level >= 1; --level)
		{
			// Determine at which distance this level should be active
			float distance = sLODDistanceForLevel[sMaxLevel - level];

			// Sphere
			// PORT-TODO(type): omitted outBounds pointer argument (nullptr) is modelled with Unsafe.NullRef
			mSphere.mLODs.Add(new LOD { mTriangleBatch = CreateTriangleBatchForConvex(sphere_support, level, ref Unsafe.NullRef<AABox>()), mDistance = distance });

			// Capsule bottom half sphere
			{
				List<Vertex> capsule_bottom_vertices = new List<Vertex>();
				List<uint32> capsule_bottom_indices = new List<uint32>();
				Create8thSphere(ref capsule_bottom_indices, ref capsule_bottom_vertices, -Vec3.sAxisX(), -Vec3.sAxisY(), Vec3.sAxisZ(), new Float2(0.25f, 0.25f), sphere_support, level);
				Create8thSphere(ref capsule_bottom_indices, ref capsule_bottom_vertices, -Vec3.sAxisY(), Vec3.sAxisX(), Vec3.sAxisZ(), new Float2(0.25f, 0.75f), sphere_support, level);
				Create8thSphere(ref capsule_bottom_indices, ref capsule_bottom_vertices, Vec3.sAxisX(), -Vec3.sAxisY(), -Vec3.sAxisZ(), new Float2(0.25f, 0.25f), sphere_support, level);
				Create8thSphere(ref capsule_bottom_indices, ref capsule_bottom_vertices, -Vec3.sAxisY(), -Vec3.sAxisX(), -Vec3.sAxisZ(), new Float2(0.25f, 0.75f), sphere_support, level);
				mCapsuleBottom.mLODs.Add(new LOD { mTriangleBatch = CreateTriangleBatch(capsule_bottom_vertices, capsule_bottom_indices), mDistance = distance });
			}

			// Capsule top half sphere
			{
				List<Vertex> capsule_top_vertices = new List<Vertex>();
				List<uint32> capsule_top_indices = new List<uint32>();
				Create8thSphere(ref capsule_top_indices, ref capsule_top_vertices, Vec3.sAxisX(), Vec3.sAxisY(), Vec3.sAxisZ(), new Float2(0.25f, 0.75f), sphere_support, level);
				Create8thSphere(ref capsule_top_indices, ref capsule_top_vertices, Vec3.sAxisY(), -Vec3.sAxisX(), Vec3.sAxisZ(), new Float2(0.25f, 0.25f), sphere_support, level);
				Create8thSphere(ref capsule_top_indices, ref capsule_top_vertices, Vec3.sAxisY(), Vec3.sAxisX(), -Vec3.sAxisZ(), new Float2(0.25f, 0.25f), sphere_support, level);
				Create8thSphere(ref capsule_top_indices, ref capsule_top_vertices, -Vec3.sAxisX(), Vec3.sAxisY(), -Vec3.sAxisZ(), new Float2(0.25f, 0.75f), sphere_support, level);
				mCapsuleTop.mLODs.Add(new LOD { mTriangleBatch = CreateTriangleBatch(capsule_top_vertices, capsule_top_indices), mDistance = distance });
			}

			// Capsule middle part
			{
				List<Vertex> capsule_mid_vertices = new List<Vertex>();
				List<uint32> capsule_mid_indices = new List<uint32>();
				for (int q = 0; q < 4; ++q)
				{
					Float2 uv = (q & 1) == 0 ? new Float2(0.25f, 0.25f) : new Float2(0.25f, 0.75f);

					uint32 start_idx = (uint32)capsule_mid_vertices.Count;

					int num_parts = 1 << level;
					for (int i = 0; i <= num_parts; ++i)
					{
						float angle = 0.5f * JPH_PI * ((float)q + (float)i / num_parts);
						float s = Sin(angle);
						float c = Cos(angle);
						Float3 vt = new Float3(s, 1.0f, c);
						Float3 vb = new Float3(s, -1.0f, c);
						Float3 n = new Float3(s, 0, c);

						capsule_mid_vertices.Add(new Vertex { mPosition = vt, mNormal = n, mUV = uv, mColor = Color.sWhite });
						capsule_mid_vertices.Add(new Vertex { mPosition = vb, mNormal = n, mUV = uv, mColor = Color.sWhite });
					}

					for (int i = 0; i < num_parts; ++i)
					{
						uint32 start = start_idx + (uint32)(2 * i);

						capsule_mid_indices.Add(start);
						capsule_mid_indices.Add(start + 1);
						capsule_mid_indices.Add(start + 3);

						capsule_mid_indices.Add(start);
						capsule_mid_indices.Add(start + 3);
						capsule_mid_indices.Add(start + 2);
					}
				}
				mCapsuleMid.mLODs.Add(new LOD { mTriangleBatch = CreateTriangleBatch(capsule_mid_vertices, capsule_mid_indices), mDistance = distance });
			}

			// Open cone
			{
				List<Vertex> open_cone_vertices = new List<Vertex>();
				List<uint32> open_cone_indices = new List<uint32>();
				for (int q = 0; q < 4; ++q)
				{
					Float2 uv = (q & 1) == 0 ? new Float2(0.25f, 0.25f) : new Float2(0.25f, 0.75f);

					uint32 start_idx = (uint32)open_cone_vertices.Count;

					int num_parts = 2 << level;
					Float3 vt = new Float3(0, 0, 0);
					for (int i = 0; i <= num_parts; ++i)
					{
						// Calculate bottom vertex
						float angle = 0.5f * JPH_PI * ((float)q + (float)i / num_parts);
						float s = Sin(angle);
						float c = Cos(angle);
						Float3 vb = new Float3(s, 1.0f, c);

						// Calculate normal
						// perpendicular = Y cross vb (perpendicular to the plane in which 0, y and vb exists)
						// normal = perpendicular cross vb (normal to the edge 0 vb)
						Vec3 normal = new Vec3(s, -Square(s) - Square(c), c).Normalized();
						Float3 n; normal.StoreFloat3(n);

						open_cone_vertices.Add(new Vertex { mPosition = vt, mNormal = n, mUV = uv, mColor = Color.sWhite });
						open_cone_vertices.Add(new Vertex { mPosition = vb, mNormal = n, mUV = uv, mColor = Color.sWhite });
					}

					for (int i = 0; i < num_parts; ++i)
					{
						uint32 start = start_idx + (uint32)(2 * i);

						open_cone_indices.Add(start);
						open_cone_indices.Add(start + 1);
						open_cone_indices.Add(start + 3);
					}
				}
				mOpenCone.mLODs.Add(new LOD { mTriangleBatch = CreateTriangleBatch(open_cone_vertices, open_cone_indices), mDistance = distance });
			}

			// Cylinder
			mCylinder.mLODs.Add(new LOD { mTriangleBatch = CreateCylinder(1.0f, -1.0f, 1.0f, 1.0f, level), mDistance = distance });
		}
	}

	/// <summary>
	/// Recursive helper function for DrawWireUnitSphere
	/// </summary>
	private void DrawWireUnitSphereRecursive(RMat44Arg inMatrix, ColorArg inColor, Vec3Arg inDir1, Vec3Arg inDir2, Vec3Arg inDir3, int inLevel)
	{
		if (inLevel == 0)
		{
			RVec3 d1 = inMatrix * inDir1;
			RVec3 d2 = inMatrix * inDir2;
			RVec3 d3 = inMatrix * inDir3;

			DrawLine(d1, d2, inColor);
			DrawLine(d2, d3, inColor);
			DrawLine(d3, d1, inColor);
		}
		else
		{
			Vec3 center1 = (inDir1 + inDir2).Normalized();
			Vec3 center2 = (inDir2 + inDir3).Normalized();
			Vec3 center3 = (inDir3 + inDir1).Normalized();

			DrawWireUnitSphereRecursive(inMatrix, inColor, inDir1, center1, center3, inLevel - 1);
			DrawWireUnitSphereRecursive(inMatrix, inColor, center1, center2, center3, inLevel - 1);
			DrawWireUnitSphereRecursive(inMatrix, inColor, center1, inDir2, center2, inLevel - 1);
			DrawWireUnitSphereRecursive(inMatrix, inColor, center3, center2, inDir3, inLevel - 1);
		}
	}

	/// <summary>
	/// Helper functions to create a box
	/// </summary>
	private void CreateQuad(ref List<uint32> ioIndices, ref List<Vertex> ioVertices, Vec3Arg inV1, Vec3Arg inV2, Vec3Arg inV3, Vec3Arg inV4)
	{
		// Make room
		uint32 start_idx = (uint32)ioVertices.Count;
		ioVertices.Resize((int)(start_idx + 4));
		Span<Vertex> vertices = CollectionsMarshal.AsSpan(ioVertices).Slice((int)start_idx);

		// Set position
		inV1.StoreFloat3(vertices[0].mPosition);
		inV2.StoreFloat3(vertices[1].mPosition);
		inV3.StoreFloat3(vertices[2].mPosition);
		inV4.StoreFloat3(vertices[3].mPosition);

		// Set color
		vertices[0].mColor = vertices[1].mColor = vertices[2].mColor = vertices[3].mColor = Color.sWhite;

		// Calculate normal
		Vec3 normal = (inV2 - inV1).Cross(inV3 - inV1).Normalized();
		Float3 normal3;
		normal.StoreFloat3(normal3);
		vertices[0].mNormal = vertices[1].mNormal = vertices[2].mNormal = vertices[3].mNormal = normal3;

		// Set UV's
		vertices[0].mUV = new Float2(0, 0);
		vertices[1].mUV = new Float2(2, 0);
		vertices[2].mUV = new Float2(2, 2);
		vertices[3].mUV = new Float2(0, 2);

		// Set indices
		ioIndices.Add(start_idx);
		ioIndices.Add(start_idx + 1);
		ioIndices.Add(start_idx + 2);

		ioIndices.Add(start_idx);
		ioIndices.Add(start_idx + 2);
		ioIndices.Add(start_idx + 3);
	}

	/// <summary>
	/// Helper functions to create a vertex and index buffer for a sphere
	/// </summary>
	private void Create8thSphereRecursive(ref List<uint32> ioIndices, ref List<Vertex> ioVertices, Vec3Arg inDir1, ref uint32 ioIdx1, Vec3Arg inDir2, ref uint32 ioIdx2, Vec3Arg inDir3, ref uint32 ioIdx3, in Float2 inUV, Func<Vec3Arg, Vec3> inGetSupport, int inLevel)
	{
		if (inLevel == 0)
		{
			if (ioIdx1 == 0xffffffff)
			{
				ioIdx1 = (uint32)ioVertices.Count;
				Float3 position, normal;
				inGetSupport(inDir1).StoreFloat3(position);
				inDir1.StoreFloat3(normal);
				ioVertices.Add(new Vertex { mPosition = position, mNormal = normal, mUV = inUV, mColor = Color.sWhite });
			}

			if (ioIdx2 == 0xffffffff)
			{
				ioIdx2 = (uint32)ioVertices.Count;
				Float3 position, normal;
				inGetSupport(inDir2).StoreFloat3(position);
				inDir2.StoreFloat3(normal);
				ioVertices.Add(new Vertex { mPosition = position, mNormal = normal, mUV = inUV, mColor = Color.sWhite });
			}

			if (ioIdx3 == 0xffffffff)
			{
				ioIdx3 = (uint32)ioVertices.Count;
				Float3 position, normal;
				inGetSupport(inDir3).StoreFloat3(position);
				inDir3.StoreFloat3(normal);
				ioVertices.Add(new Vertex { mPosition = position, mNormal = normal, mUV = inUV, mColor = Color.sWhite });
			}

			ioIndices.Add(ioIdx1);
			ioIndices.Add(ioIdx2);
			ioIndices.Add(ioIdx3);
		}
		else
		{
			Vec3 center1 = (inDir1 + inDir2).Normalized();
			Vec3 center2 = (inDir2 + inDir3).Normalized();
			Vec3 center3 = (inDir3 + inDir1).Normalized();

			uint32 idx1 = 0xffffffff;
			uint32 idx2 = 0xffffffff;
			uint32 idx3 = 0xffffffff;

			Create8thSphereRecursive(ref ioIndices, ref ioVertices, inDir1, ref ioIdx1, center1, ref idx1, center3, ref idx3, inUV, inGetSupport, inLevel - 1);
			Create8thSphereRecursive(ref ioIndices, ref ioVertices, center1, ref idx1, center2, ref idx2, center3, ref idx3, inUV, inGetSupport, inLevel - 1);
			Create8thSphereRecursive(ref ioIndices, ref ioVertices, center1, ref idx1, inDir2, ref ioIdx2, center2, ref idx2, inUV, inGetSupport, inLevel - 1);
			Create8thSphereRecursive(ref ioIndices, ref ioVertices, center3, ref idx3, center2, ref idx2, inDir3, ref ioIdx3, inUV, inGetSupport, inLevel - 1);
		}
	}

	private void Create8thSphere(ref List<uint32> ioIndices, ref List<Vertex> ioVertices, Vec3Arg inDir1, Vec3Arg inDir2, Vec3Arg inDir3, in Float2 inUV, Func<Vec3Arg, Vec3> inGetSupport, int inLevel)
	{
		uint32 idx1 = 0xffffffff;
		uint32 idx2 = 0xffffffff;
		uint32 idx3 = 0xffffffff;

		Create8thSphereRecursive(ref ioIndices, ref ioVertices, inDir1, ref idx1, inDir2, ref idx2, inDir3, ref idx3, inUV, inGetSupport, inLevel);
	}

	/// <summary>
	/// Helper functions to create a vertex and index buffer for a cylinder
	/// </summary>
	private RefTargetVirtual CreateCylinder(float inTop, float inBottom, float inTopRadius, float inBottomRadius, int inLevel)
	{
		List<Vertex> cylinder_vertices = new List<Vertex>();
		List<uint32> cylinder_indices = new List<uint32>();

		for (int q = 0; q < 4; ++q)
		{
			Float2 uv = (q & 1) == 0 ? new Float2(0.25f, 0.75f) : new Float2(0.25f, 0.25f);

			uint32 center_start_idx = (uint32)cylinder_vertices.Count;

			Float3 nt = new Float3(0.0f, 1.0f, 0.0f);
			Float3 nb = new Float3(0.0f, -1.0f, 0.0f);
			cylinder_vertices.Add(new Vertex { mPosition = new Float3(0.0f, inTop, 0.0f), mNormal = nt, mUV = uv, mColor = Color.sWhite });
			cylinder_vertices.Add(new Vertex { mPosition = new Float3(0.0f, inBottom, 0.0f), mNormal = nb, mUV = uv, mColor = Color.sWhite });

			uint32 vtx_start_idx = (uint32)cylinder_vertices.Count;

			int num_parts = 1 << inLevel;
			for (int i = 0; i <= num_parts; ++i)
			{
				// Calculate top and bottom vertex
				float angle = 0.5f * JPH_PI * ((float)q + (float)i / num_parts);
				float s = Sin(angle);
				float c = Cos(angle);
				Float3 vt = new Float3(inTopRadius * s, inTop, inTopRadius * c);
				Float3 vb = new Float3(inBottomRadius * s, inBottom, inBottomRadius * c);

				// Calculate normal
				Vec3 edge = new Vec3(vt) - new Vec3(vb);
				Float3 n;
				edge.Cross(new Vec3(s, 0, c).Cross(edge)).Normalized().StoreFloat3(n);

				cylinder_vertices.Add(new Vertex { mPosition = vt, mNormal = nt, mUV = uv, mColor = Color.sWhite });
				cylinder_vertices.Add(new Vertex { mPosition = vb, mNormal = nb, mUV = uv, mColor = Color.sWhite });
				cylinder_vertices.Add(new Vertex { mPosition = vt, mNormal = n, mUV = uv, mColor = Color.sWhite });
				cylinder_vertices.Add(new Vertex { mPosition = vb, mNormal = n, mUV = uv, mColor = Color.sWhite });
			}

			for (int i = 0; i < num_parts; ++i)
			{
				uint32 start = vtx_start_idx + (uint32)(4 * i);

				// Top
				cylinder_indices.Add(center_start_idx);
				cylinder_indices.Add(start);
				cylinder_indices.Add(start + 4);

				// Bottom
				cylinder_indices.Add(center_start_idx + 1);
				cylinder_indices.Add(start + 5);
				cylinder_indices.Add(start + 1);

				// Side
				cylinder_indices.Add(start + 2);
				cylinder_indices.Add(start + 3);
				cylinder_indices.Add(start + 7);

				cylinder_indices.Add(start + 2);
				cylinder_indices.Add(start + 7);
				cylinder_indices.Add(start + 6);
			}
		}

		return CreateTriangleBatch(cylinder_vertices, cylinder_indices);
	}

	/// <summary>
	/// Helper function for DrawSwingConeLimits and DrawSwingPyramidLimits
	/// </summary>
	private Geometry CreateSwingLimitGeometry(int inNumSegments, ReadOnlySpan<Vec3> inVertices)
	{
		// Allocate space for vertices
		int num_vertices = 2 * inNumSegments;
		Span<Vertex> vertices_start = stackalloc Vertex[num_vertices];
		Span<Vertex> vertices = vertices_start;

		for (int i = 0; i < inNumSegments; ++i)
		{
			// Get output vertices
			ref Vertex top = ref vertices[0];
			vertices = vertices.Slice(1);
			ref Vertex bottom = ref vertices[0];
			vertices = vertices.Slice(1);

			// Get local position
			ref readonly Vec3 pos = ref inVertices[i];

			// Get local normal
			ref readonly Vec3 prev_pos = ref inVertices[(i + inNumSegments - 1) % inNumSegments];
			ref readonly Vec3 next_pos = ref inVertices[(i + 1) % inNumSegments];
			Vec3 normal = 0.5f * (next_pos.Cross(pos).NormalizedOr(Vec3.sZero()) + pos.Cross(prev_pos).NormalizedOr(Vec3.sZero()));

			// Store top vertex
			top.mPosition = new Float3(0, 0, 0);
			normal.StoreFloat3(top.mNormal);
			top.mColor = Color.sWhite;
			top.mUV = new Float2(0, 0);

			// Store bottom vertex
			pos.StoreFloat3(bottom.mPosition);
			normal.StoreFloat3(bottom.mNormal);
			bottom.mColor = Color.sWhite;
			bottom.mUV = new Float2(0, 0);
		}

		// Allocate space for indices
		int num_indices = 3 * inNumSegments;
		Span<uint32> indices_start = stackalloc uint32[num_indices];
		Span<uint32> indices = indices_start;

		// Calculate indices
		for (int i = 0; i < inNumSegments; ++i)
		{
			int first = 2 * i;
			int second = (first + 3) % num_vertices;
			int third = first + 1;

			// Triangle
			indices[0] = (uint32)first;
			indices = indices.Slice(1);
			indices[0] = (uint32)second;
			indices = indices.Slice(1);
			indices[0] = (uint32)third;
			indices = indices.Slice(1);
		}

		// Convert to triangle batch
		return new Geometry(CreateTriangleBatch(vertices_start, indices_start), sCalculateBounds(vertices_start));
	}

	// Predefined shapes
	private Geometry mBox;
	private Geometry mSphere;
	private Geometry mCapsuleTop;
	private Geometry mCapsuleMid;
	private Geometry mCapsuleBottom;
	private Geometry mOpenCone;
	private Geometry mCylinder;

	private struct SwingConeLimits
	{
		public static bool operator ==(in SwingConeLimits inLHS, in SwingConeLimits inRHS)
		{
			return inLHS.mSwingYHalfAngle == inRHS.mSwingYHalfAngle
				&& inLHS.mSwingZHalfAngle == inRHS.mSwingZHalfAngle;
		}

		public static bool operator !=(in SwingConeLimits inLHS, in SwingConeLimits inRHS)
		{
			return !(inLHS == inRHS);
		}

		public override readonly bool Equals(object inObj)
		{
			return inObj is SwingConeLimits other && this == other;
		}

		public override readonly int GetHashCode()
		{
			return (int)SwingConeLimitsHasher(in this);
		}

		public float mSwingYHalfAngle;
		public float mSwingZHalfAngle;
	}

	private static uint64 SwingConeLimitsHasher(in SwingConeLimits t) { return HashCombineArgs(t.mSwingYHalfAngle, t.mSwingZHalfAngle); }

	// using SwingConeBatches = UnorderedMap<SwingConeLimits, GeometryRef, SwingConeLimitsHasher>;
	// PORT-TODO(hash): the custom hasher SwingConeLimitsHasher is applied through SwingConeLimits.GetHashCode, not an IEqualityComparer
	private Dictionary<SwingConeLimits, Geometry> mSwingConeLimits = new Dictionary<SwingConeLimits, Geometry>();
	private Dictionary<SwingConeLimits, Geometry> mPrevSwingConeLimits = new Dictionary<SwingConeLimits, Geometry>();

	private struct SwingPyramidLimits
	{
		public static bool operator ==(in SwingPyramidLimits inLHS, in SwingPyramidLimits inRHS)
		{
			return inLHS.mMinSwingYAngle == inRHS.mMinSwingYAngle
				&& inLHS.mMaxSwingYAngle == inRHS.mMaxSwingYAngle
				&& inLHS.mMinSwingZAngle == inRHS.mMinSwingZAngle
				&& inLHS.mMaxSwingZAngle == inRHS.mMaxSwingZAngle;
		}

		public static bool operator !=(in SwingPyramidLimits inLHS, in SwingPyramidLimits inRHS)
		{
			return !(inLHS == inRHS);
		}

		public override readonly bool Equals(object inObj)
		{
			return inObj is SwingPyramidLimits other && this == other;
		}

		public override readonly int GetHashCode()
		{
			return (int)SwingPyramidLimitsHasher(in this);
		}

		public float mMinSwingYAngle;
		public float mMaxSwingYAngle;
		public float mMinSwingZAngle;
		public float mMaxSwingZAngle;
	}

	private static uint64 SwingPyramidLimitsHasher(in SwingPyramidLimits t) { return HashCombineArgs(t.mMinSwingYAngle, t.mMaxSwingYAngle, t.mMinSwingZAngle, t.mMaxSwingZAngle); }

	// using SwingPyramidBatches = UnorderedMap<SwingPyramidLimits, GeometryRef, SwingPyramidLimitsHasher>;
	// PORT-TODO(hash): the custom hasher SwingPyramidLimitsHasher is applied through SwingPyramidLimits.GetHashCode, not an IEqualityComparer
	private Dictionary<SwingPyramidLimits, Geometry> mSwingPyramidLimits = new Dictionary<SwingPyramidLimits, Geometry>();
	private Dictionary<SwingPyramidLimits, Geometry> mPrevSwingPyramidLimits = new Dictionary<SwingPyramidLimits, Geometry>();

	// using PieBatces = UnorderedMap<float, GeometryRef>;
	private Dictionary<float, Geometry> mPieLimits = new Dictionary<float, Geometry>();
	private Dictionary<float, Geometry> mPrevPieLimits = new Dictionary<float, Geometry>();

	private struct TaperedCylinder
	{
		public static bool operator ==(in TaperedCylinder inLHS, in TaperedCylinder inRHS)
		{
			return inLHS.mTop == inRHS.mTop
				&& inLHS.mBottom == inRHS.mBottom
				&& inLHS.mTopRadius == inRHS.mTopRadius
				&& inLHS.mBottomRadius == inRHS.mBottomRadius;
		}

		public static bool operator !=(in TaperedCylinder inLHS, in TaperedCylinder inRHS)
		{
			return !(inLHS == inRHS);
		}

		public override readonly bool Equals(object inObj)
		{
			return inObj is TaperedCylinder other && this == other;
		}

		public override readonly int GetHashCode()
		{
			return (int)TaperedCylinderHasher(in this);
		}

		public float mTop;
		public float mBottom;
		public float mTopRadius;
		public float mBottomRadius;
	}

	private static uint64 TaperedCylinderHasher(in TaperedCylinder t) { return HashCombineArgs(t.mTop, t.mBottom, t.mTopRadius, t.mBottomRadius); }

	// using TaperedCylinderBatces = UnorderedMap<TaperedCylinder, GeometryRef, TaperedCylinderHasher>;
	// PORT-TODO(hash): the custom hasher TaperedCylinderHasher is applied through TaperedCylinder.GetHashCode, not an IEqualityComparer
	private Dictionary<TaperedCylinder, Geometry> mTaperedCylinders = new Dictionary<TaperedCylinder, Geometry>();
	private Dictionary<TaperedCylinder, Geometry> mPrevTaperedCylinders = new Dictionary<TaperedCylinder, Geometry>();
}

#endif // JPH_DEBUG_RENDERER
