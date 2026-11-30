// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Collision detection helper that casts a convex object vs one or more triangles
/// </summary>
public struct CastConvexVsTriangles
{
	/// <summary>
	/// Parameterless constructor required by C# because the source has default member initialisers
	/// </summary>
	public CastConvexVsTriangles()
	{
	}

	/// <summary>
	/// Constructor
	/// </summary>
	/// <param name="shapeCast">The shape to cast against the triangles and its start and direction</param>
	/// <param name="shapeCastSettings">Settings for performing the cast</param>
	/// <param name="scale">Local space scale for the shape to cast against (scales relative to its center of mass).</param>
	/// <param name="centerOfMassTransform2">Is the center of mass transform of shape 2 (excluding scale), this is used to provide a transform to the shape cast result so that local quantities can be transformed into world space.</param>
	/// <param name="subShapeIDCreator1">Class that tracks the current sub shape ID for the casting shape</param>
	/// <param name="collector">The collector that receives the results.</param>
	public CastConvexVsTriangles(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Vec3 scale, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, CastShapeCollector collector)
	{
		_shapeCast = shapeCast;
		_shapeCastSettings = shapeCastSettings;
		_centerOfMassTransform2 = centerOfMassTransform2;
		_scale = scale;
		_subShapeIDCreator1 = subShapeIDCreator1;
		_collector = collector;

		JPH.Assert(shapeCast.Shape.Type == ShapeType.Convex);

		// Determine if shape is inside out or not
		_scaleSign = ScaleHelpers.IsInsideOut(scale) ? -1.0f : 1.0f;
	}

	/// <summary>
	/// Cast convex object with a single triangle
	/// @param inV0 , inV1 , inV2: CCW triangle vertices
	/// </summary>
	/// <param name="activeEdges">bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
	/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge</param>
	/// <param name="subShapeID2">The sub shape ID for the triangle</param>
	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
	public void Cast(Vec3 inV0, Vec3 inV1, Vec3 inV2, byte activeEdges, in SubShapeID subShapeID2)
	{
		// Scale triangle
		Vec3 v0 = _scale * inV0;
		Vec3 v1 = _scale * inV1;
		Vec3 v2 = _scale * inV2;

		// Calculate triangle normal
		Vec3 triangleNormal = _scaleSign * (v1 - v0).Cross(v2 - v0);

		// Backface check
		bool backFacing = triangleNormal.Dot(_shapeCast.Direction) > 0.0f;
		if (_shapeCastSettings.BackFaceModeTriangles == BackFaceMode.IgnoreBackFaces && backFacing)
			return;

		// Create triangle support function
		TriangleConvexSupport triangle = new(v0, v1, v2);

		// Check if we already created the cast shape support function
		if (_support == null)
		{
			// Determine if we want to use the actual shape or a shrunken shape with convex radius
			ConvexShape.SupportMode supportMode = _shapeCastSettings.UseShrunkenShapeAndConvexRadius ? ConvexShape.SupportMode.ExcludeConvexRadius : ConvexShape.SupportMode.Default;

			// Create support function
			_support = (JPH.StaticCast<ConvexShape>(_shapeCast.Shape)).GetSupportFunction(supportMode, ref _supportBuffer, _shapeCast.Scale);
		}

		System.Runtime.CompilerServices.Unsafe.SkipInit(out EPAPenetrationDepth epa); epa.Init(); // Port: the source leaves the GJK simplex arrays uninitialised, a constructed struct zeroes them (228 bytes) per call
		float fraction = _collector.GetEarlyOutFraction();
		Vec3 contactPointA = new(), contactPointB = new(), contactNormal = new();
		if (epa.CastShape(_shapeCast.CenterOfMassStart, _shapeCast.Direction, _shapeCastSettings.CollisionTolerance, _shapeCastSettings.PenetrationTolerance, _support, ref triangle, _support.GetConvexRadius() + _shapeCastSettings.ExtraConvexRadius, 0.0f, _shapeCastSettings.ReturnDeepestPoint, ref fraction, ref contactPointA, ref contactPointB, ref contactNormal))
		{
			// Check if we have enabled active edge detection
			if (_shapeCastSettings.ActiveEdgeMode == ActiveEdgeMode.CollideOnlyWithActive
				&& activeEdges != 0b111
				&& !triangleNormal.IsNearZero()) // Shouldn't take triangle normal if it's degenerate
			{
				// Convert the active edge velocity hint to local space
				Vec3 activeEdgeMovementDirection = _centerOfMassTransform2.Multiply3x3Transposed(_shapeCastSettings.ActiveEdgeMovementDirection);

				// Update the contact normal to account for active edges
				// Note that we flip the triangle normal as the penetration axis is pointing towards the triangle instead of away
				contactNormal = ActiveEdges.FixNormal(v0, v1, v2, backFacing ? triangleNormal : -triangleNormal, activeEdges, contactPointB, contactNormal, activeEdgeMovementDirection);
			}

			// Convert to world space
			contactPointA = _centerOfMassTransform2 * contactPointA;
			contactPointB = _centerOfMassTransform2 * contactPointB;
			Vec3 contactNormalWorld = _centerOfMassTransform2.Multiply3x3(contactNormal);

			// Its a hit, store the sub shape id's
			ShapeCastResult result = new(fraction, contactPointA, contactPointB, contactNormalWorld, backFacing, _subShapeIDCreator1.ID, subShapeID2, TransformedShape.GetBodyID(_collector.GetContext()));

			// Early out if this hit is deeper than the collector's early out value
			if (fraction == 0.0f && -result.PenetrationDepth >= _collector.GetEarlyOutFraction())
				return;

			// Gather faces
			if (_shapeCastSettings.CollectFacesMode == CollectFacesMode.CollectFaces)
			{
				// Get supporting face of shape 1
				Mat44 transform1To2 = _shapeCast.CenterOfMassStart;
				transform1To2.SetTranslation(transform1To2.GetTranslation() + fraction * _shapeCast.Direction);
				(JPH.StaticCast<ConvexShape>(_shapeCast.Shape)).GetSupportingFace(new SubShapeID(), transform1To2.Multiply3x3Transposed(-contactNormal), _shapeCast.Scale, _centerOfMassTransform2 * transform1To2, ref result.Shape1Face);

				// Get face of the triangle
				result.Shape2Face.resize(3);
				result.Shape2Face[0] = _centerOfMassTransform2 * v0;
				result.Shape2Face[1] = _centerOfMassTransform2 * v1;
				result.Shape2Face[2] = _centerOfMassTransform2 * v2;

				// When inside out, we need to swap the triangle winding
				if (_scaleSign < 0.0f)
					(result.Shape2Face[1], result.Shape2Face[2]) = (result.Shape2Face[2], result.Shape2Face[1]);
			}

			_collector.AddHit(result);
		}
	}

	internal ShapeCast _shapeCast;

	internal ShapeCastSettings _shapeCastSettings;

	internal Mat44 _centerOfMassTransform2;

	internal Vec3 _scale;

	internal SubShapeIDCreator _subShapeIDCreator1;

	internal CastShapeCollector _collector;

	/// <summary>
	/// Buffer that holds the support function of the cast shape
	/// </summary>
	private ConvexShape.SupportBuffer _supportBuffer = ConvexShape.SupportBuffer.FromThreadPool(); // Port: storage from this thread's pool, released in Dispose

	/// <summary>Port: the end of this object's scope in the source, where its SupportBuffer members go out of scope. Returns their storage to the thread's pool; the Support objects must not be used after this.</summary>
	public void Dispose() => _supportBuffer.Release();

	/// <summary>
	/// Support function of the cast shape
	/// </summary>
	private ConvexShape.Support _support = null;

	/// <summary>
	/// Sign of the scale, -1 if object is inside out, 1 if not
	/// </summary>
	private readonly float _scaleSign;
}
