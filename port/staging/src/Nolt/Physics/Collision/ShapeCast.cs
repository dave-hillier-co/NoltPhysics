// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Structure that holds a single shape cast (a shape moving along a linear path in 3d space with no rotation)
/// </summary>
// PORT-TODO(template): Vec and Mat are template parameters whose values have methods and operators called on them, and ShapeCastType is constructed; the brief gives no template contract. Mat::ArgType and Vec::ArgType are written as the ArgType of Mat44 and Vec3 in this unit's instantiations.
public struct ShapeCastT<Vec, Mat, ShapeCastType>
{
	/// <summary>
	/// Constructor
	/// </summary>
	public ShapeCastT(Shape inShape, Vec3Arg inScale, Mat inCenterOfMassStart, Vec3Arg inDirection, in AABox inWorldSpaceBounds)
	{
		mShape = inShape;
		mScale = inScale;
		mCenterOfMassStart = inCenterOfMassStart;
		mDirection = inDirection;
		mShapeWorldBounds = inWorldSpaceBounds;
	}

	/// <summary>
	/// Constructor
	/// </summary>
	// PORT-TODO(template): calls a Shape method with a value of the Mat type parameter
	public ShapeCastT(Shape inShape, Vec3Arg inScale, Mat inCenterOfMassStart, Vec3Arg inDirection) :
		this(inShape, inScale, inCenterOfMassStart, inDirection, inShape.GetWorldSpaceBounds(inCenterOfMassStart, inScale))
	{
	}

	/// <summary>
	/// Construct a shape cast using a world transform for a shape instead of a center of mass transform
	/// </summary>
	// PORT-TODO(template): ShapeCastType is a type parameter and cannot be constructed with arguments; Mat is called with PreTranslated
	public static ShapeCastType sFromWorldTransform(Shape inShape, Vec3Arg inScale, Mat inWorldTransform, Vec3Arg inDirection)
	{
		return new ShapeCastType(inShape, inScale, inWorldTransform.PreTranslated(inShape.GetCenterOfMass()), inDirection);
	}

	/// <summary>
	/// Transform this shape cast using inTransform. Multiply transform on the left left hand side.
	/// </summary>
	// PORT-TODO(template): multiplies and calls Multiply3x3 on a value of the Mat type parameter, and constructs ShapeCastType
	public readonly ShapeCastType PostTransformed(Mat inTransform)
	{
		Mat44 start = inTransform * mCenterOfMassStart;
		Vec3 direction = inTransform.Multiply3x3(mDirection);
		return new ShapeCastType(mShape, mScale, start, direction);
	}

	/// <summary>
	/// Translate this shape cast by inTranslation.
	/// </summary>
	// PORT-TODO(template): calls PostTranslated on the Mat type parameter, and constructs ShapeCastType
	public readonly ShapeCastType PostTranslated(Vec3Arg inTranslation)
	{
		return new ShapeCastType(mShape, mScale, mCenterOfMassStart.PostTranslated(inTranslation), mDirection);
	}

	/// <summary>
	/// Get point with fraction inFraction on ray from mCenterOfMassStart to mCenterOfMassStart + mDirection (0 = start of ray, 1 = end of ray)
	/// </summary>
	// PORT-TODO(template): calls GetTranslation on the Mat type parameter and returns the Vec type parameter
	public readonly Vec GetPointOnRay(float inFraction)
	{
		return mCenterOfMassStart.GetTranslation() + inFraction * mDirection;
	}

	/// <summary>
	/// Shape that's being cast (cannot be mesh shape). Note that this structure does not assume ownership over the shape for performance reasons.
	/// </summary>
	public readonly Shape mShape;

	/// <summary>
	/// Scale in local space of the shape being cast (scales relative to its center of mass)
	/// </summary>
	public readonly Vec3 mScale;

	/// <summary>
	/// Start position and orientation of the center of mass of the shape (construct using sFromWorldTransform if you have a world transform for your shape)
	/// </summary>
	public readonly Mat mCenterOfMassStart;

	/// <summary>
	/// Direction and length of the cast (anything beyond this length will not be reported as a hit)
	/// </summary>
	public readonly Vec3 mDirection;

	/// <summary>
	/// Cached shape's world bounds, calculated in constructor
	/// </summary>
	public readonly AABox mShapeWorldBounds;
}

public struct ShapeCast
{
	// Members of ShapeCastT

	/// <summary>
	/// Shape that's being cast (cannot be mesh shape). Note that this structure does not assume ownership over the shape for performance reasons.
	/// </summary>
	public readonly Shape mShape;

	/// <summary>
	/// Scale in local space of the shape being cast (scales relative to its center of mass)
	/// </summary>
	public readonly Vec3 mScale;

	/// <summary>
	/// Start position and orientation of the center of mass of the shape (construct using sFromWorldTransform if you have a world transform for your shape)
	/// </summary>
	public readonly Mat44 mCenterOfMassStart;

	/// <summary>
	/// Direction and length of the cast (anything beyond this length will not be reported as a hit)
	/// </summary>
	public readonly Vec3 mDirection;

	/// <summary>
	/// Cached shape's world bounds, calculated in constructor
	/// </summary>
	public readonly AABox mShapeWorldBounds;

	/// <summary>
	/// Constructor
	/// </summary>
	public ShapeCast(Shape inShape, Vec3Arg inScale, Mat44Arg inCenterOfMassStart, Vec3Arg inDirection, in AABox inWorldSpaceBounds)
	{
		mShape = inShape;
		mScale = inScale;
		mCenterOfMassStart = inCenterOfMassStart;
		mDirection = inDirection;
		mShapeWorldBounds = inWorldSpaceBounds;
	}

	/// <summary>
	/// Constructor
	/// </summary>
	public ShapeCast(Shape inShape, Vec3Arg inScale, Mat44Arg inCenterOfMassStart, Vec3Arg inDirection)
	{
		// Inlined from ShapeCastT(inShape, inScale, inCenterOfMassStart, inDirection, inShape->GetWorldSpaceBounds(inCenterOfMassStart, inScale))
		mShape = inShape;
		mScale = inScale;
		mCenterOfMassStart = inCenterOfMassStart;
		mDirection = inDirection;
		mShapeWorldBounds = inShape.GetWorldSpaceBounds(inCenterOfMassStart, inScale);
	}

	/// <summary>
	/// Transform this shape cast using inTransform. Multiply transform on the left left hand side.
	/// </summary>
	public readonly ShapeCast PostTransformed(Mat44Arg inTransform)
	{
		Mat44 start = inTransform * mCenterOfMassStart;
		Vec3 direction = inTransform.Multiply3x3(mDirection);
		return new ShapeCast(mShape, mScale, start, direction);
	}

	/// <summary>
	/// Translate this shape cast by inTranslation.
	/// </summary>
	public readonly ShapeCast PostTranslated(Vec3Arg inTranslation)
	{
		return new ShapeCast(mShape, mScale, mCenterOfMassStart.PostTranslated(inTranslation), mDirection);
	}

	/// <summary>
	/// Get point with fraction inFraction on ray from mCenterOfMassStart to mCenterOfMassStart + mDirection (0 = start of ray, 1 = end of ray)
	/// </summary>
	public readonly Vec3 GetPointOnRay(float inFraction)
	{
		return mCenterOfMassStart.GetTranslation() + inFraction * mDirection;
	}

	/// <summary>
	/// Construct a shape cast using a world transform for a shape instead of a center of mass transform
	/// </summary>
	public static ShapeCast sFromWorldTransform(Shape inShape, Vec3Arg inScale, Mat44Arg inWorldTransform, Vec3Arg inDirection)
	{
		return new ShapeCast(inShape, inScale, inWorldTransform.PreTranslated(inShape.GetCenterOfMass()), inDirection);
	}

	/// <summary>
	/// Implicit conversion to the flattened base ShapeCastT, a copy of the repeated fields
	/// </summary>
	public static implicit operator ShapeCastT<Vec3, Mat44, ShapeCast>(in ShapeCast inValue)
	{
		return new ShapeCastT<Vec3, Mat44, ShapeCast>(inValue.mShape, inValue.mScale, inValue.mCenterOfMassStart, inValue.mDirection, inValue.mShapeWorldBounds);
	}

	// using ShapeCastT<Vec3, Mat44, ShapeCast>::ShapeCastT;
}

public struct RShapeCast
{
	// Members of ShapeCastT

	/// <summary>
	/// Shape that's being cast (cannot be mesh shape). Note that this structure does not assume ownership over the shape for performance reasons.
	/// </summary>
	public readonly Shape mShape;

	/// <summary>
	/// Scale in local space of the shape being cast (scales relative to its center of mass)
	/// </summary>
	public readonly RVec3 mScale;

	/// <summary>
	/// Start position and orientation of the center of mass of the shape (construct using sFromWorldTransform if you have a world transform for your shape)
	/// </summary>
	public readonly RMat44 mCenterOfMassStart;

	/// <summary>
	/// Direction and length of the cast (anything beyond this length will not be reported as a hit)
	/// </summary>
	public readonly RVec3 mDirection;

	/// <summary>
	/// Cached shape's world bounds, calculated in constructor
	/// </summary>
	public readonly AABox mShapeWorldBounds;

	/// <summary>
	/// Constructor
	/// </summary>
	public RShapeCast(Shape inShape, Vec3Arg inScale, Mat44Arg inCenterOfMassStart, Vec3Arg inDirection, in AABox inWorldSpaceBounds)
	{
		mShape = inShape;
		mScale = inScale;
		mCenterOfMassStart = inCenterOfMassStart;
		mDirection = inDirection;
		mShapeWorldBounds = inWorldSpaceBounds;
	}

	/// <summary>
	/// Constructor
	/// </summary>
	public RShapeCast(Shape inShape, Vec3Arg inScale, Mat44Arg inCenterOfMassStart, Vec3Arg inDirection)
	{
		// Inlined from ShapeCastT(inShape, inScale, inCenterOfMassStart, inDirection, inShape->GetWorldSpaceBounds(inCenterOfMassStart, inScale))
		mShape = inShape;
		mScale = inScale;
		mCenterOfMassStart = inCenterOfMassStart;
		mDirection = inDirection;
		mShapeWorldBounds = inShape.GetWorldSpaceBounds(inCenterOfMassStart, inScale);
	}

	/// <summary>
	/// Transform this shape cast using inTransform. Multiply transform on the left left hand side.
	/// </summary>
	public readonly RShapeCast PostTransformed(Mat44Arg inTransform)
	{
		Mat44 start = inTransform * mCenterOfMassStart;
		Vec3 direction = inTransform.Multiply3x3(mDirection);
		return new RShapeCast(mShape, mScale, start, direction);
	}

	/// <summary>
	/// Translate this shape cast by inTranslation.
	/// </summary>
	public readonly RShapeCast PostTranslated(Vec3Arg inTranslation)
	{
		return new RShapeCast(mShape, mScale, mCenterOfMassStart.PostTranslated(inTranslation), mDirection);
	}

	/// <summary>
	/// Get point with fraction inFraction on ray from mCenterOfMassStart to mCenterOfMassStart + mDirection (0 = start of ray, 1 = end of ray)
	/// </summary>
	public readonly RVec3 GetPointOnRay(float inFraction)
	{
		return mCenterOfMassStart.GetTranslation() + inFraction * mDirection;
	}

	/// <summary>
	/// Construct a shape cast using a world transform for a shape instead of a center of mass transform
	/// </summary>
	public static RShapeCast sFromWorldTransform(Shape inShape, Vec3Arg inScale, Mat44Arg inWorldTransform, Vec3Arg inDirection)
	{
		return new RShapeCast(inShape, inScale, inWorldTransform.PreTranslated(inShape.GetCenterOfMass()), inDirection);
	}

	/// <summary>
	/// Implicit conversion to the flattened base ShapeCastT, a copy of the repeated fields
	/// </summary>
	public static implicit operator ShapeCastT<RVec3, RMat44, RShapeCast>(in RShapeCast inValue)
	{
		return new ShapeCastT<RVec3, RMat44, RShapeCast>(inValue.mShape, inValue.mScale, inValue.mCenterOfMassStart, inValue.mDirection, inValue.mShapeWorldBounds);
	}

	// using ShapeCastT<RVec3, RMat44, RShapeCast>::ShapeCastT;

	// Members of RShapeCast

	/// <summary>
	/// Convert from ShapeCast, converts single to double precision
	/// </summary>
	public RShapeCast(in ShapeCast inCast) :
		this(inCast.mShape, inCast.mScale, (RMat44)inCast.mCenterOfMassStart, inCast.mDirection, inCast.mShapeWorldBounds)
	{
	}

	/// <summary>
	/// Convert to ShapeCast, which implies casting from double precision to single precision
	/// </summary>
	public static explicit operator ShapeCast(in RShapeCast inLHS)
	{
		return new ShapeCast(inLHS.mShape, inLHS.mScale, inLHS.mCenterOfMassStart.ToMat44(), inLHS.mDirection, inLHS.mShapeWorldBounds);
	}
}

/// <summary>
/// Settings to be passed with a shape cast
/// </summary>
public struct ShapeCastSettings
{
	// Members of CollideSettingsBase

	/// <summary>
	/// How active edges (edges that a moving object should bump into) are handled
	/// </summary>
	public EActiveEdgeMode mActiveEdgeMode = EActiveEdgeMode.CollideOnlyWithActive;

	/// <summary>
	/// If colliding faces should be collected or only the collision point
	/// </summary>
	public ECollectFacesMode mCollectFacesMode = ECollectFacesMode.NoFaces;

	/// <summary>
	/// If objects are closer than this distance, they are considered to be colliding (used for GJK) (unit: meter)
	/// </summary>
	public float mCollisionTolerance = cDefaultCollisionTolerance;

	/// <summary>
	/// A factor that determines the accuracy of the penetration depth calculation. If the change of the squared distance is less than tolerance * current_penetration_depth^2 the algorithm will terminate. (unit: dimensionless)
	/// </summary>
	public float mPenetrationTolerance = cDefaultPenetrationTolerance;

	/// <summary>
	/// When mActiveEdgeMode is CollideOnlyWithActive a movement direction can be provided. When hitting an inactive edge, the system will select the triangle normal as penetration depth only if it impedes the movement less than with the calculated penetration depth.
	/// </summary>
	public Vec3 mActiveEdgeMovementDirection = Vec3.sZero();

	/// <summary>
	/// Implicit conversion to the flattened base CollideSettingsBase, a copy of the repeated fields
	/// </summary>
	public static implicit operator CollideSettingsBase(in ShapeCastSettings inValue)
	{
		return new CollideSettingsBase
		{
			mActiveEdgeMode = inValue.mActiveEdgeMode,
			mCollectFacesMode = inValue.mCollectFacesMode,
			mCollisionTolerance = inValue.mCollisionTolerance,
			mPenetrationTolerance = inValue.mPenetrationTolerance,
			mActiveEdgeMovementDirection = inValue.mActiveEdgeMovementDirection
		};
	}

	// Members of ShapeCastSettings

	/// <summary>
	/// Constructor with the default member values of the source
	/// </summary>
	public ShapeCastSettings()
	{
	}

	/// <summary>
	/// Set the backfacing mode for all shapes
	/// </summary>
	public void SetBackFaceMode(EBackFaceMode inMode)
	{
		mBackFaceModeTriangles = mBackFaceModeConvex = inMode;
	}

	/// <summary>
	/// When &gt; 0 the query shape is inflated by an extra convex radius, this makes it bigger in every direction by this margin. (unit: meter)
	/// </summary>
	public float mExtraConvexRadius = 0.0f;

	/// <summary>
	/// How backfacing triangles should be treated (should we report moving from back to front for triangle based shapes, e.g. for MeshShape/HeightFieldShape?)
	/// </summary>
	public EBackFaceMode mBackFaceModeTriangles = EBackFaceMode.IgnoreBackFaces;

	/// <summary>
	/// How backfacing convex objects should be treated (should we report starting inside an object and moving out?)
	/// </summary>
	public EBackFaceMode mBackFaceModeConvex = EBackFaceMode.IgnoreBackFaces;

	/// <summary>
	/// Indicates if we want to shrink the shape by the convex radius and then expand it again. This speeds up collision detection and gives a more accurate normal at the cost of a more 'rounded' shape.
	/// </summary>
	public bool mUseShrunkenShapeAndConvexRadius = false;

	/// <summary>
	/// When true, and the shape is intersecting at the beginning of the cast (fraction = 0) then this will calculate the deepest penetration point (costing additional CPU time)
	/// </summary>
	public bool mReturnDeepestPoint = false;
}

/// <summary>
/// Result of a shape cast test
/// </summary>
public struct ShapeCastResult
{
	// Members of CollideShapeResult

	/// <summary>
	/// Contact point on the surface of shape 1 (in world space or relative to base offset)
	/// </summary>
	public Vec3 mContactPointOn1;

	/// <summary>
	/// Contact point on the surface of shape 2 (in world space or relative to base offset). If the penetration depth is 0, this will be the same as mContactPointOn1.
	/// </summary>
	public Vec3 mContactPointOn2;

	/// <summary>
	/// Direction to move shape 2 out of collision along the shortest path (magnitude is meaningless, in world space). You can use -mPenetrationAxis.Normalized() as contact normal.
	/// </summary>
	public Vec3 mPenetrationAxis;

	/// <summary>
	/// Penetration depth (move shape 2 by this distance to resolve the collision). If CollideShapeSettings::mMaxSeparationDistance &gt; 0 this number can be negative to indicate that the objects are separated by -mPenetrationDepth. The contact points are the closest points in that case.
	/// </summary>
	public float mPenetrationDepth;

	/// <summary>
	/// Sub shape ID that identifies the face on shape 1
	/// </summary>
	public SubShapeID mSubShapeID1;

	/// <summary>
	/// Sub shape ID that identifies the face on shape 2
	/// </summary>
	public SubShapeID mSubShapeID2;

	/// <summary>
	/// BodyID to which shape 2 belongs to
	/// </summary>
	public BodyID mBodyID2;

	/// <summary>
	/// Colliding face on shape 1 (optional result, in world space or relative to base offset)
	/// </summary>
	public StaticArray<Vec3, 32> mShape1Face;

	/// <summary>
	/// Colliding face on shape 2 (optional result, in world space or relative to base offset)
	/// </summary>
	public StaticArray<Vec3, 32> mShape2Face;

	// using Face = StaticArray<Vec3, 32>;  (alias written at each use above)

	// Members of ShapeCastResult

	/// <summary>
	/// Default constructor
	/// </summary>
	public ShapeCastResult()
	{
	}

	/// <summary>
	/// Constructor
	/// @param inFraction Fraction at which the cast hit
	/// @param inContactPoint1 Contact point on shape 1
	/// @param inContactPoint2 Contact point on shape 2
	/// @param inContactNormalOrPenetrationDepth Contact normal pointing from shape 1 to 2 or penetration depth vector when the objects are penetrating (also from 1 to 2)
	/// @param inBackFaceHit If this hit was a back face hit
	/// @param inSubShapeID1 Sub shape id for shape 1
	/// @param inSubShapeID2 Sub shape id for shape 2
	/// @param inBodyID2 BodyID that was hit
	/// </summary>
	public ShapeCastResult(float inFraction, Vec3Arg inContactPoint1, Vec3Arg inContactPoint2, Vec3Arg inContactNormalOrPenetrationDepth, bool inBackFaceHit, in SubShapeID inSubShapeID1, in SubShapeID inSubShapeID2, in BodyID inBodyID2)
	{
		// Inlined from CollideShapeResult(inContactPoint1, inContactPoint2, inContactNormalOrPenetrationDepth, (inContactPoint2 - inContactPoint1).Length(), inSubShapeID1, inSubShapeID2, inBodyID2)
		mContactPointOn1 = inContactPoint1;
		mContactPointOn2 = inContactPoint2;
		mPenetrationAxis = inContactNormalOrPenetrationDepth;
		mPenetrationDepth = (inContactPoint2 - inContactPoint1).Length();
		mSubShapeID1 = inSubShapeID1;
		mSubShapeID2 = inSubShapeID2;
		mBodyID2 = inBodyID2;
		mFraction = inFraction;
		mIsBackFaceHit = inBackFaceHit;
	}

	/// <summary>
	/// Function required by the CollisionCollector. A smaller fraction is considered to be a 'better hit'. For rays/cast shapes we can just use the collision fraction. The fraction and penetration depth are combined in such a way that deeper hits at fraction 0 go first.
	/// </summary>
	public readonly float GetEarlyOutFraction()
	{
		return mFraction > 0.0f ? mFraction : -mPenetrationDepth;
	}

	/// <summary>
	/// Reverses the hit result, swapping contact point 1 with contact point 2 etc.
	/// @param inWorldSpaceCastDirection Direction of the shape cast in world space
	/// </summary>
	public readonly ShapeCastResult Reversed(Vec3Arg inWorldSpaceCastDirection)
	{
		// Calculate by how much to shift the contact points
		Vec3 delta = mFraction * inWorldSpaceCastDirection;

		ShapeCastResult result = new ShapeCastResult();
		result.mContactPointOn2 = mContactPointOn1 - delta;
		result.mContactPointOn1 = mContactPointOn2 - delta;
		result.mPenetrationAxis = -mPenetrationAxis;
		result.mPenetrationDepth = mPenetrationDepth;
		result.mSubShapeID2 = mSubShapeID1;
		result.mSubShapeID1 = mSubShapeID2;
		result.mBodyID2 = mBodyID2;
		result.mFraction = mFraction;
		result.mIsBackFaceHit = mIsBackFaceHit;

		result.mShape2Face.resize(mShape1Face.size());
		// PORT-TODO(type): Face::size_type is the size type of StaticArray<Vec3, 32>, which the brief does not map; int is a placeholder
		for (int i = 0; i < mShape1Face.size(); ++i)
			result.mShape2Face[i] = mShape1Face[i] - delta;

		result.mShape1Face.resize(mShape2Face.size());
		// PORT-TODO(type): Face::size_type is the size type of StaticArray<Vec3, 32>, which the brief does not map; int is a placeholder
		for (int i = 0; i < mShape2Face.size(); ++i)
			result.mShape1Face[i] = mShape2Face[i] - delta;

		return result;
	}

	/// <summary>
	/// This is the fraction where the shape hit the other shape: CenterOfMassOnHit = Start + value * (End - Start)
	/// </summary>
	public float mFraction;

	/// <summary>
	/// True if the shape was hit from the back side
	/// </summary>
	public bool mIsBackFaceHit;

	/// <summary>
	/// Implicit conversion to the flattened base CollideShapeResult, a copy of the repeated fields
	/// </summary>
	public static implicit operator CollideShapeResult(in ShapeCastResult inValue)
	{
		return new CollideShapeResult
		{
			mContactPointOn1 = inValue.mContactPointOn1,
			mContactPointOn2 = inValue.mContactPointOn2,
			mPenetrationAxis = inValue.mPenetrationAxis,
			mPenetrationDepth = inValue.mPenetrationDepth,
			mSubShapeID1 = inValue.mSubShapeID1,
			mSubShapeID2 = inValue.mSubShapeID2,
			mBodyID2 = inValue.mBodyID2,
			mShape1Face = inValue.mShape1Face,
			mShape2Face = inValue.mShape2Face
		};
	}
}
