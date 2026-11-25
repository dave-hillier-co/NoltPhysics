// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// using CastRayCollector = CollisionCollector<RayCastResult, CollisionCollectorTraitsCastRay>;
// using CastShapeCollector = CollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>;
// using CollidePointCollector = CollisionCollector<CollidePointResult, CollisionCollectorTraitsCollidePoint>;
// using CollideShapeCollector = CollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>;
// using TransformedShapeCollector = CollisionCollector<TransformedShape, CollisionCollectorTraitsCollideShape>;

// using ShapeRefC = RefConst<Shape>;
// using ShapeList = Array<ShapeRefC>;
// using PhysicsMaterialRefC = RefConst<PhysicsMaterial>;
// using PhysicsMaterialList = Array<PhysicsMaterialRefC>;

/// <summary>
/// Shapes are categorized in groups, each shape can return which group it belongs to through its Shape::GetType function.
/// </summary>
public enum EShapeType : uint8
{
	/// <summary>
	/// Used by ConvexShape, all shapes that use the generic convex vs convex collision detection system (box, sphere, capsule, tapered capsule, cylinder, triangle)
	/// </summary>
	Convex,
	/// <summary>Used by CompoundShape</summary>
	Compound,
	/// <summary>Used by DecoratedShape</summary>
	Decorated,
	/// <summary>Used by MeshShape</summary>
	Mesh,
	/// <summary>Used by HeightFieldShape</summary>
	HeightField,
	/// <summary>Used by SoftBodyShape</summary>
	SoftBody,

	// User defined shapes
	User1,
	User2,
	User3,
	User4,

	/// <summary>Used by PlaneShape</summary>
	Plane,
	/// <summary>Used by EmptyShape</summary>
	Empty,
}

/// <summary>This enumerates all shape types, each shape can return its type through Shape::GetSubType</summary>
public enum EShapeSubType : uint8
{
	// Convex shapes
	Sphere,
	Box,
	Triangle,
	Capsule,
	TaperedCapsule,
	Cylinder,
	ConvexHull,

	// Compound shapes
	StaticCompound,
	MutableCompound,

	// Decorated shapes
	RotatedTranslated,
	Scaled,
	OffsetCenterOfMass,

	// Other shapes
	Mesh,
	HeightField,
	SoftBody,

	// User defined shapes
	User1,
	User2,
	User3,
	User4,
	User5,
	User6,
	User7,
	User8,

	// User defined convex shapes
	UserConvex1,
	UserConvex2,
	UserConvex3,
	UserConvex4,
	UserConvex5,
	UserConvex6,
	UserConvex7,
	UserConvex8,

	// Other shapes
	Plane,
	TaperedCylinder,
	Empty,
}

public static partial class JPH
{
	// Sets of shape sub types
	public static readonly EShapeSubType[] sAllSubShapeTypes = [ EShapeSubType.Sphere, EShapeSubType.Box, EShapeSubType.Triangle, EShapeSubType.Capsule, EShapeSubType.TaperedCapsule, EShapeSubType.Cylinder, EShapeSubType.ConvexHull, EShapeSubType.StaticCompound, EShapeSubType.MutableCompound, EShapeSubType.RotatedTranslated, EShapeSubType.Scaled, EShapeSubType.OffsetCenterOfMass, EShapeSubType.Mesh, EShapeSubType.HeightField, EShapeSubType.SoftBody, EShapeSubType.User1, EShapeSubType.User2, EShapeSubType.User3, EShapeSubType.User4, EShapeSubType.User5, EShapeSubType.User6, EShapeSubType.User7, EShapeSubType.User8, EShapeSubType.UserConvex1, EShapeSubType.UserConvex2, EShapeSubType.UserConvex3, EShapeSubType.UserConvex4, EShapeSubType.UserConvex5, EShapeSubType.UserConvex6, EShapeSubType.UserConvex7, EShapeSubType.UserConvex8, EShapeSubType.Plane, EShapeSubType.TaperedCylinder, EShapeSubType.Empty ];
	public static readonly EShapeSubType[] sConvexSubShapeTypes = [ EShapeSubType.Sphere, EShapeSubType.Box, EShapeSubType.Triangle, EShapeSubType.Capsule, EShapeSubType.TaperedCapsule, EShapeSubType.Cylinder, EShapeSubType.ConvexHull, EShapeSubType.TaperedCylinder, EShapeSubType.UserConvex1, EShapeSubType.UserConvex2, EShapeSubType.UserConvex3, EShapeSubType.UserConvex4, EShapeSubType.UserConvex5, EShapeSubType.UserConvex6, EShapeSubType.UserConvex7, EShapeSubType.UserConvex8 ];
	public static readonly EShapeSubType[] sCompoundSubShapeTypes = [ EShapeSubType.StaticCompound, EShapeSubType.MutableCompound ];
	public static readonly EShapeSubType[] sDecoratorSubShapeTypes = [ EShapeSubType.RotatedTranslated, EShapeSubType.Scaled, EShapeSubType.OffsetCenterOfMass ];

	/// <summary>How many shape types we support</summary>
	public static readonly uint NumSubShapeTypes = (uint)sAllSubShapeTypes.Length;

	/// <summary>Names of sub shape types</summary>
	public static readonly string[] sSubShapeTypeNames = [ "Sphere", "Box", "Triangle", "Capsule", "TaperedCapsule", "Cylinder", "ConvexHull", "StaticCompound", "MutableCompound", "RotatedTranslated", "Scaled", "OffsetCenterOfMass", "Mesh", "HeightField", "SoftBody", "User1", "User2", "User3", "User4", "User5", "User6", "User7", "User8", "UserConvex1", "UserConvex2", "UserConvex3", "UserConvex4", "UserConvex5", "UserConvex6", "UserConvex7", "UserConvex8", "Plane", "TaperedCylinder", "Empty" ];
	// static_assert(std::size(sSubShapeTypeNames) == NumSubShapeTypes);
}

/// <summary>
/// Class that can construct shapes and that is serializable using the ObjectStream system.
/// Can be used to store shape data in 'uncooked' form (i.e. in a form that is still human readable and authorable).
/// Once the shape has been created using the Create() function, the data will be moved into the Shape class
/// in a form that is optimized for collision detection. After this, the ShapeSettings object is no longer needed
/// and can be destroyed. Each shape class has a derived class of the ShapeSettings object to store shape specific
/// data.
/// </summary>
public abstract class ShapeSettings : SerializableObject
{
	// using ShapeResult = Result<Ref<Shape>>;

	/// <summary>
	/// Create a shape according to the settings specified by this object.
	/// </summary>
	public abstract Result<Shape> Create();

	/// <summary>
	/// When creating a shape, the result is cached so that calling Create() again will return the same shape.
	/// If you make changes to the ShapeSettings you need to call this function to clear the cached result to allow Create() to build a new shape.
	/// </summary>
	public void ClearCachedResult()
	{
		mCachedResult.Clear();
	}

	/// <summary>User data (to be used freely by the application)</summary>
	[Serialize(0)]
	public uint64 mUserData = 0;

	protected Result<Shape> mCachedResult;
}

/// <summary>Function table for functions on shapes</summary>
public class ShapeFunctions
{
	/// <summary>Construct a shape</summary>
	// PORT-TODO(other): mConstruct is a function pointer returning Shape; no convention covers function pointers, Func<Shape> is used as the closest form
	public Func<Shape> mConstruct = null;

	/// <summary>Color of the shape when drawing</summary>
	public Color mColor = Color.sBlack;

	/// <summary>Get an entry in the registry for a particular sub type</summary>
	public static ref ShapeFunctions sGet(EShapeSubType inSubType)
	{
		return ref sRegistry[(int)inSubType];
	}

	// PORT-TODO(other): C array of class kind; C++ default-constructs each element, but these elements are null until constructed
	private static ShapeFunctions[] sRegistry = new ShapeFunctions[JPH.NumSubShapeTypes];
}

/// <summary>
/// Base class for all shapes (collision volume of a body). Defines a virtual interface for collision detection.
/// </summary>
public abstract class Shape
{
	// using ShapeResult = ShapeSettings::ShapeResult;

	/// <summary>Constructor</summary>
	public Shape(EShapeType inType, EShapeSubType inSubType)
	{
		mShapeType = inType;
		mShapeSubType = inSubType;
	}

	public Shape(EShapeType inType, EShapeSubType inSubType, ShapeSettings inSettings, out Result<Shape> outResult)
	{
		outResult = default;
		mUserData = inSettings.mUserData;
		mShapeType = inType;
		mShapeSubType = inSubType;
	}

	/// <summary>Get type</summary>
	public EShapeType GetType()
	{
		return mShapeType;
	}

	public EShapeSubType GetSubType()
	{
		return mShapeSubType;
	}

	/// <summary>User data (to be used freely by the application)</summary>
	public uint64 GetUserData()
	{
		return mUserData;
	}

	public void SetUserData(uint64 inUserData)
	{
		mUserData = inUserData;
	}

	/// <summary>Check if this shape can only be used to create a static body or if it can also be dynamic/kinematic</summary>
	public virtual bool MustBeStatic()
	{
		return false;
	}

	/// <summary>All shapes are centered around their center of mass. This function returns the center of mass position that needs to be applied to transform the shape to where it was created.</summary>
	public virtual Vec3 GetCenterOfMass()
	{
		return Vec3.sZero();
	}

	/// <summary>Get local bounding box including convex radius, this box is centered around the center of mass rather than the world transform</summary>
	public abstract AABox GetLocalBounds();

	/// <summary>Get the max number of sub shape ID bits that are needed to be able to address any leaf shape in this shape. Used mainly for checking that it is smaller or equal than SubShapeID::MaxBits.</summary>
	public abstract uint GetSubShapeIDBitsRecursive();

	/// <summary>
	/// Get world space bounds including convex radius.
	/// This shape is scaled by inScale in local space first.
	/// This function can be overridden to return a closer fitting world space bounding box, by default it will just transform what GetLocalBounds() returns.
	/// </summary>
	public virtual AABox GetWorldSpaceBounds(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale)
	{
		return GetLocalBounds().Scaled(inScale).Transformed(inCenterOfMassTransform);
	}

	/// <summary>Get world space bounds including convex radius.</summary>
	public AABox GetWorldSpaceBounds(DMat44Arg inCenterOfMassTransform, Vec3Arg inScale)
	{
		// Use single precision version using the rotation only
		AABox bounds = GetWorldSpaceBounds(inCenterOfMassTransform.GetRotation(), inScale);

		// Apply translation
		bounds.Translate(inCenterOfMassTransform.GetTranslation());

		return bounds;
	}

	/// <summary>
	/// Returns the radius of the biggest sphere that fits entirely in the shape. In case this shape consists of multiple sub shapes, it returns the smallest sphere of the parts.
	/// This can be used as a measure of how far the shape can be moved without risking going through geometry.
	/// </summary>
	public abstract float GetInnerRadius();

	/// <summary>Calculate the mass and inertia of this shape</summary>
	public abstract MassProperties GetMassProperties();

	/// <summary>
	/// Get the leaf shape for a particular sub shape ID.
	/// @param inSubShapeID The full sub shape ID that indicates the path to the leaf shape
	/// @param outRemainder What remains of the sub shape ID after removing the path to the leaf shape (could e.g. refer to a triangle within a MeshShape)
	/// @return The shape or null if the sub shape ID is invalid
	/// </summary>
	public virtual Shape GetLeafShape(in SubShapeID inSubShapeID, out SubShapeID outRemainder)
	{
		outRemainder = inSubShapeID;
		return this;
	}

	/// <summary>Get the material assigned to a particular sub shape ID</summary>
	public abstract PhysicsMaterial GetMaterial(in SubShapeID inSubShapeID);

	/// <summary>
	/// Get the surface normal of a particular sub shape ID and point on surface (all vectors are relative to center of mass for this shape).
	/// Note: When you have a CollideShapeResult or ShapeCastResult you should use -mPenetrationAxis.Normalized() as contact normal as GetSurfaceNormal will only return face normals (and not vertex or edge normals).
	/// </summary>
	public abstract Vec3 GetSurfaceNormal(in SubShapeID inSubShapeID, Vec3Arg inLocalSurfacePosition);

	// Type definition for a supporting face
	// using SupportingFace = StaticArray<Vec3, 32>;

	/// <summary>
	/// Get the vertices of the face that faces inDirection the most (includes any convex radius). Note that this function can only return faces of
	/// convex shapes or triangles, which is why a sub shape ID to get to that leaf must be provided.
	/// @param inSubShapeID Sub shape ID of target shape
	/// @param inDirection Direction that the face should be facing (in local space to this shape)
	/// @param inCenterOfMassTransform Transform to transform outVertices with
	/// @param inScale Scale in local space of the shape (scales relative to its center of mass)
	/// @param outVertices Resulting face. The returned face can be empty if the shape doesn't have polygons to return (e.g. because it's a sphere). The face will be returned in world space.
	/// </summary>
	public virtual void GetSupportingFace(in SubShapeID inSubShapeID, Vec3Arg inDirection, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform, out StaticArray_32<Vec3> outVertices)
	{
		outVertices = default;
		/* Nothing */
	}

	/// <summary>Get the user data of a particular sub shape ID. Corresponds with the value stored in Shape::GetUserData of the leaf shape pointed to by inSubShapeID.</summary>
	public virtual uint64 GetSubShapeUserData(in SubShapeID inSubShapeID)
	{
		return mUserData;
	}

	/// <summary>
	/// Get the direct child sub shape and its transform for a sub shape ID.
	/// @param inSubShapeID Sub shape ID that indicates the path to the leaf shape
	/// @param inPositionCOM The position of the center of mass of this shape
	/// @param inRotation The orientation of this shape
	/// @param inScale Scale in local space of the shape (scales relative to its center of mass)
	/// @param outRemainder The remainder of the sub shape ID after removing the sub shape
	/// @return Direct child sub shape and its transform, note that the body ID and sub shape ID will be invalid
	/// </summary>
	public virtual TransformedShape GetSubShapeTransformedShape(in SubShapeID inSubShapeID, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale, out SubShapeID outRemainder)
	{
		// We have reached the leaf shape so there is no remainder
		outRemainder = new SubShapeID();

		// Just return the transformed shape for this shape
		TransformedShape ts = new TransformedShape((RVec3)inPositionCOM, inRotation, this, new BodyID());
		ts.SetShapeScale(inScale);
		return ts;
	}

	/// <summary>
	/// Gets the properties needed to do buoyancy calculations for a body using this shape
	/// @param inCenterOfMassTransform Transform that takes this shape (centered around center of mass) to world space (or a desired other space)
	/// @param inScale Scale in local space of the shape (scales relative to its center of mass)
	/// @param inSurface The surface plane of the liquid relative to inCenterOfMassTransform
	/// @param outTotalVolume On return this contains the total volume of the shape
	/// @param outSubmergedVolume On return this contains the submerged volume of the shape
	/// @param outCenterOfBuoyancy On return this contains the world space center of mass of the submerged volume
	#if JPH_DEBUG_RENDERER
	/// @param inBaseOffset The offset to transform inCenterOfMassTransform to world space (in double precision mode this can be used to shift the whole operation closer to the origin). Only used for debug drawing.
	#endif
	/// </summary>
	public abstract void GetSubmergedVolume(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in Plane inSurface, out float outTotalVolume, out float outSubmergedVolume, out Vec3 outCenterOfBuoyancy
#if JPH_DEBUG_RENDERER // Not using JPH_IF_DEBUG_RENDERER for Doxygen
		, RVec3Arg inBaseOffset
#endif
		);

#if JPH_DEBUG_RENDERER
	/// <summary>Draw the shape at a particular location with a particular color (debugging purposes)</summary>
	public abstract void Draw(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inUseMaterialColors, bool inDrawWireframe);

	/// <summary>Draw the results of the GetSupportFunction with the convex radius added back on to show any errors introduced by this process (only relevant for convex shapes)</summary>
	public virtual void DrawGetSupportFunction(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inDrawSupportDirection)
	{
		/* Only implemented for convex shapes */
	}

	/// <summary>Draw the results of the GetSupportingFace function to show any errors introduced by this process (only relevant for convex shapes)</summary>
	public virtual void DrawGetSupportingFace(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale)
	{
		/* Only implemented for convex shapes */
	}
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// Cast a ray against this shape, returns true if it finds a hit closer than ioHit.mFraction and updates that fraction. Otherwise ioHit is left untouched and the function returns false.
	/// Note that the ray should be relative to the center of mass of this shape (i.e. subtract Shape::GetCenterOfMass() from RayCast::mOrigin if you want to cast against the shape in the space it was created).
	/// Convex objects will be treated as solid (meaning if the ray starts inside, you'll get a hit fraction of 0) and back face hits against triangles are returned.
	/// If you want the surface normal of the hit use GetSurfaceNormal(ioHit.mSubShapeID2, inRay.GetPointOnRay(ioHit.mFraction)).
	/// </summary>
	public abstract bool CastRay(in RayCast inRay, in SubShapeIDCreator inSubShapeIDCreator, ref RayCastResult ioHit);

	/// <summary>
	/// Cast a ray against this shape. Allows returning multiple hits through ioCollector. Note that this version is more flexible but also slightly slower than the CastRay function that returns only a single hit.
	/// If you want the surface normal of the hit use GetSurfaceNormal(collected sub shape ID, inRay.GetPointOnRay(collected faction)).
	/// </summary>
	// PORT-TODO(other): default argument { } for a class kind; C# needs a constant default, so null is used and must be replaced by a ShapeFilter at the call
	public abstract void CastRay(in RayCast inRay, in RayCastSettings inRayCastSettings, in SubShapeIDCreator inSubShapeIDCreator, ref CastRayCollector ioCollector, ShapeFilter inShapeFilter = null);

	/// <summary>
	/// Check if inPoint is inside this shape. For this tests all shapes are treated as if they were solid.
	/// Note that inPoint should be relative to the center of mass of this shape (i.e. subtract Shape::GetCenterOfMass() from inPoint if you want to test against the shape in the space it was created).
	/// For a mesh shape, this test will only provide sensible information if the mesh is a closed manifold.
	/// For each shape that collides, ioCollector will receive a hit.
	/// </summary>
	// PORT-TODO(other): default argument { } for a class kind; C# needs a constant default, so null is used and must be replaced by a ShapeFilter at the call
	public abstract void CollidePoint(Vec3Arg inPoint, in SubShapeIDCreator inSubShapeIDCreator, ref CollidePointCollector ioCollector, ShapeFilter inShapeFilter = null);

	/// <summary>
	/// Collides all vertices of a soft body with this shape and updates SoftBodyVertex::mCollisionPlane, SoftBodyVertex::mCollidingShapeIndex and SoftBodyVertex::mLargestPenetration if a collision with more penetration was found.
	/// @param inCenterOfMassTransform Center of mass transform for this shape relative to the vertices.
	/// @param inScale Scale in local space of the shape (scales relative to its center of mass)
	/// @param inVertices The vertices of the soft body
	/// @param inNumVertices The number of vertices in inVertices
	/// @param inCollidingShapeIndex Value to store in CollideSoftBodyVertexIterator::mCollidingShapeIndex when a collision was found
	/// </summary>
	public abstract void CollideSoftBodyVertices(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in CollideSoftBodyVertexIterator inVertices, uint inNumVertices, int inCollidingShapeIndex);

	/// <summary>
	/// Collect the leaf transformed shapes of all leaf shapes of this shape.
	/// inBox is the world space axis aligned box which leaf shapes should collide with.
	/// inPositionCOM/inRotation/inScale describes the transform of this shape.
	/// inSubShapeIDCreator represents the current sub shape ID of this shape.
	/// </summary>
	public virtual void CollectTransformedShapes(in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale, in SubShapeIDCreator inSubShapeIDCreator, ref TransformedShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		TransformedShape ts = new TransformedShape((RVec3)inPositionCOM, inRotation, this, TransformedShape.sGetBodyID(ioCollector.GetContext()), inSubShapeIDCreator);
		ts.SetShapeScale(inScale);
		ioCollector.AddHit(ts);
	}

	/// <summary>
	/// Transforms this shape and all of its children with inTransform, resulting shape(s) are passed to ioCollector.
	/// Note that not all shapes support all transforms (especially true for scaling), the resulting shape will try to match the transform as accurately as possible.
	/// @param inCenterOfMassTransform The transform (rotation, translation, scale) that the center of mass of the shape should get
	/// @param ioCollector The transformed shapes will be passed to this collector
	/// </summary>
	public virtual void TransformShape(Mat44Arg inCenterOfMassTransform, ref TransformedShapeCollector ioCollector)
	{
		Vec3 scale;
		Mat44 transform = inCenterOfMassTransform.Decompose(scale);
		TransformedShape ts = new TransformedShape((RVec3)transform.GetTranslation(), transform.GetQuaternion(), this, new BodyID(), new SubShapeIDCreator());
		ts.SetShapeScale(MakeScaleValid(scale));
		ioCollector.AddHit(ts);
	}

	private class ScaleShape_Collector : TransformedShapeCollector
	{
		public override void AddHit(in TransformedShape inResult)
		{
			mShapes.Add(inResult);
		}

		public List<TransformedShape> mShapes = new List<TransformedShape>();
	}

	/// <summary>
	/// Scale this shape. Note that not all shapes support all scales, this will return a shape that matches the scale as accurately as possible. See Shape::IsValidScale for more information.
	/// @param inScale The scale to use for this shape (note: this scale is applied to the entire shape in the space it was created, most other functions apply the scale in the space of the leaf shapes and from the center of mass!)
	/// </summary>
	public Result<Shape> ScaleShape(Vec3Arg inScale)
	{
		Vec3 unit_scale = Vec3.sOne();

		if (inScale.IsNearZero())
		{
			Result<Shape> result = new Result<Shape>();
			result.SetError("Can't use zero scale!");
			return result;
		}

		// First test if we can just wrap this shape in a scaled shape
		if (IsValidScale(inScale))
		{
			// Test if the scale is near unit
			Result<Shape> result = new Result<Shape>();
			if (inScale.IsClose(unit_scale))
				result.Set(this);
			else
				result.Set(new ScaledShape(this, inScale));
			return result;
		}

		// Collect the leaf shapes and their transforms
		ScaleShape_Collector collector = new ScaleShape_Collector();
		TransformShape(Mat44.sScale(inScale) * Mat44.sTranslation(GetCenterOfMass()), ref collector);

		// Construct a compound shape
		StaticCompoundShapeSettings compound = new StaticCompoundShapeSettings();
		compound.mSubShapes.EnsureCapacity(collector.mShapes.Count);
		foreach (TransformedShape ts in collector.mShapes)
		{
			Shape shape = ts.mShape;

			// Construct a scaled shape if scale is not unit
			Vec3 scale = ts.GetShapeScale();
			if (!scale.IsClose(unit_scale))
				shape = new ScaledShape(shape, scale);

			// Add the shape
			compound.AddShape((Vec3)ts.mShapePositionCOM - ts.mShapeRotation * shape.GetCenterOfMass(), ts.mShapeRotation, shape);
		}

		return compound.Create();
	}

	/// <summary>An opaque buffer that holds shape specific information during GetTrianglesStart/Next.</summary>
	public struct GetTrianglesContext
	{
		[System.Runtime.CompilerServices.InlineArray(4288)]
		public struct mData_Array
		{
			private uint8 mElement0;
		}

		public mData_Array mData;
	}

	/// <summary>This is the minimum amount of triangles that should be requested through GetTrianglesNext.</summary>
	public const int cGetTrianglesMinTrianglesRequested = 32;

	/// <summary>
	/// To start iterating over triangles, call this function first.
	/// ioContext is a temporary buffer and should remain untouched until the last call to GetTrianglesNext.
	/// inBox is the world space bounding in which you want to get the triangles.
	/// inPositionCOM/inRotation/inScale describes the transform of this shape.
	/// To get the actual triangles call GetTrianglesNext.
	/// </summary>
	public abstract void GetTrianglesStart(ref GetTrianglesContext ioContext, in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale);

	/// <summary>
	/// Call this repeatedly to get all triangles in the box.
	/// outTriangleVertices should be large enough to hold 3 * inMaxTriangleRequested entries.
	/// outMaterials (if it is not null) should contain inMaxTrianglesRequested entries.
	/// The function returns the amount of triangles that it found (which will be less than or equal to inMaxTrianglesRequested), or 0 if there are no more triangles.
	/// Note that the function can return a value &lt; inMaxTrianglesRequested and still have more triangles to process (triangles can be returned in blocks).
	/// Note that the function may return triangles outside of the requested box, only coarse culling is performed on the returned triangles.
	/// </summary>
	// PORT-TODO(other): outTriangleVertices is a pointer with a count that precedes it, so the count is kept; outMaterials is a pointer to pointer with a null default, no convention covers it
	public abstract int GetTrianglesNext(ref GetTrianglesContext ioContext, int inMaxTrianglesRequested, Span<Float3> outTriangleVertices, PhysicsMaterial[] outMaterials = null);

	// @name Binary serialization of the shape. Note that this saves the 'cooked' shape in a format which will not be backwards compatible for newer library versions.
	// In this case you need to recreate the shape from the ShapeSettings object and save it again. The user is expected to call SaveBinaryState followed by SaveMaterialState and SaveSubShapeState.
	// The stream should be stored as is and the material and shape list should be saved using the applications own serialization system (e.g. by assigning an ID to each pointer).
	// When restoring data, call sRestoreFromBinaryState to get the shape and then call RestoreMaterialState and RestoreSubShapeState to restore the pointers to the external objects.
	// Alternatively you can use SaveWithChildren and sRestoreWithChildren to save and restore the shape and all its child shapes and materials in a single stream.
	// @{

	/// <summary>Saves the contents of the shape in binary form to inStream.</summary>
	public virtual void SaveBinaryState(StreamOut inStream)
	{
		inStream.Write(mShapeSubType);
		inStream.Write(mUserData);
	}

	/// <summary>Creates a Shape of the correct type and restores its contents from the binary stream inStream.</summary>
	public static Result<Shape> sRestoreFromBinaryState(StreamIn inStream)
	{
		Result<Shape> result = new Result<Shape>();

		// Read the type of the shape
		EShapeSubType shape_sub_type;
		inStream.Read(shape_sub_type);
		if (inStream.IsEOF() || inStream.IsFailed())
		{
			result.SetError("Failed to read type id");
			return result;
		}

		// Construct and read the data of the shape
		Shape shape = ShapeFunctions.sGet(shape_sub_type).mConstruct();
		shape.RestoreBinaryState(inStream);
		if (inStream.IsEOF() || inStream.IsFailed())
		{
			result.SetError("Failed to restore shape");
			return result;
		}

		result.Set(shape);
		return result;
	}

	/// <summary>Outputs the material references that this shape has to outMaterials.</summary>
	public virtual void SaveMaterialState(PhysicsMaterialList outMaterials)
	{
		/* By default do nothing */
	}

	/// <summary>Restore the material references after calling sRestoreFromBinaryState. Note that the exact same materials need to be provided in the same order as returned by SaveMaterialState.</summary>
	public virtual void RestoreMaterialState(ReadOnlySpan<PhysicsMaterial> inMaterials)
	{
		JPH.Assert(inMaterials.Length == 0);
	}

	/// <summary>Outputs the shape references that this shape has to outSubShapes.</summary>
	public virtual void SaveSubShapeState(ShapeList outSubShapes)
	{
		/* By default do nothing */
	}

	/// <summary>Restore the shape references after calling sRestoreFromBinaryState. Note that the exact same shapes need to be provided in the same order as returned by SaveSubShapeState.</summary>
	public virtual void RestoreSubShapeState(ReadOnlySpan<Shape> inSubShapes)
	{
		JPH.Assert(inSubShapes.Length == 0);
	}

	// using ShapeToIDMap = StreamUtils::ObjectToIDMap<Shape>;
	// using IDToShapeMap = StreamUtils::IDToObjectMap<Shape>;
	// using MaterialToIDMap = StreamUtils::ObjectToIDMap<PhysicsMaterial>;
	// using IDToMaterialMap = StreamUtils::IDToObjectMap<PhysicsMaterial>;

	/// <summary>
	/// Save this shape, all its children and its materials. Pass in an empty map in ioShapeMap / ioMaterialMap or reuse the same map while saving multiple shapes to the same stream in order to avoid writing duplicates.
	/// </summary>
	public void SaveWithChildren(StreamOut inStream, ref Dictionary<Shape, uint32> ioShapeMap, ref Dictionary<PhysicsMaterial, uint32> ioMaterialMap)
	{
		if (!ioShapeMap.TryGetValue(this, out uint shape_id_iter))
		{
			// Write shape ID of this shape
			uint32 shape_id = (uint32)ioShapeMap.Count;
			CollectionsMarshal.GetValueRefOrAddDefault(ioShapeMap, this, out _) = shape_id;
			inStream.Write(shape_id);

			// Write the shape itself
			SaveBinaryState(inStream);

			// Write the ID's of all sub shapes
			ShapeList sub_shapes = new ShapeList();
			SaveSubShapeState(sub_shapes);
			inStream.Write((uint32)sub_shapes.Count);
			foreach (Shape shape in sub_shapes)
			{
				if (shape == null)
					inStream.Write(~(uint32)0);
				else
					shape.SaveWithChildren(inStream, ref ioShapeMap, ref ioMaterialMap);
			}

			// Write the materials
			PhysicsMaterialList materials = new PhysicsMaterialList();
			SaveMaterialState(materials);
			StreamUtils.SaveObjectArray(inStream, ref materials, ioMaterialMap);
		}
		else
		{
			// Known shape, just write the ID
			inStream.Write(shape_id_iter);
		}
	}

	/// <summary>
	/// Restore a shape, all its children and materials. Pass in an empty map in ioShapeMap / ioMaterialMap or reuse the same map while reading multiple shapes from the same stream in order to restore duplicates.
	/// </summary>
	public static Result<Shape> sRestoreWithChildren(StreamIn inStream, ref List<Shape> ioShapeMap, ref List<PhysicsMaterial> ioMaterialMap)
	{
		Result<Shape> result = new Result<Shape>();

		// Read ID of this shape
		uint32 shape_id;
		inStream.Read(shape_id);
		if (inStream.IsEOF() || inStream.IsFailed())
		{
			result.SetError("Failed to read shape id");
			return result;
		}

		// Check nullptr shape
		if (shape_id == ~(uint32)0)
		{
			result.Set(null);
			return result;
		}

		// Check if we already read this shape
		if (shape_id < (uint32)ioShapeMap.Count)
		{
			result.Set(ioShapeMap[(int)shape_id]);
			return result;
		}

		// Read the shape
		result = sRestoreFromBinaryState(inStream);
		if (result.HasError())
			return result;
		JPH.Assert((uint32)ioShapeMap.Count == shape_id); // Assert that this is the next ID in the map
		ioShapeMap.Add(result.Get());

		// Read the sub shapes
		uint32 len;
		inStream.Read(len);
		if (inStream.IsEOF() || inStream.IsFailed())
		{
			result.SetError("Failed to read stream");
			return result;
		}
		ShapeList sub_shapes = new ShapeList();
		sub_shapes.EnsureCapacity((int)len);
		for (size_t i = 0; i < len; ++i)
		{
			Result<Shape> sub_shape_result = sRestoreWithChildren(inStream, ref ioShapeMap, ref ioMaterialMap);
			if (sub_shape_result.HasError())
				return sub_shape_result;
			sub_shapes.Add(sub_shape_result.Get());
		}
		result.Get().RestoreSubShapeState(CollectionsMarshal.AsSpan(sub_shapes));

		// Read the materials
		Result<PhysicsMaterialList> mlresult = StreamUtils.RestoreObjectArray(inStream, ioMaterialMap);
		if (mlresult.HasError())
		{
			result.SetError(mlresult.GetError());
			return result;
		}
		PhysicsMaterialList materials = mlresult.Get();
		result.Get().RestoreMaterialState(CollectionsMarshal.AsSpan(materials));

		return result;
	}

	// @}

	/// <summary>Class that holds information about the shape that can be used for logging / data collection purposes</summary>
	public struct Stats
	{
		public Stats(size_t inSizeBytes, uint inNumTriangles)
		{
			mSizeBytes = inSizeBytes;
			mNumTriangles = inNumTriangles;
		}

		/// <summary>Amount of memory used by this shape (size in bytes)</summary>
		public size_t mSizeBytes;

		/// <summary>Number of triangles in this shape (when applicable)</summary>
		public uint mNumTriangles;
	}

	/// <summary>Get stats of this shape. Use for logging / data collection purposes only. Does not add values from child shapes, use GetStatsRecursive for this.</summary>
	public abstract Stats GetStats();

	// using VisitedShapes = UnorderedSet<const Shape *>;

	/// <summary>
	/// Get the combined stats of this shape and its children.
	/// @param ioVisitedShapes is used to track which shapes have already been visited, to avoid calculating the wrong memory size.
	/// </summary>
	public virtual Stats GetStatsRecursive(ref HashSet<Shape> ioVisitedShapes)
	{
		Stats stats = GetStats();

		// If shape is already visited, don't count its size again
		if (!ioVisitedShapes.Add(this))
			stats.mSizeBytes = 0;

		return stats;
	}

	/// <summary>Volume of this shape (m^3). Note that for compound shapes the volume may be incorrect since child shapes can overlap which is not accounted for.</summary>
	public abstract float GetVolume();

	/// <summary>
	/// Test if inScale is a valid scale for this shape. Some shapes can only be scaled uniformly, compound shapes cannot handle shapes
	/// being rotated and scaled (this would cause shearing), scale can never be zero. When the scale is invalid, the function will return false.
	///
	/// Here's a list of supported scales:
	/// * SphereShape: Scale must be uniform (signs of scale are ignored).
	/// * BoxShape: Any scale supported (signs of scale are ignored).
	/// * TriangleShape: Any scale supported when convex radius is zero, otherwise only uniform scale supported.
	/// * CapsuleShape: Scale must be uniform (signs of scale are ignored).
	/// * TaperedCapsuleShape: Scale must be uniform (sign of Y scale can be used to flip the capsule).
	/// * CylinderShape: Scale must be uniform in XZ plane, Y can scale independently (signs of scale are ignored).
	/// * RotatedTranslatedShape: Scale must not cause shear in the child shape.
	/// * CompoundShape: Scale must not cause shear in any of the child shapes.
	/// </summary>
	public virtual bool IsValidScale(Vec3Arg inScale)
	{
		return !ScaleHelpers.IsZeroScale(inScale);
	}

	/// <summary>
	/// This function will make sure that if you wrap this shape in a ScaledShape that the scale is valid.
	/// Note that this involves discarding components of the scale that are invalid, so the resulting scaled shape may be different than the requested scale.
	/// Compare the return value of this function with the scale you passed in to detect major inconsistencies and possibly warn the user.
	/// @param inScale Local space scale for this shape.
	/// @return Scale that can be used to wrap this shape in a ScaledShape. IsValidScale will return true for this scale.
	/// </summary>
	public virtual Vec3 MakeScaleValid(Vec3Arg inScale)
	{
		return ScaleHelpers.MakeNonZeroScale(inScale);
	}

#if JPH_DEBUG_RENDERER
	/// <summary>Debug helper which draws the intersection between water and the shapes, the center of buoyancy and the submerged volume</summary>
	public static bool sDrawSubmergedVolumes = false;
#endif // JPH_DEBUG_RENDERER

	/// <summary>This function should not be called directly, it is used by sRestoreFromBinaryState.</summary>
	protected virtual void RestoreBinaryState(StreamIn inStream)
	{
		// Type hash read by sRestoreFromBinaryState
		inStream.Read(mUserData);
	}

	private class sCollidePointUsingRayCast_HitCountCollector : CastRayCollector
	{
		public override void AddHit(in RayCastResult inResult)
		{
			// Store the last sub shape ID so that we can provide something to our outer hit collector
			mSubShapeID = inResult.mSubShapeID2;

			++mHitCount;
		}

		public int mHitCount = 0;
		public SubShapeID mSubShapeID = new SubShapeID();
	}

	/// <summary>A fallback version of CollidePoint that uses a ray cast and counts the number of hits to determine if the point is inside the shape. Odd number of hits means inside, even number of hits means outside.</summary>
	protected static void sCollidePointUsingRayCast(Shape inShape, Vec3Arg inPoint, in SubShapeIDCreator inSubShapeIDCreator, ref CollidePointCollector ioCollector, ShapeFilter inShapeFilter)
	{
		// First test if we're inside our bounding box
		AABox bounds = inShape.GetLocalBounds();
		if (bounds.Contains(inPoint))
		{
			sCollidePointUsingRayCast_HitCountCollector collector = new sCollidePointUsingRayCast_HitCountCollector();

			// Configure the raycast
			RayCastSettings settings = new RayCastSettings();
			settings.SetBackFaceMode(EBackFaceMode.CollideWithBackFaces);

			// Cast a ray that's 10% longer than the height of our bounding box
			inShape.CastRay(new RayCast(inPoint, 1.1f * bounds.GetSize().GetY() * Vec3.sAxisY()), settings, inSubShapeIDCreator, ref collector, inShapeFilter);

			// Odd amount of hits means inside
			if ((collector.mHitCount & 1) == 1)
				ioCollector.AddHit(new CollidePointResult(TransformedShape.sGetBodyID(ioCollector.GetContext()), collector.mSubShapeID));
		}
	}

	private uint64 mUserData = 0;
	private EShapeType mShapeType;
	private EShapeSubType mShapeSubType;
}
