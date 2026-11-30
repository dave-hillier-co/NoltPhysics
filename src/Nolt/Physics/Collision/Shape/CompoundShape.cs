// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Base class settings to construct a compound shape
/// </summary>
public abstract class CompoundShapeSettings : ShapeSettings
{
	// Constructor. Use AddShape to add the parts.

	/// <summary>
	/// Add a shape to the compound.
	/// </summary>
	public void AddShape(Vec3Arg position, QuatArg rotation, ShapeSettings inShape, uint32 userData = 0)
	{
		// Add shape
		SubShapeSettings shape = new();
		shape.mPosition = position;
		shape.mRotation = rotation;
		shape.mShape = inShape;
		shape.mUserData = userData;
		mSubShapes.Add(shape);
	}

	/// <summary>
	/// Add a shape to the compound. Variant that uses a concrete shape, which means this object cannot be serialized.
	/// </summary>
	public void AddShape(Vec3Arg position, QuatArg rotation, Shape inShape, uint32 userData = 0)
	{
		// Add shape
		SubShapeSettings shape = new();
		shape.mPosition = position;
		shape.mRotation = rotation;
		shape.mShapePtr = inShape;
		shape.mUserData = userData;
		mSubShapes.Add(shape);
	}

	public struct SubShapeSettings
	{
		/// <summary>
		/// Sub shape (either this or mShapePtr needs to be filled up)
		/// </summary>
		[Serialize(0)]
		public ShapeSettings mShape;

		/// <summary>
		/// Sub shape (either this or mShape needs to be filled up)
		/// </summary>
		public Shape mShapePtr;

		/// <summary>
		/// Position of the sub shape
		/// </summary>
		[Serialize(1)]
		public Vec3 mPosition;

		/// <summary>
		/// Rotation of the sub shape
		/// </summary>
		[Serialize(2)]
		public Quat mRotation;

		/// <summary>
		/// User data value (can be used by the application for any purpose).
		/// Note this value can be retrieved through GetSubShape(...).mUserData, not through GetSubShapeUserData(...) as that returns Shape::GetUserData() of the leaf shape.
		/// Use GetSubShapeIndexFromID get a shape index from a SubShapeID to pass to GetSubShape.
		/// </summary>
		[Serialize(3)]
		public uint32 mUserData;

		public SubShapeSettings()
		{
			mUserData = 0;
		}
	}

	// using SubShapes = Array<SubShapeSettings>;

	[Serialize(0)]
	public List<SubShapeSettings> mSubShapes = new();
}

/// <summary>
/// Base class for a compound shape
/// </summary>
public abstract partial class CompoundShape : Shape
{
	/// <summary>
	/// Constructor
	/// </summary>
	public CompoundShape(EShapeSubType subType) : base(EShapeType.Compound, subType) { }

	public CompoundShape(EShapeSubType subType, ShapeSettings settings, out Result<Shape> result) : base(EShapeType.Compound, subType, settings, out result) { }

	// See Shape::GetCenterOfMass
	public override Vec3 GetCenterOfMass() => mCenterOfMass;

	// See Shape::MustBeStatic
	public override bool MustBeStatic()
	{
		foreach (SubShape shape in mSubShapes)
			if (shape.mShape.MustBeStatic())
				return true;

		return false;
	}

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds() => mLocalBounds;

	// See Shape::GetSubShapeIDBitsRecursive
	public override uint GetSubShapeIDBitsRecursive()
	{
		// Add max of child bits to our bits
		uint child_bits = 0;
		foreach (SubShape shape in mSubShapes)
		{
			uint child_bits_b = shape.mShape.GetSubShapeIDBitsRecursive();
			child_bits = (child_bits < child_bits_b ? child_bits_b : child_bits);
		}
		return child_bits + GetSubShapeIDBits();
	}

	// See Shape::GetWorldSpaceBounds
	public override AABox GetWorldSpaceBounds(Mat44Arg centerOfMassTransform, Vec3Arg scale)
	{
		if (mSubShapes.Count == 0)
		{
			// If there are no sub-shapes, we must return an empty box to avoid overflows in the broadphase
			return new AABox(centerOfMassTransform.GetTranslation(), centerOfMassTransform.GetTranslation());
		}
		else if (mSubShapes.Count <= 10)
		{
			AABox bounds = new();
			// Port: iterates the list storage by reference, so there is no struct copy and no version check per sub shape
			foreach (ref readonly SubShape shape in CollectionsMarshal.AsSpan(mSubShapes))
			{
				Mat44 transform = centerOfMassTransform * shape.GetLocalTransformNoScale(scale);
				bounds.Encapsulate(shape.mShape.GetWorldSpaceBounds(transform, shape.TransformScale(scale)));
			}
			return bounds;
		}
		else
		{
			// If there are too many shapes, use the base class function (this will result in a slightly wider bounding box)
			return base.GetWorldSpaceBounds(centerOfMassTransform, scale);
		}
	}

	// using Shape::GetWorldSpaceBounds;

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() => mInnerRadius;

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		MassProperties p = new();

		// Calculate mass and inertia
		p.mMass = 0.0f;
		p.mInertia = Mat44.sZero();
		foreach (SubShape shape in mSubShapes)
		{
			// Rotate and translate inertia of child into place
			MassProperties child = shape.mShape.GetMassProperties();
			child.Rotate(Mat44.sRotation(shape.GetRotation()));
			child.Translate(shape.GetPositionCOM());

			// Accumulate mass and inertia
			p.mMass += child.mMass;
			p.mInertia += child.mInertia;
		}

		// Ensure that inertia is a 3x3 matrix, adding inertias causes the bottom right element to change
		p.mInertia.SetColumn4(3, new Vec4(0, 0, 0, 1));

		return p;
	}

	// See Shape::GetMaterial
	public override PhysicsMaterial GetMaterial(in SubShapeID subShapeID)
	{
		// Decode sub shape index
		SubShapeID remainder = new();
		uint32 index = GetSubShapeIndexFromID(subShapeID, out remainder);

		// Pass call on
		return mSubShapes[(int)index].mShape.GetMaterial(remainder);
	}

	// See Shape::GetLeafShape
	public override Shape? GetLeafShape(in SubShapeID subShapeID, out SubShapeID outRemainder)
	{
		// Decode sub shape index
		SubShapeID remainder = new();
		uint32 index = GetSubShapeIndexFromID(subShapeID, out remainder);
		if (index >= mSubShapes.Count)
		{
			// No longer valid index
			outRemainder = new SubShapeID();
			return null;
		}

		// Pass call on
		return mSubShapes[(int)index].mShape.GetLeafShape(remainder, out outRemainder);
	}

	// See Shape::GetSubShapeUserData
	public override uint64 GetSubShapeUserData(in SubShapeID subShapeID)
	{
		// Decode sub shape index
		SubShapeID remainder = new();
		uint32 index = GetSubShapeIndexFromID(subShapeID, out remainder);
		if (index >= mSubShapes.Count)
			return 0; // No longer valid index

		// Pass call on
		return mSubShapes[(int)index].mShape.GetSubShapeUserData(remainder);
	}

	// See Shape::GetSubShapeTransformedShape
	public override TransformedShape GetSubShapeTransformedShape(in SubShapeID subShapeID, Vec3Arg positionCOM, QuatArg inRotation, Vec3Arg inScale, out SubShapeID remainder)
	{
		// Get the sub shape
		SubShape sub_shape = mSubShapes[(int)GetSubShapeIndexFromID(subShapeID, out remainder)];

		// Calculate transform for sub shape
		Vec3 position = positionCOM + inRotation * (inScale * sub_shape.GetPositionCOM());
		Quat rotation = inRotation * sub_shape.GetRotation();
		Vec3 scale = sub_shape.TransformScale(inScale);

		// Return transformed shape
		TransformedShape ts = new((RVec3)position, rotation, sub_shape.mShape, new BodyID());
		ts.SetShapeScale(scale);
		return ts;
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID subShapeID, Vec3Arg localSurfacePosition)
	{
		// Decode sub shape index
		SubShapeID remainder = new();
		uint32 index = GetSubShapeIndexFromID(subShapeID, out remainder);

		// Transform surface position to local space and pass call on
		SubShape shape = mSubShapes[(int)index];
		Mat44 transform = Mat44.sInverseRotationTranslation(shape.GetRotation(), shape.GetPositionCOM());
		Vec3 normal = shape.mShape.GetSurfaceNormal(remainder, transform * localSurfacePosition);

		// Transform normal to this shape's space
		return transform.Multiply3x3Transposed(normal);
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID subShapeID, Vec3Arg direction, Vec3Arg scale, Mat44Arg centerOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> vertices)
	{
		// Decode sub shape index
		SubShapeID remainder = new();
		uint32 index = GetSubShapeIndexFromID(subShapeID, out remainder);

		// Apply transform and pass on to sub shape
		SubShape shape = mSubShapes[(int)index];
		Mat44 transform = shape.GetLocalTransformNoScale(scale);
		shape.mShape.GetSupportingFace(remainder, transform.Multiply3x3Transposed(direction), shape.TransformScale(scale), centerOfMassTransform * transform, ref vertices);
	}

	// See Shape::GetSubmergedVolume
	public override void GetSubmergedVolume(Mat44Arg centerOfMassTransform, Vec3Arg scale, in Plane surface, out float totalVolume, out float submergedVolume, out Vec3 centerOfBuoyancy
#if JPH_DEBUG_RENDERER
		, RVec3Arg baseOffset
#endif
	)
	{
		totalVolume = 0.0f;
		submergedVolume = 0.0f;
		centerOfBuoyancy = Vec3.sZero();

		foreach (SubShape shape in mSubShapes)
		{
			// Get center of mass transform of child
			Mat44 transform = centerOfMassTransform * shape.GetLocalTransformNoScale(scale);

			// Recurse to child
			float total_volume, submerged_volume;
			Vec3 center_of_buoyancy;
#if JPH_DEBUG_RENDERER
			shape.mShape.GetSubmergedVolume(transform, shape.TransformScale(scale), surface, out total_volume, out submerged_volume, out center_of_buoyancy, baseOffset);
#else
			shape.mShape.GetSubmergedVolume(transform, shape.TransformScale(scale), surface, out total_volume, out submerged_volume, out center_of_buoyancy);
#endif

			// Accumulate volumes
			totalVolume += total_volume;
			submergedVolume += submerged_volume;

			// The center of buoyancy is the weighted average of the center of buoyancy of our child shapes
			centerOfBuoyancy += submerged_volume * center_of_buoyancy;
		}

		if (submergedVolume > 0.0f)
			centerOfBuoyancy /= submergedVolume;

#if JPH_DEBUG_RENDERER
		// Draw center of buoyancy
		if (sDrawSubmergedVolumes)
			DebugRenderer.sInstance.DrawWireSphere(baseOffset + centerOfBuoyancy, 0.05f, Color.sRed, 1);
#endif // JPH_DEBUG_RENDERER
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale, ColorArg color, bool useMaterialColors, bool drawWireframe)
	{
		foreach (SubShape shape in mSubShapes)
		{
			Mat44 transform = shape.GetLocalTransformNoScale(scale);
			shape.mShape.Draw(renderer, centerOfMassTransform * transform, shape.TransformScale(scale), color, useMaterialColors, drawWireframe);
		}
	}

	// See Shape::DrawGetSupportFunction
	public override void DrawGetSupportFunction(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale, ColorArg color, bool drawSupportDirection)
	{
		foreach (SubShape shape in mSubShapes)
		{
			Mat44 transform = shape.GetLocalTransformNoScale(scale);
			shape.mShape.DrawGetSupportFunction(renderer, centerOfMassTransform * transform, shape.TransformScale(scale), color, drawSupportDirection);
		}
	}

	// See Shape::DrawGetSupportingFace
	public override void DrawGetSupportingFace(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale)
	{
		foreach (SubShape shape in mSubShapes)
		{
			Mat44 transform = shape.GetLocalTransformNoScale(scale);
			shape.mShape.DrawGetSupportingFace(renderer, centerOfMassTransform * transform, shape.TransformScale(scale));
		}
	}
#endif // JPH_DEBUG_RENDERER

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg centerOfMassTransform, Vec3Arg scale, in CollideSoftBodyVertexIterator vertices, uint numVertices, int collidingShapeIndex)
	{
		foreach (SubShape shape in mSubShapes)
		{
			Mat44 transform = shape.GetLocalTransformNoScale(scale);
			shape.mShape.CollideSoftBodyVertices(centerOfMassTransform * transform, shape.TransformScale(scale), vertices, numVertices, collidingShapeIndex);
		}
	}

	// See Shape::TransformShape
	public override void TransformShape(Mat44Arg centerOfMassTransform, TransformedShapeCollector collector)
	{
		foreach (SubShape shape in mSubShapes)
			shape.mShape.TransformShape(centerOfMassTransform * Mat44.sRotationTranslation(shape.GetRotation(), shape.GetPositionCOM()), collector);
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext context, in AABox box, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale) => JPH.Assert(false, "Cannot call on non-leaf shapes, use CollectTransformedShapes to collect the leaves first!");

	// See Shape::GetTrianglesNext
	public override int GetTrianglesNext(ref GetTrianglesContext context, int maxTrianglesRequested, Span<Float3> triangleVertices, Span<PhysicsMaterial> materials = default)
	{
		JPH.Assert(false, "Cannot call on non-leaf shapes, use CollectTransformedShapes to collect the leaves first!");
		return 0;
	}

	/// <summary>
	/// Get which sub shape's bounding boxes overlap with an axis aligned box
	/// @param inBox The axis aligned box to test against (relative to the center of mass of this shape)
	/// @param outSubShapeIndices Buffer where to place the indices of the sub shapes that intersect
	/// @param inMaxSubShapeIndices How many indices will fit in the buffer (normally you'd provide a buffer of GetNumSubShapes() indices)
	/// @return How many indices were placed in outSubShapeIndices
	/// </summary>
	public abstract int GetIntersectingSubShapes(in AABox box, Span<uint> subShapeIndices);

	/// <summary>
	/// Get which sub shape's bounding boxes overlap with an axis aligned box
	/// @param inBox The axis aligned box to test against (relative to the center of mass of this shape)
	/// @param outSubShapeIndices Buffer where to place the indices of the sub shapes that intersect
	/// @param inMaxSubShapeIndices How many indices will fit in the buffer (normally you'd provide a buffer of GetNumSubShapes() indices)
	/// @return How many indices were placed in outSubShapeIndices
	/// </summary>
	public abstract int GetIntersectingSubShapes(in OrientedBox box, Span<uint> subShapeIndices);

	public struct SubShape
	{
		/// <summary>
		/// Initialize sub shape from sub shape settings
		/// @param inSettings Settings object
		/// @param outResult Result object, only used in case of error
		/// @return True on success, false on failure
		/// </summary>
		public bool FromSettings(in CompoundShapeSettings.SubShapeSettings settings, out Result<Shape> result)
		{
			result = default;
			if (settings.mShapePtr != null)
			{
				// Use provided shape
				mShape = settings.mShapePtr;
			}
			else
			{
				// Create child shape
				Result<Shape> child_result = settings.mShape.Create();
				if (!child_result.IsValid())
				{
					result = child_result;
					return false;
				}
				mShape = child_result.Get();
			}

			// Copy user data
			mUserData = settings.mUserData;

			SetTransform(settings.mPosition, settings.mRotation, Vec3.sZero() /* Center of mass not yet calculated */);
			return true;
		}

		/// <summary>
		/// Update the transform of this sub shape
		/// @param inPosition New position
		/// @param inRotation New orientation
		/// @param inCenterOfMass The center of mass of the compound shape
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void SetTransform(Vec3Arg position, QuatArg rotation, Vec3Arg centerOfMass)
		{
			SetPositionCOM(position - centerOfMass + rotation * mShape.GetCenterOfMass());

			mIsRotationIdentity = rotation.IsClose(Quat.sIdentity()) || rotation.IsClose(-Quat.sIdentity());
			SetRotation(mIsRotationIdentity ? Quat.sIdentity() : rotation);
		}

		/// <summary>
		/// Get the local transform for this shape given the scale of the child shape
		/// The total transform of the child shape will be GetLocalTransformNoScale(inScale) * Mat44::sScaling(TransformScale(inScale))
		/// @param inScale The scale of the child shape (in local space of this shape)
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Mat44 GetLocalTransformNoScale(Vec3Arg scale)
		{
			JPH.Assert(IsValidScale(scale));
			return Mat44.sRotationTranslation(GetRotation(), scale * GetPositionCOM());
		}

		/// <summary>
		/// Test if inScale is valid for this sub shape
		/// </summary>
		public readonly bool IsValidScale(Vec3Arg scale)
		{
			// We can always handle uniform scale or identity rotations
			if (mIsRotationIdentity || ScaleHelpers.IsUniformScale(scale))
				return true;

			return ScaleHelpers.CanScaleBeRotated(GetRotation(), scale);
		}

		/// <summary>
		/// Transform the scale to the local space of the child shape
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec3 TransformScale(Vec3Arg scale)
		{
			// We don't need to transform uniform scale or if the rotation is identity
			if (mIsRotationIdentity || ScaleHelpers.IsUniformScale(scale))
				return scale;

			return ScaleHelpers.RotateScale(GetRotation(), scale);
		}

		/// <summary>
		/// Compress the center of mass position
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void SetPositionCOM(Vec3Arg positionCOM) => positionCOM.StoreFloat3(out mPositionCOM);

		/// <summary>
		/// Uncompress the center of mass position
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec3 GetPositionCOM() => Vec3.sLoadFloat3Unsafe(mPositionCOM);

		/// <summary>
		/// Compress the rotation
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void SetRotation(QuatArg rotation) => rotation.StoreFloat3(out mRotation);

		/// <summary>
		/// Uncompress the rotation
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Quat GetRotation() => mIsRotationIdentity ? Quat.sIdentity() : Quat.sLoadFloat3Unsafe(mRotation);

		/// <summary>
		/// Sub shape
		/// </summary>
		public Shape mShape;

		/// <summary>
		/// Note: Position of center of mass of sub shape!
		/// </summary>
		public Float3 mPositionCOM;

		/// <summary>
		/// Note: X, Y, Z of rotation quaternion - note we read 4 bytes beyond this so make sure there's something there
		/// </summary>
		public Float3 mRotation;

		/// <summary>
		/// User data value (put here because it falls in padding bytes)
		/// </summary>
		public uint32 mUserData;

		/// <summary>
		/// If mRotation is close to identity (put here because it falls in padding bytes)
		/// </summary>
		public bool mIsRotationIdentity;
		// 3 padding bytes left
	}

	// static_assert(sizeof(SubShape) == (sizeof(void *) == 8? 40 : 36), "Compiler added unexpected padding");

	// using SubShapes = Array<SubShape>;

	/// <summary>
	/// Access to the sub shapes of this compound
	/// </summary>
	public List<SubShape> GetSubShapes() => mSubShapes;

	/// <summary>
	/// Get the total number of sub shapes
	/// </summary>
	public uint GetNumSubShapes() => (uint)mSubShapes.Count;

	/// <summary>
	/// Access to a particular sub shape
	/// </summary>
	public ref readonly SubShape GetSubShape(uint idx) => ref CollectionsMarshal.AsSpan(mSubShapes)[(int)idx];

	/// <summary>
	/// Get the user data associated with a shape in this compound
	/// </summary>
	public uint32 GetCompoundUserData(uint idx) => mSubShapes[(int)idx].mUserData;

	/// <summary>
	/// Set the user data associated with a shape in this compound
	/// </summary>
	public void SetCompoundUserData(uint idx, uint32 userData)
	{
		ref SubShape shape = ref CollectionsMarshal.AsSpan(mSubShapes)[(int)idx];
		shape.mUserData = userData;
	}

	/// <summary>
	/// Check if a sub shape ID is still valid for this shape
	/// @param inSubShapeID Sub shape id that indicates the leaf shape relative to this shape
	/// @return True if the ID is valid, false if not
	/// </summary>
	public bool IsSubShapeIDValid(SubShapeID subShapeID)
	{
		SubShapeID remainder = new();
		return subShapeID.PopID(GetSubShapeIDBits(), out remainder) < mSubShapes.Count;
	}

	/// <summary>
	/// Convert SubShapeID to sub shape index
	/// @param inSubShapeID Sub shape id that indicates the leaf shape relative to this shape
	/// @param outRemainder This is the sub shape ID for the sub shape of the compound after popping off the index
	/// @return The index of the sub shape of this compound
	/// </summary>
	public uint32 GetSubShapeIndexFromID(SubShapeID subShapeID, out SubShapeID remainder)
	{
		uint32 idx = subShapeID.PopID(GetSubShapeIDBits(), out remainder);
		JPH.Assert(idx < mSubShapes.Count, "Invalid SubShapeID");
		return idx;
	}

	/// <summary>
	/// @brief Convert a sub shape index to a sub shape ID
	/// @param inIdx Index of the sub shape of this compound
	/// @param inParentSubShapeID Parent SubShapeID (describing the path to the compound shape)
	/// @return A sub shape ID creator that contains the full path to the sub shape with index inIdx
	/// </summary>
	public SubShapeIDCreator GetSubShapeIDFromIndex(int idx, in SubShapeIDCreator parentSubShapeID) => parentSubShapeID.PushID((uint)idx, GetSubShapeIDBits());

	// See Shape
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(mCenterOfMass);
		stream.Write(mLocalBounds.mMin);
		stream.Write(mLocalBounds.mMax);
		stream.Write(mInnerRadius);

		// Write sub shapes
		stream.Write(mSubShapes, (in SubShape element, StreamOut s) =>
		{
			s.Write(element.mUserData);
			s.Write(element.mPositionCOM);
			s.Write(element.mRotation);
		});
	}

	public override void SaveSubShapeState(ShapeList subShapes)
	{
		subShapes.Clear();
		subShapes.EnsureCapacity(mSubShapes.Count);
		foreach (SubShape shape in mSubShapes)
			subShapes.Add(shape.mShape);
	}

	public override void RestoreSubShapeState(ReadOnlySpan<ShapeRefC> subShapes)
	{
		JPH.Assert(mSubShapes.Count == subShapes.Length);
		for (uint i = 0; i < subShapes.Length; ++i)
		{
			ref SubShape shape = ref CollectionsMarshal.AsSpan(mSubShapes)[(int)i];
			shape.mShape = subShapes[(int)i];
		}
	}

	// See Shape::GetStatsRecursive
	public override Stats GetStatsRecursive(ref HashSet<Shape> visitedShapes)
	{
		// Get own stats
		Stats stats = base.GetStatsRecursive(ref visitedShapes);

		// Add child stats
		foreach (SubShape shape in mSubShapes)
		{
			Stats child_stats = shape.mShape.GetStatsRecursive(ref visitedShapes);
			stats.mSizeBytes += child_stats.mSizeBytes;
			stats.mNumTriangles += child_stats.mNumTriangles;
		}

		return stats;
	}

	// See Shape::GetVolume
	public override float GetVolume()
	{
		float volume = 0.0f;
		foreach (SubShape shape in mSubShapes)
			volume += shape.mShape.GetVolume();
		return volume;
	}

	// See Shape::IsValidScale
	public override bool IsValidScale(Vec3Arg scale)
	{
		if (!base.IsValidScale(scale))
			return false;

		foreach (SubShape shape in mSubShapes)
		{
			// Test if the scale is non-uniform and the shape is rotated
			if (!shape.IsValidScale(scale))
				return false;

			// Test the child shape
			if (!shape.mShape.IsValidScale(shape.TransformScale(scale)))
				return false;
		}

		return true;
	}

	// See Shape::MakeScaleValid
	public override Vec3 MakeScaleValid(Vec3Arg inScale)
	{
		Vec3 scale = ScaleHelpers.MakeNonZeroScale(inScale);
		if (IsValidScale(scale))
			return scale;

		Vec3 abs_uniform_scale = ScaleHelpers.MakeUniformScale(scale.Abs());
		Vec3 uniform_scale = scale.GetSign() * abs_uniform_scale;
		if (IsValidScale(uniform_scale))
			return uniform_scale;

		return Sign(scale.GetX()) * abs_uniform_scale;
	}

	// Register shape functions with the registry
	public static unsafe void sRegister()
	{
		foreach (EShapeSubType s1 in sCompoundSubShapeTypes)
			foreach (EShapeSubType s2 in sAllSubShapeTypes)
				CollisionDispatch.sRegisterCastShape(s1, s2, &sCastCompoundVsShape);
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mCenterOfMass);
		stream.Read(ref mLocalBounds.mMin);
		stream.Read(ref mLocalBounds.mMax);
		stream.Read(ref mInnerRadius);

		// Read sub shapes
		stream.Read(mSubShapes, (StreamIn s, ref SubShape element) =>
		{
			s.Read(ref element.mUserData);
			s.Read(ref element.mPositionCOM);
			s.Read(ref element.mRotation);
			element.mIsRotationIdentity = element.mRotation == new Float3(0, 0, 0);
		});
	}

	// Visitors for collision detection
	// struct CastRayVisitor;
	// struct CastRayVisitorCollector;
	// struct CollidePointVisitor;
	// struct CastShapeVisitor;
	// struct CollectTransformedShapesVisitor;
	// struct CollideCompoundVsShapeVisitor;
	// struct CollideShapeVsCompoundVisitor;
	// template <class BoxType> struct GetIntersectingSubShapesVisitor;

	/// <summary>
	/// Determine amount of bits needed to encode sub shape id
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	protected uint GetSubShapeIDBits()
	{
		// Ensure we have enough bits to encode our shape [0, n - 1]
		uint32 n = (uint32)mSubShapes.Count - 1;
		return 32 - CountLeadingZeros(n);
	}

	/// <summary>
	/// Determine the inner radius of this shape
	/// </summary>
	protected void CalculateInnerRadius()
	{
		mInnerRadius = FLT_MAX;
		foreach (SubShape s in mSubShapes)
			{
				float inner_radius_b = s.mShape.GetInnerRadius();
				mInnerRadius = (inner_radius_b < mInnerRadius ? inner_radius_b : mInnerRadius);
			}
	}

	/// <summary>
	/// Center of mass of the compound
	/// </summary>
	protected Vec3 mCenterOfMass = Vec3.sZero();

	protected AABox mLocalBounds = new(Vec3.sZero(), Vec3.sZero());

	protected List<SubShape> mSubShapes = new();

	/// <summary>
	/// Smallest radius of GetInnerRadius() of child shapes
	/// </summary>
	protected float mInnerRadius = FLT_MAX;

	// Helper functions called by CollisionDispatch
	private static void sCastCompoundVsShape(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		// Fetch compound shape from cast shape
		JPH.Assert(shapeCast.mShape.GetType() == EShapeType.Compound);
		CompoundShape compound = JPH.sStaticCast<CompoundShape>(shapeCast.mShape);

		// Number of sub shapes
		int n = (int)compound.mSubShapes.Count;

		// Determine amount of bits for sub shape
		uint sub_shape_bits = compound.GetSubShapeIDBits();

		// Recurse to sub shapes
		for (int i = 0; i < n; ++i)
		{
			SubShape shape = compound.mSubShapes[i];

			// Create ID for sub shape
			SubShapeIDCreator shape1_sub_shape_id = subShapeIDCreator1.PushID((uint)i, sub_shape_bits);

			// Transform the shape cast and update the shape
			Mat44 transform = shapeCast.mCenterOfMassStart * shape.GetLocalTransformNoScale(shapeCast.mScale);
			Vec3 scale = shape.TransformScale(shapeCast.mScale);
			ShapeCast shape_cast = new(shape.mShape, scale, transform, shapeCast.mDirection);

			CollisionDispatch.sCastShapeVsShapeLocalSpace(shape_cast, shapeCastSettings, inShape, inScale, shapeFilter, centerOfMassTransform2, shape1_sub_shape_id, subShapeIDCreator2, collector);

			if (collector.ShouldEarlyOut())
				break;
		}
	}
}
