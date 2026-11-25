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
	public void AddShape(Vec3Arg inPosition, QuatArg inRotation, ShapeSettings inShape, uint32 inUserData = 0)
	{
		// Add shape
		SubShapeSettings shape = new SubShapeSettings();
		shape.mPosition = inPosition;
		shape.mRotation = inRotation;
		shape.mShape = inShape;
		shape.mUserData = inUserData;
		mSubShapes.Add(shape);
	}

	/// <summary>
	/// Add a shape to the compound. Variant that uses a concrete shape, which means this object cannot be serialized.
	/// </summary>
	public void AddShape(Vec3Arg inPosition, QuatArg inRotation, Shape inShape, uint32 inUserData = 0)
	{
		// Add shape
		SubShapeSettings shape = new SubShapeSettings();
		shape.mPosition = inPosition;
		shape.mRotation = inRotation;
		shape.mShapePtr = inShape;
		shape.mUserData = inUserData;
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
	public List<SubShapeSettings> mSubShapes = new List<SubShapeSettings>();
}

/// <summary>
/// Base class for a compound shape
/// </summary>
public abstract class CompoundShape : Shape
{
	/// <summary>
	/// Constructor
	/// </summary>
	public CompoundShape(EShapeSubType inSubType) : base(EShapeType.Compound, inSubType) { }

	public CompoundShape(EShapeSubType inSubType, ShapeSettings inSettings, out ShapeResult outResult) : base(EShapeType.Compound, inSubType, inSettings, outResult) { }

	// See Shape::GetCenterOfMass
	public override Vec3 GetCenterOfMass() { return mCenterOfMass; }

	// See Shape::MustBeStatic
	public override bool MustBeStatic()
	{
		foreach (SubShape shape in mSubShapes)
			if (shape.mShape.MustBeStatic())
				return true;

		return false;
	}

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds() { return mLocalBounds; }

	// See Shape::GetSubShapeIDBitsRecursive
	public override uint GetSubShapeIDBitsRecursive()
	{
		// Add max of child bits to our bits
		uint child_bits = 0;
		foreach (SubShape shape in mSubShapes)
			child_bits = max(child_bits, shape.mShape.GetSubShapeIDBitsRecursive());
		return child_bits + GetSubShapeIDBits();
	}

	// See Shape::GetWorldSpaceBounds
	public override AABox GetWorldSpaceBounds(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale)
	{
		if (mSubShapes.Count == 0)
		{
			// If there are no sub-shapes, we must return an empty box to avoid overflows in the broadphase
			return new AABox(inCenterOfMassTransform.GetTranslation(), inCenterOfMassTransform.GetTranslation());
		}
		else if (mSubShapes.Count <= 10)
		{
			AABox bounds = new AABox();
			foreach (SubShape shape in mSubShapes)
			{
				Mat44 transform = inCenterOfMassTransform * shape.GetLocalTransformNoScale(inScale);
				bounds.Encapsulate(shape.mShape.GetWorldSpaceBounds(transform, shape.TransformScale(inScale)));
			}
			return bounds;
		}
		else
		{
			// If there are too many shapes, use the base class function (this will result in a slightly wider bounding box)
			return base.GetWorldSpaceBounds(inCenterOfMassTransform, inScale);
		}
	}

	// using Shape::GetWorldSpaceBounds;

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() { return mInnerRadius; }

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		MassProperties p = new MassProperties();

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
	public override PhysicsMaterial GetMaterial(in SubShapeID inSubShapeID)
	{
		// Decode sub shape index
		SubShapeID remainder = new SubShapeID();
		uint32 index = GetSubShapeIndexFromID(inSubShapeID, out remainder);

		// Pass call on
		return mSubShapes[(int)index].mShape.GetMaterial(remainder);
	}

	// See Shape::GetLeafShape
	public override Shape? GetLeafShape(in SubShapeID inSubShapeID, out SubShapeID outRemainder)
	{
		// Decode sub shape index
		SubShapeID remainder = new SubShapeID();
		uint32 index = GetSubShapeIndexFromID(inSubShapeID, out remainder);
		if (index >= mSubShapes.Count)
		{
			// No longer valid index
			outRemainder = new SubShapeID();
			return null;
		}

		// Pass call on
		return mSubShapes[(int)index].mShape.GetLeafShape(remainder, outRemainder);
	}

	// See Shape::GetSubShapeUserData
	public override uint64 GetSubShapeUserData(in SubShapeID inSubShapeID)
	{
		// Decode sub shape index
		SubShapeID remainder = new SubShapeID();
		uint32 index = GetSubShapeIndexFromID(inSubShapeID, out remainder);
		if (index >= mSubShapes.Count)
			return 0; // No longer valid index

		// Pass call on
		return mSubShapes[(int)index].mShape.GetSubShapeUserData(remainder);
	}

	// See Shape::GetSubShapeTransformedShape
	public override TransformedShape GetSubShapeTransformedShape(in SubShapeID inSubShapeID, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale, out SubShapeID outRemainder)
	{
		// Get the sub shape
		SubShape sub_shape = mSubShapes[(int)GetSubShapeIndexFromID(inSubShapeID, out outRemainder)];

		// Calculate transform for sub shape
		Vec3 position = inPositionCOM + inRotation * (inScale * sub_shape.GetPositionCOM());
		Quat rotation = inRotation * sub_shape.GetRotation();
		Vec3 scale = sub_shape.TransformScale(inScale);

		// Return transformed shape
		TransformedShape ts = new TransformedShape((RVec3)position, rotation, sub_shape.mShape, new BodyID());
		ts.SetShapeScale(scale);
		return ts;
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID inSubShapeID, Vec3Arg inLocalSurfacePosition)
	{
		// Decode sub shape index
		SubShapeID remainder = new SubShapeID();
		uint32 index = GetSubShapeIndexFromID(inSubShapeID, out remainder);

		// Transform surface position to local space and pass call on
		SubShape shape = mSubShapes[(int)index];
		Mat44 transform = Mat44.sInverseRotationTranslation(shape.GetRotation(), shape.GetPositionCOM());
		Vec3 normal = shape.mShape.GetSurfaceNormal(remainder, transform * inLocalSurfacePosition);

		// Transform normal to this shape's space
		return transform.Multiply3x3Transposed(normal);
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID inSubShapeID, Vec3Arg inDirection, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform, out SupportingFace outVertices)
	{
		// Decode sub shape index
		SubShapeID remainder = new SubShapeID();
		uint32 index = GetSubShapeIndexFromID(inSubShapeID, out remainder);

		// Apply transform and pass on to sub shape
		SubShape shape = mSubShapes[(int)index];
		Mat44 transform = shape.GetLocalTransformNoScale(inScale);
		shape.mShape.GetSupportingFace(remainder, transform.Multiply3x3Transposed(inDirection), shape.TransformScale(inScale), inCenterOfMassTransform * transform, outVertices);
	}

	// See Shape::GetSubmergedVolume
	public override void GetSubmergedVolume(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in Plane inSurface, out float outTotalVolume, out float outSubmergedVolume, out Vec3 outCenterOfBuoyancy
#if JPH_DEBUG_RENDERER
		, RVec3Arg inBaseOffset
#endif
	)
	{
		outTotalVolume = 0.0f;
		outSubmergedVolume = 0.0f;
		outCenterOfBuoyancy = Vec3.sZero();

		foreach (SubShape shape in mSubShapes)
		{
			// Get center of mass transform of child
			Mat44 transform = inCenterOfMassTransform * shape.GetLocalTransformNoScale(inScale);

			// Recurse to child
			float total_volume, submerged_volume;
			Vec3 center_of_buoyancy;
#if JPH_DEBUG_RENDERER
			shape.mShape.GetSubmergedVolume(transform, shape.TransformScale(inScale), inSurface, total_volume, submerged_volume, center_of_buoyancy, inBaseOffset);
#else
			shape.mShape.GetSubmergedVolume(transform, shape.TransformScale(inScale), inSurface, total_volume, submerged_volume, center_of_buoyancy);
#endif

			// Accumulate volumes
			outTotalVolume += total_volume;
			outSubmergedVolume += submerged_volume;

			// The center of buoyancy is the weighted average of the center of buoyancy of our child shapes
			outCenterOfBuoyancy += submerged_volume * center_of_buoyancy;
		}

		if (outSubmergedVolume > 0.0f)
			outCenterOfBuoyancy /= outSubmergedVolume;

#if JPH_DEBUG_RENDERER
		// Draw center of buoyancy
		if (sDrawSubmergedVolumes)
			DebugRenderer.sInstance.DrawWireSphere(inBaseOffset + outCenterOfBuoyancy, 0.05f, Color.sRed, 1);
#endif // JPH_DEBUG_RENDERER
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inUseMaterialColors, bool inDrawWireframe)
	{
		foreach (SubShape shape in mSubShapes)
		{
			Mat44 transform = shape.GetLocalTransformNoScale(inScale);
			shape.mShape.Draw(inRenderer, inCenterOfMassTransform * transform, shape.TransformScale(inScale), inColor, inUseMaterialColors, inDrawWireframe);
		}
	}

	// See Shape::DrawGetSupportFunction
	public override void DrawGetSupportFunction(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inDrawSupportDirection)
	{
		foreach (SubShape shape in mSubShapes)
		{
			Mat44 transform = shape.GetLocalTransformNoScale(inScale);
			shape.mShape.DrawGetSupportFunction(inRenderer, inCenterOfMassTransform * transform, shape.TransformScale(inScale), inColor, inDrawSupportDirection);
		}
	}

	// See Shape::DrawGetSupportingFace
	public override void DrawGetSupportingFace(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale)
	{
		foreach (SubShape shape in mSubShapes)
		{
			Mat44 transform = shape.GetLocalTransformNoScale(inScale);
			shape.mShape.DrawGetSupportingFace(inRenderer, inCenterOfMassTransform * transform, shape.TransformScale(inScale));
		}
	}
#endif // JPH_DEBUG_RENDERER

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in CollideSoftBodyVertexIterator inVertices, uint inNumVertices, int inCollidingShapeIndex)
	{
		foreach (SubShape shape in mSubShapes)
		{
			Mat44 transform = shape.GetLocalTransformNoScale(inScale);
			shape.mShape.CollideSoftBodyVertices(inCenterOfMassTransform * transform, shape.TransformScale(inScale), inVertices, inNumVertices, inCollidingShapeIndex);
		}
	}

	// See Shape::TransformShape
	public override void TransformShape(Mat44Arg inCenterOfMassTransform, ref TransformedShapeCollector ioCollector)
	{
		foreach (SubShape shape in mSubShapes)
			shape.mShape.TransformShape(inCenterOfMassTransform * Mat44.sRotationTranslation(shape.GetRotation(), shape.GetPositionCOM()), ioCollector);
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext ioContext, in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale)
	{
		JPH.Assert(false, "Cannot call on non-leaf shapes, use CollectTransformedShapes to collect the leaves first!");
	}

	// See Shape::GetTrianglesNext
	// PORT-TODO(type): Float3 * outTriangleVertices and const PhysicsMaterial ** outMaterials have no count in the signature and the body does not use them, so one object or a span is not determined
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int inMaxTrianglesRequested, Span<Float3> outTriangleVertices, PhysicsMaterial[]? outMaterials = null)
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
	public abstract int GetIntersectingSubShapes(in AABox inBox, Span<uint> outSubShapeIndices);

	/// <summary>
	/// Get which sub shape's bounding boxes overlap with an axis aligned box
	/// @param inBox The axis aligned box to test against (relative to the center of mass of this shape)
	/// @param outSubShapeIndices Buffer where to place the indices of the sub shapes that intersect
	/// @param inMaxSubShapeIndices How many indices will fit in the buffer (normally you'd provide a buffer of GetNumSubShapes() indices)
	/// @return How many indices were placed in outSubShapeIndices
	/// </summary>
	public abstract int GetIntersectingSubShapes(in OrientedBox inBox, Span<uint> outSubShapeIndices);

	public struct SubShape
	{
		/// <summary>
		/// Initialize sub shape from sub shape settings
		/// @param inSettings Settings object
		/// @param outResult Result object, only used in case of error
		/// @return True on success, false on failure
		/// </summary>
		public bool FromSettings(in CompoundShapeSettings.SubShapeSettings inSettings, out ShapeResult outResult)
		{
			outResult = default;
			if (inSettings.mShapePtr != null)
			{
				// Use provided shape
				mShape = inSettings.mShapePtr;
			}
			else
			{
				// Create child shape
				ShapeResult child_result = inSettings.mShape.Create();
				if (!child_result.IsValid())
				{
					outResult = child_result;
					return false;
				}
				mShape = child_result.Get();
			}

			// Copy user data
			mUserData = inSettings.mUserData;

			SetTransform(inSettings.mPosition, inSettings.mRotation, Vec3.sZero() /* Center of mass not yet calculated */);
			return true;
		}

		/// <summary>
		/// Update the transform of this sub shape
		/// @param inPosition New position
		/// @param inRotation New orientation
		/// @param inCenterOfMass The center of mass of the compound shape
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void SetTransform(Vec3Arg inPosition, QuatArg inRotation, Vec3Arg inCenterOfMass)
		{
			SetPositionCOM(inPosition - inCenterOfMass + inRotation * mShape.GetCenterOfMass());

			mIsRotationIdentity = inRotation.IsClose(Quat.sIdentity()) || inRotation.IsClose(-Quat.sIdentity());
			SetRotation(mIsRotationIdentity ? Quat.sIdentity() : inRotation);
		}

		/// <summary>
		/// Get the local transform for this shape given the scale of the child shape
		/// The total transform of the child shape will be GetLocalTransformNoScale(inScale) * Mat44::sScaling(TransformScale(inScale))
		/// @param inScale The scale of the child shape (in local space of this shape)
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Mat44 GetLocalTransformNoScale(Vec3Arg inScale)
		{
			JPH.Assert(IsValidScale(inScale));
			return Mat44.sRotationTranslation(GetRotation(), inScale * GetPositionCOM());
		}

		/// <summary>
		/// Test if inScale is valid for this sub shape
		/// </summary>
		public readonly bool IsValidScale(Vec3Arg inScale)
		{
			// We can always handle uniform scale or identity rotations
			if (mIsRotationIdentity || ScaleHelpers.IsUniformScale(inScale))
				return true;

			return ScaleHelpers.CanScaleBeRotated(GetRotation(), inScale);
		}

		/// <summary>
		/// Transform the scale to the local space of the child shape
		/// </summary>
		public readonly Vec3 TransformScale(Vec3Arg inScale)
		{
			// We don't need to transform uniform scale or if the rotation is identity
			if (mIsRotationIdentity || ScaleHelpers.IsUniformScale(inScale))
				return inScale;

			return ScaleHelpers.RotateScale(GetRotation(), inScale);
		}

		/// <summary>
		/// Compress the center of mass position
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void SetPositionCOM(Vec3Arg inPositionCOM)
		{
			inPositionCOM.StoreFloat3(mPositionCOM);
		}

		/// <summary>
		/// Uncompress the center of mass position
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec3 GetPositionCOM()
		{
			return Vec3.sLoadFloat3Unsafe(mPositionCOM);
		}

		/// <summary>
		/// Compress the rotation
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void SetRotation(QuatArg inRotation)
		{
			inRotation.StoreFloat3(mRotation);
		}

		/// <summary>
		/// Uncompress the rotation
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Quat GetRotation()
		{
			return mIsRotationIdentity ? Quat.sIdentity() : Quat.sLoadFloat3Unsafe(mRotation);
		}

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
	public List<SubShape> GetSubShapes() { return mSubShapes; }

	/// <summary>
	/// Get the total number of sub shapes
	/// </summary>
	public uint GetNumSubShapes() { return (uint)mSubShapes.Count; }

	/// <summary>
	/// Access to a particular sub shape
	/// </summary>
	public ref readonly SubShape GetSubShape(uint inIdx) { return ref CollectionsMarshal.AsSpan(mSubShapes)[(int)inIdx]; }

	/// <summary>
	/// Get the user data associated with a shape in this compound
	/// </summary>
	public uint32 GetCompoundUserData(uint inIdx) { return mSubShapes[(int)inIdx].mUserData; }

	/// <summary>
	/// Set the user data associated with a shape in this compound
	/// </summary>
	public void SetCompoundUserData(uint inIdx, uint32 inUserData)
	{
		ref SubShape shape = ref CollectionsMarshal.AsSpan(mSubShapes)[(int)inIdx];
		shape.mUserData = inUserData;
	}

	/// <summary>
	/// Check if a sub shape ID is still valid for this shape
	/// @param inSubShapeID Sub shape id that indicates the leaf shape relative to this shape
	/// @return True if the ID is valid, false if not
	/// </summary>
	public bool IsSubShapeIDValid(SubShapeID inSubShapeID)
	{
		SubShapeID remainder = new SubShapeID();
		return inSubShapeID.PopID(GetSubShapeIDBits(), remainder) < mSubShapes.Count;
	}

	/// <summary>
	/// Convert SubShapeID to sub shape index
	/// @param inSubShapeID Sub shape id that indicates the leaf shape relative to this shape
	/// @param outRemainder This is the sub shape ID for the sub shape of the compound after popping off the index
	/// @return The index of the sub shape of this compound
	/// </summary>
	public uint32 GetSubShapeIndexFromID(SubShapeID inSubShapeID, out SubShapeID outRemainder)
	{
		uint32 idx = inSubShapeID.PopID(GetSubShapeIDBits(), outRemainder);
		JPH.Assert(idx < mSubShapes.Count, "Invalid SubShapeID");
		return idx;
	}

	/// <summary>
	/// @brief Convert a sub shape index to a sub shape ID
	/// @param inIdx Index of the sub shape of this compound
	/// @param inParentSubShapeID Parent SubShapeID (describing the path to the compound shape)
	/// @return A sub shape ID creator that contains the full path to the sub shape with index inIdx
	/// </summary>
	public SubShapeIDCreator GetSubShapeIDFromIndex(int inIdx, in SubShapeIDCreator inParentSubShapeID)
	{
		return inParentSubShapeID.PushID(inIdx, GetSubShapeIDBits());
	}

	// See Shape
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		inStream.Write(mCenterOfMass);
		inStream.Write(mLocalBounds.mMin);
		inStream.Write(mLocalBounds.mMax);
		inStream.Write(mInnerRadius);

		// Write sub shapes
		inStream.Write(mSubShapes, (in SubShape inElement, StreamOut inS) =>
		{
			inS.Write(inElement.mUserData);
			inS.Write(inElement.mPositionCOM);
			inS.Write(inElement.mRotation);
		});
	}

	public override void SaveSubShapeState(ref ShapeList outSubShapes)
	{
		outSubShapes.Clear();
		outSubShapes.EnsureCapacity(mSubShapes.Count);
		foreach (SubShape shape in mSubShapes)
			outSubShapes.Add(shape.mShape);
	}

	public override void RestoreSubShapeState(ReadOnlySpan<ShapeRefC> inSubShapes)
	{
		JPH.Assert(mSubShapes.Count == inSubShapes.Length);
		for (uint i = 0; i < inSubShapes.Length; ++i)
		{
			ref SubShape shape = ref CollectionsMarshal.AsSpan(mSubShapes)[(int)i];
			shape.mShape = inSubShapes[(int)i];
		}
	}

	// See Shape::GetStatsRecursive
	public override Stats GetStatsRecursive(ref VisitedShapes ioVisitedShapes)
	{
		// Get own stats
		Stats stats = base.GetStatsRecursive(ioVisitedShapes);

		// Add child stats
		foreach (SubShape shape in mSubShapes)
		{
			Stats child_stats = shape.mShape.GetStatsRecursive(ioVisitedShapes);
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
	public override bool IsValidScale(Vec3Arg inScale)
	{
		if (!base.IsValidScale(inScale))
			return false;

		foreach (SubShape shape in mSubShapes)
		{
			// Test if the scale is non-uniform and the shape is rotated
			if (!shape.IsValidScale(inScale))
				return false;

			// Test the child shape
			if (!shape.mShape.IsValidScale(shape.TransformScale(inScale)))
				return false;
		}

		return true;
	}

	// See Shape::MakeScaleValid
	public override Vec3 MakeScaleValid(Vec3Arg inScale)
	{
		Vec3 scale = ScaleHelpers.MakeNonZeroScale(inScale);
		// PORT-TODO(other): C++ calls CompoundShape::IsValidScale non-virtually; C# makes a virtual call that reaches the override
		if (IsValidScale(scale))
			return scale;

		Vec3 abs_uniform_scale = ScaleHelpers.MakeUniformScale(scale.Abs());
		Vec3 uniform_scale = scale.GetSign() * abs_uniform_scale;
		// PORT-TODO(other): C++ calls CompoundShape::IsValidScale non-virtually; C# makes a virtual call that reaches the override
		if (IsValidScale(uniform_scale))
			return uniform_scale;

		return Sign(scale.GetX()) * abs_uniform_scale;
	}

	// Register shape functions with the registry
	public static void sRegister()
	{
		foreach (EShapeSubType s1 in sCompoundSubShapeTypes)
			foreach (EShapeSubType s2 in sAllSubShapeTypes)
				CollisionDispatch.sRegisterCastShape(s1, s2, sCastCompoundVsShape);
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		inStream.Read(mCenterOfMass);
		inStream.Read(mLocalBounds.mMin);
		inStream.Read(mLocalBounds.mMax);
		inStream.Read(mInnerRadius);

		// Read sub shapes
		inStream.Read(mSubShapes, (StreamIn inS, ref SubShape outElement) =>
		{
			inS.Read(outElement.mUserData);
			inS.Read(outElement.mPositionCOM);
			inS.Read(outElement.mRotation);
			outElement.mIsRotationIdentity = outElement.mRotation == new Float3(0, 0, 0);
		});
	}

	// Visitors for collision detection
	// PORT-TODO(other): forward declarations of nested types have no C# form here; the definitions are in CompoundShapeVisitors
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
			mInnerRadius = min(mInnerRadius, s.mShape.GetInnerRadius());
	}

	/// <summary>
	/// Center of mass of the compound
	/// </summary>
	protected Vec3 mCenterOfMass = Vec3.sZero();

	protected AABox mLocalBounds = new AABox(Vec3.sZero(), Vec3.sZero());

	protected List<SubShape> mSubShapes = new List<SubShape>();

	/// <summary>
	/// Smallest radius of GetInnerRadius() of child shapes
	/// </summary>
	protected float mInnerRadius = FLT_MAX;

	// Helper functions called by CollisionDispatch
	private static void sCastCompoundVsShape(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, ref CastShapeCollector ioCollector)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("sCastCompoundVsShape");
#endif

		// Fetch compound shape from cast shape
		JPH.Assert(inShapeCast.mShape.GetType() == EShapeType.Compound);
		CompoundShape compound = (CompoundShape)inShapeCast.mShape;

		// Number of sub shapes
		int n = (int)compound.mSubShapes.Count;

		// Determine amount of bits for sub shape
		uint sub_shape_bits = compound.GetSubShapeIDBits();

		// Recurse to sub shapes
		for (int i = 0; i < n; ++i)
		{
			SubShape shape = compound.mSubShapes[i];

			// Create ID for sub shape
			SubShapeIDCreator shape1_sub_shape_id = inSubShapeIDCreator1.PushID(i, sub_shape_bits);

			// Transform the shape cast and update the shape
			Mat44 transform = inShapeCast.mCenterOfMassStart * shape.GetLocalTransformNoScale(inShapeCast.mScale);
			Vec3 scale = shape.TransformScale(inShapeCast.mScale);
			ShapeCast shape_cast = new ShapeCast(shape.mShape, scale, transform, inShapeCast.mDirection);

			CollisionDispatch.sCastShapeVsShapeLocalSpace(shape_cast, inShapeCastSettings, inShape, inScale, inShapeFilter, inCenterOfMassTransform2, shape1_sub_shape_id, inSubShapeIDCreator2, ioCollector);

			if (ioCollector.ShouldEarlyOut())
				break;
		}
	}
}
