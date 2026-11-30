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
	public void AddShape(Vec3 position, Quat rotation, ShapeSettings inShape, uint userData = 0)
	{
		// Add shape
		SubShapeSettings shape = new();
		shape.Position = position;
		shape.Rotation = rotation;
		shape.mShape = inShape;
		shape.UserData = userData;
		SubShapes.Add(shape);
	}

	/// <summary>
	/// Add a shape to the compound. Variant that uses a concrete shape, which means this object cannot be serialized.
	/// </summary>
	public void AddShape(Vec3 position, Quat rotation, Shape inShape, uint userData = 0)
	{
		// Add shape
		SubShapeSettings shape = new();
		shape.Position = position;
		shape.Rotation = rotation;
		shape.ShapePtr = inShape;
		shape.UserData = userData;
		SubShapes.Add(shape);
	}

	public struct SubShapeSettings
	{
		/// <summary>
		/// Sub shape (either this or ShapePtr needs to be filled up)
		/// </summary>
		[Serialize(0)]
		public ShapeSettings mShape;

		/// <summary>
		/// Sub shape (either this or mShape needs to be filled up)
		/// </summary>
		public Shape ShapePtr;

		/// <summary>
		/// Position of the sub shape
		/// </summary>
		[Serialize(1, "mPosition")]
		public Vec3 Position;

		/// <summary>
		/// Rotation of the sub shape
		/// </summary>
		[Serialize(2, "mRotation")]
		public Quat Rotation;

		/// <summary>
		/// User data value (can be used by the application for any purpose).
		/// Note this value can be retrieved through GetSubShape(...).UserData, not through GetSubShapeUserData(...) as that returns Shape::GetUserData() of the leaf shape.
		/// Use GetSubShapeIndexFromID get a shape index from a SubShapeID to pass to GetSubShape.
		/// </summary>
		[Serialize(3, "mUserData")]
		public uint UserData;

		public SubShapeSettings()
		{
			UserData = 0;
		}
	}

	[Serialize(0, "mSubShapes")]
	public List<SubShapeSettings> SubShapes = new();
}

/// <summary>
/// Base class for a compound shape
/// </summary>
public abstract partial class CompoundShape : Shape
{
	/// <summary>
	/// Constructor
	/// </summary>
	public CompoundShape(ShapeSubType subType) : base(ShapeType.Compound, subType) { }

	public CompoundShape(ShapeSubType subType, ShapeSettings settings, out Result<Shape> result) : base(ShapeType.Compound, subType, settings, out result) { }

	// See Shape.GetCenterOfMass
	public override Vec3 GetCenterOfMass() => CenterOfMass;

	// See Shape.MustBeStatic
	public override bool MustBeStatic()
	{
		foreach (SubShape shape in SubShapes)
			if (shape.Shape.MustBeStatic())
				return true;

		return false;
	}

	// See Shape.GetLocalBounds
	public override AABox GetLocalBounds() => LocalBounds;

	// See Shape.GetSubShapeIDBitsRecursive
	public override uint GetSubShapeIDBitsRecursive()
	{
		// Add max of child bits to our bits
		uint childBits = 0;
		foreach (SubShape shape in SubShapes)
		{
			uint childBitsB = shape.Shape.GetSubShapeIDBitsRecursive();
			childBits = (childBits < childBitsB ? childBitsB : childBits);
		}
		return childBits + GetSubShapeIDBits();
	}

	// See Shape.GetWorldSpaceBounds
	public override AABox GetWorldSpaceBounds(Mat44 centerOfMassTransform, Vec3 scale)
	{
		if (SubShapes.Count == 0)
		{
			// If there are no sub-shapes, we must return an empty box to avoid overflows in the broadphase
			return new AABox(centerOfMassTransform.GetTranslation(), centerOfMassTransform.GetTranslation());
		}
		else if (SubShapes.Count <= 10)
		{
			AABox bounds = new();
			// Port: iterates the list storage by reference, so there is no struct copy and no version check per sub shape
			foreach (ref readonly SubShape shape in CollectionsMarshal.AsSpan(SubShapes))
			{
				Mat44 transform = centerOfMassTransform * shape.GetLocalTransformNoScale(scale);
				bounds.Encapsulate(shape.Shape.GetWorldSpaceBounds(transform, shape.TransformScale(scale)));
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

	// See Shape.GetInnerRadius
	public override float GetInnerRadius() => InnerRadius;

	// See Shape.GetMassProperties
	public override MassProperties GetMassProperties()
	{
		MassProperties p = new();

		// Calculate mass and inertia
		p.Mass = 0.0f;
		p.Inertia = Mat44.Zero();
		foreach (SubShape shape in SubShapes)
		{
			// Rotate and translate inertia of child into place
			MassProperties child = shape.Shape.GetMassProperties();
			child.Rotate(Mat44.Rotation(shape.GetRotation()));
			child.Translate(shape.GetPositionCOM());

			// Accumulate mass and inertia
			p.Mass += child.Mass;
			p.Inertia += child.Inertia;
		}

		// Ensure that inertia is a 3x3 matrix, adding inertias causes the bottom right element to change
		p.Inertia.SetColumn4(3, new Vec4(0, 0, 0, 1));

		return p;
	}

	// See Shape.GetMaterial
	public override PhysicsMaterial GetMaterial(in SubShapeID subShapeID)
	{
		// Decode sub shape index
		SubShapeID remainder = new();
		uint index = GetSubShapeIndexFromID(subShapeID, out remainder);

		// Pass call on
		return SubShapes[(int)index].Shape.GetMaterial(remainder);
	}

	// See Shape.GetLeafShape
	public override Shape? GetLeafShape(in SubShapeID subShapeID, out SubShapeID outRemainder)
	{
		// Decode sub shape index
		SubShapeID remainder = new();
		uint index = GetSubShapeIndexFromID(subShapeID, out remainder);
		if (index >= SubShapes.Count)
		{
			// No longer valid index
			outRemainder = new SubShapeID();
			return null;
		}

		// Pass call on
		return SubShapes[(int)index].Shape.GetLeafShape(remainder, out outRemainder);
	}

	// See Shape.GetSubShapeUserData
	public override ulong GetSubShapeUserData(in SubShapeID subShapeID)
	{
		// Decode sub shape index
		SubShapeID remainder = new();
		uint index = GetSubShapeIndexFromID(subShapeID, out remainder);
		if (index >= SubShapes.Count)
			return 0; // No longer valid index

		// Pass call on
		return SubShapes[(int)index].Shape.GetSubShapeUserData(remainder);
	}

	// See Shape.GetSubShapeTransformedShape
	public override TransformedShape GetSubShapeTransformedShape(in SubShapeID subShapeID, Vec3 positionCOM, Quat inRotation, Vec3 inScale, out SubShapeID remainder)
	{
		// Get the sub shape
		SubShape subShape = SubShapes[(int)GetSubShapeIndexFromID(subShapeID, out remainder)];

		// Calculate transform for sub shape
		Vec3 position = positionCOM + inRotation * (inScale * subShape.GetPositionCOM());
		Quat rotation = inRotation * subShape.GetRotation();
		Vec3 scale = subShape.TransformScale(inScale);

		// Return transformed shape
		TransformedShape ts = new((RVec3)position, rotation, subShape.Shape, new BodyID());
		ts.SetShapeScale(scale);
		return ts;
	}

	// See Shape.GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID subShapeID, Vec3 localSurfacePosition)
	{
		// Decode sub shape index
		SubShapeID remainder = new();
		uint index = GetSubShapeIndexFromID(subShapeID, out remainder);

		// Transform surface position to local space and pass call on
		SubShape shape = SubShapes[(int)index];
		Mat44 transform = Mat44.InverseRotationTranslation(shape.GetRotation(), shape.GetPositionCOM());
		Vec3 normal = shape.Shape.GetSurfaceNormal(remainder, transform * localSurfacePosition);

		// Transform normal to this shape's space
		return transform.Multiply3x3Transposed(normal);
	}

	// See Shape.GetSupportingFace
	public override void GetSupportingFace(in SubShapeID subShapeID, Vec3 direction, Vec3 scale, Mat44 centerOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> vertices)
	{
		// Decode sub shape index
		SubShapeID remainder = new();
		uint index = GetSubShapeIndexFromID(subShapeID, out remainder);

		// Apply transform and pass on to sub shape
		SubShape shape = SubShapes[(int)index];
		Mat44 transform = shape.GetLocalTransformNoScale(scale);
		shape.Shape.GetSupportingFace(remainder, transform.Multiply3x3Transposed(direction), shape.TransformScale(scale), centerOfMassTransform * transform, ref vertices);
	}

	// See Shape.GetSubmergedVolume
	public override void GetSubmergedVolume(Mat44 centerOfMassTransform, Vec3 scale, in Plane surface, out float totalVolume, out float submergedVolume, out Vec3 centerOfBuoyancy
#if JPH_DEBUG_RENDERER
		, RVec3Arg baseOffset
#endif
	)
	{
		totalVolume = 0.0f;
		submergedVolume = 0.0f;
		centerOfBuoyancy = Vec3.Zero();

		foreach (SubShape shape in SubShapes)
		{
			// Get center of mass transform of child
			Mat44 transform = centerOfMassTransform * shape.GetLocalTransformNoScale(scale);

			// Recurse to child
			float total_volume, submerged_volume;
			Vec3 center_of_buoyancy;
#if JPH_DEBUG_RENDERER
			shape.Shape.GetSubmergedVolume(transform, shape.TransformScale(scale), surface, out total_volume, out submerged_volume, out center_of_buoyancy, baseOffset);
#else
			shape.Shape.GetSubmergedVolume(transform, shape.TransformScale(scale), surface, out total_volume, out submerged_volume, out center_of_buoyancy);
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
		if (DrawSubmergedVolumes)
			DebugRenderer.Instance.DrawWireSphere(baseOffset + centerOfBuoyancy, 0.05f, Color.Red, 1);
#endif // JPH_DEBUG_RENDERER
	}

#if JPH_DEBUG_RENDERER
	// See Shape.Draw
	public override void Draw(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3 scale, Color color, bool useMaterialColors, bool drawWireframe)
	{
		foreach (SubShape shape in SubShapes)
		{
			Mat44 transform = shape.GetLocalTransformNoScale(scale);
			shape.Shape.Draw(renderer, centerOfMassTransform * transform, shape.TransformScale(scale), color, useMaterialColors, drawWireframe);
		}
	}

	// See Shape.DrawGetSupportFunction
	public override void DrawGetSupportFunction(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3 scale, Color color, bool drawSupportDirection)
	{
		foreach (SubShape shape in SubShapes)
		{
			Mat44 transform = shape.GetLocalTransformNoScale(scale);
			shape.Shape.DrawGetSupportFunction(renderer, centerOfMassTransform * transform, shape.TransformScale(scale), color, drawSupportDirection);
		}
	}

	// See Shape.DrawGetSupportingFace
	public override void DrawGetSupportingFace(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3 scale)
	{
		foreach (SubShape shape in SubShapes)
		{
			Mat44 transform = shape.GetLocalTransformNoScale(scale);
			shape.Shape.DrawGetSupportingFace(renderer, centerOfMassTransform * transform, shape.TransformScale(scale));
		}
	}
#endif // JPH_DEBUG_RENDERER

	// See: Shape.CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44 centerOfMassTransform, Vec3 scale, in CollideSoftBodyVertexIterator vertices, uint numVertices, int collidingShapeIndex)
	{
		foreach (SubShape shape in SubShapes)
		{
			Mat44 transform = shape.GetLocalTransformNoScale(scale);
			shape.Shape.CollideSoftBodyVertices(centerOfMassTransform * transform, shape.TransformScale(scale), vertices, numVertices, collidingShapeIndex);
		}
	}

	// See Shape.TransformShape
	public override void TransformShape(Mat44 centerOfMassTransform, TransformedShapeCollector collector)
	{
		foreach (SubShape shape in SubShapes)
			shape.Shape.TransformShape(centerOfMassTransform * Mat44.RotationTranslation(shape.GetRotation(), shape.GetPositionCOM()), collector);
	}

	// See Shape.GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext context, in AABox box, Vec3 positionCOM, Quat rotation, Vec3 scale) => JPH.Assert(false, "Cannot call on non-leaf shapes, use CollectTransformedShapes to collect the leaves first!");

	// See Shape.GetTrianglesNext
	public override int GetTrianglesNext(ref GetTrianglesContext context, int maxTrianglesRequested, Span<Float3> triangleVertices, Span<PhysicsMaterial> materials = default)
	{
		JPH.Assert(false, "Cannot call on non-leaf shapes, use CollectTransformedShapes to collect the leaves first!");
		return 0;
	}

	/// <summary>
	/// Get which sub shape's bounding boxes overlap with an axis aligned box
	/// @param inMaxSubShapeIndices How many indices will fit in the buffer (normally you'd provide a buffer of GetNumSubShapes() indices)
	/// </summary>
	/// <param name="box">The axis aligned box to test against (relative to the center of mass of this shape)</param>
	/// <param name="subShapeIndices">Buffer where to place the indices of the sub shapes that intersect</param>
	/// <returns>How many indices were placed in subShapeIndices</returns>
	public abstract int GetIntersectingSubShapes(in AABox box, Span<uint> subShapeIndices);

	/// <summary>
	/// Get which sub shape's bounding boxes overlap with an axis aligned box
	/// @param inMaxSubShapeIndices How many indices will fit in the buffer (normally you'd provide a buffer of GetNumSubShapes() indices)
	/// </summary>
	/// <param name="box">The axis aligned box to test against (relative to the center of mass of this shape)</param>
	/// <param name="subShapeIndices">Buffer where to place the indices of the sub shapes that intersect</param>
	/// <returns>How many indices were placed in subShapeIndices</returns>
	public abstract int GetIntersectingSubShapes(in OrientedBox box, Span<uint> subShapeIndices);

	public struct SubShape
	{
		/// <summary>
		/// Initialize sub shape from sub shape settings
		/// </summary>
		/// <param name="settings">Settings object</param>
		/// <param name="result">Result object, only used in case of error</param>
		/// <returns>True on success, false on failure</returns>
		public bool FromSettings(in CompoundShapeSettings.SubShapeSettings settings, out Result<Shape> result)
		{
			result = default;
			if (settings.ShapePtr != null)
			{
				// Use provided shape
				Shape = settings.ShapePtr;
			}
			else
			{
				// Create child shape
				Result<Shape> childResult = settings.mShape.Create();
				if (!childResult.IsValid)
				{
					result = childResult;
					return false;
				}
				Shape = childResult.Get();
			}

			// Copy user data
			UserData = settings.UserData;

			SetTransform(settings.Position, settings.Rotation, Vec3.Zero() /* Center of mass not yet calculated */);
			return true;
		}

		/// <summary>
		/// Update the transform of this sub shape
		/// </summary>
		/// <param name="position">New position</param>
		/// <param name="rotation">New orientation</param>
		/// <param name="centerOfMass">The center of mass of the compound shape</param>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void SetTransform(Vec3 position, Quat rotation, Vec3 centerOfMass)
		{
			SetPositionCOM(position - centerOfMass + rotation * Shape.GetCenterOfMass());

			IsRotationIdentity = rotation.IsClose(Quat.Identity()) || rotation.IsClose(-Quat.Identity());
			SetRotation(IsRotationIdentity ? Quat.Identity() : rotation);
		}

		/// <summary>
		/// Get the local transform for this shape given the scale of the child shape
		/// The total transform of the child shape will be GetLocalTransformNoScale(scale) * Mat44::sScaling(TransformScale(scale))
		/// </summary>
		/// <param name="scale">The scale of the child shape (in local space of this shape)</param>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Mat44 GetLocalTransformNoScale(Vec3 scale)
		{
			JPH.Assert(IsValidScale(scale));
			return Mat44.RotationTranslation(GetRotation(), scale * GetPositionCOM());
		}

		/// <summary>
		/// Test if scale is valid for this sub shape
		/// </summary>
		public readonly bool IsValidScale(Vec3 scale)
		{
			// We can always handle uniform scale or identity rotations
			if (IsRotationIdentity || ScaleHelpers.IsUniformScale(scale))
				return true;

			return ScaleHelpers.CanScaleBeRotated(GetRotation(), scale);
		}

		/// <summary>
		/// Transform the scale to the local space of the child shape
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec3 TransformScale(Vec3 scale)
		{
			// We don't need to transform uniform scale or if the rotation is identity
			if (IsRotationIdentity || ScaleHelpers.IsUniformScale(scale))
				return scale;

			return ScaleHelpers.RotateScale(GetRotation(), scale);
		}

		/// <summary>
		/// Compress the center of mass position
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void SetPositionCOM(Vec3 positionCOM) => positionCOM.StoreFloat3(out PositionCOM);

		/// <summary>
		/// Uncompress the center of mass position
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec3 GetPositionCOM() => Vec3.LoadFloat3Unsafe(PositionCOM);

		/// <summary>
		/// Compress the rotation
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void SetRotation(Quat rotation) => rotation.StoreFloat3(out Rotation);

		/// <summary>
		/// Uncompress the rotation
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Quat GetRotation() => IsRotationIdentity ? Quat.Identity() : Quat.LoadFloat3Unsafe(Rotation);

		/// <summary>
		/// Sub shape
		/// </summary>
		public Shape Shape;

		/// <summary>
		/// Note: Position of center of mass of sub shape!
		/// </summary>
		public Float3 PositionCOM;

		/// <summary>
		/// Note: X, Y, Z of rotation quaternion - note we read 4 bytes beyond this so make sure there's something there
		/// </summary>
		public Float3 Rotation;

		/// <summary>
		/// User data value (put here because it falls in padding bytes)
		/// </summary>
		public uint UserData;

		/// <summary>
		/// If Rotation is close to identity (put here because it falls in padding bytes)
		/// </summary>
		public bool IsRotationIdentity;
		// 3 padding bytes left
	}

	// static_assert(sizeof(SubShape) == (sizeof(void *) == 8? 40 : 36), "Compiler added unexpected padding");

	/// <summary>
	/// Access to the sub shapes of this compound
	/// </summary>
	public List<SubShape> GetSubShapes() => SubShapes;

	/// <summary>
	/// Get the total number of sub shapes
	/// </summary>
	public uint NumSubShapes => (uint)SubShapes.Count;

	/// <summary>
	/// Access to a particular sub shape
	/// </summary>
	public ref readonly SubShape GetSubShape(uint idx) => ref CollectionsMarshal.AsSpan(SubShapes)[(int)idx];

	/// <summary>
	/// Get the user data associated with a shape in this compound
	/// </summary>
	public uint GetCompoundUserData(uint idx) => SubShapes[(int)idx].UserData;

	/// <summary>
	/// Set the user data associated with a shape in this compound
	/// </summary>
	public void SetCompoundUserData(uint idx, uint userData)
	{
		ref SubShape shape = ref CollectionsMarshal.AsSpan(SubShapes)[(int)idx];
		shape.UserData = userData;
	}

	/// <summary>
	/// Check if a sub shape ID is still valid for this shape
	/// </summary>
	/// <param name="subShapeID">Sub shape id that indicates the leaf shape relative to this shape</param>
	/// <returns>True if the ID is valid, false if not</returns>
	public bool IsSubShapeIDValid(SubShapeID subShapeID)
	{
		SubShapeID remainder = new();
		return subShapeID.PopID(GetSubShapeIDBits(), out remainder) < SubShapes.Count;
	}

	/// <summary>
	/// Convert SubShapeID to sub shape index
	/// </summary>
	/// <param name="subShapeID">Sub shape id that indicates the leaf shape relative to this shape</param>
	/// <param name="remainder">This is the sub shape ID for the sub shape of the compound after popping off the index</param>
	/// <returns>The index of the sub shape of this compound</returns>
	public uint GetSubShapeIndexFromID(SubShapeID subShapeID, out SubShapeID remainder)
	{
		uint idx = subShapeID.PopID(GetSubShapeIDBits(), out remainder);
		JPH.Assert(idx < SubShapes.Count, "Invalid SubShapeID");
		return idx;
	}

	/// <summary>
	/// @brief Convert a sub shape index to a sub shape ID
	/// @param idx Index of the sub shape of this compound
	/// @param parentSubShapeID Parent SubShapeID (describing the path to the compound shape)
	/// </summary>
	/// <param name="idx">Index of the sub shape of this compound</param>
	/// <param name="parentSubShapeID">Parent SubShapeID (describing the path to the compound shape)</param>
	/// <returns>A sub shape ID creator that contains the full path to the sub shape with index idx</returns>
	public SubShapeIDCreator GetSubShapeIDFromIndex(int idx, in SubShapeIDCreator parentSubShapeID) => parentSubShapeID.PushID((uint)idx, GetSubShapeIDBits());

	// See Shape
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(CenterOfMass);
		stream.Write(LocalBounds.Min);
		stream.Write(LocalBounds.Max);
		stream.Write(InnerRadius);

		// Write sub shapes
		stream.Write(SubShapes, (in SubShape element, StreamOut s) =>
		{
			s.Write(element.UserData);
			s.Write(element.PositionCOM);
			s.Write(element.Rotation);
		});
	}

	public override void SaveSubShapeState(ShapeList subShapes)
	{
		subShapes.Clear();
		subShapes.EnsureCapacity(SubShapes.Count);
		foreach (SubShape shape in SubShapes)
			subShapes.Add(shape.Shape);
	}

	public override void RestoreSubShapeState(ReadOnlySpan<ShapeRefC> subShapes)
	{
		JPH.Assert(SubShapes.Count == subShapes.Length);
		for (uint i = 0; i < subShapes.Length; ++i)
		{
			ref SubShape shape = ref CollectionsMarshal.AsSpan(SubShapes)[(int)i];
			shape.Shape = subShapes[(int)i];
		}
	}

	// See Shape.GetStatsRecursive
	public override Stats GetStatsRecursive(ref HashSet<Shape> visitedShapes)
	{
		// Get own stats
		Stats stats = base.GetStatsRecursive(ref visitedShapes);

		// Add child stats
		foreach (SubShape shape in SubShapes)
		{
			Stats childStats = shape.Shape.GetStatsRecursive(ref visitedShapes);
			stats.SizeBytes += childStats.SizeBytes;
			stats.NumTriangles += childStats.NumTriangles;
		}

		return stats;
	}

	// See Shape.GetVolume
	public override float GetVolume()
	{
		float volume = 0.0f;
		foreach (SubShape shape in SubShapes)
			volume += shape.Shape.GetVolume();
		return volume;
	}

	// See Shape.IsValidScale
	public override bool IsValidScale(Vec3 scale)
	{
		if (!base.IsValidScale(scale))
			return false;

		foreach (SubShape shape in SubShapes)
		{
			// Test if the scale is non-uniform and the shape is rotated
			if (!shape.IsValidScale(scale))
				return false;

			// Test the child shape
			if (!shape.Shape.IsValidScale(shape.TransformScale(scale)))
				return false;
		}

		return true;
	}

	// See Shape.MakeScaleValid
	public override Vec3 MakeScaleValid(Vec3 inScale)
	{
		Vec3 scale = ScaleHelpers.MakeNonZeroScale(inScale);
		if (IsValidScale(scale))
			return scale;

		Vec3 absUniformScale = ScaleHelpers.MakeUniformScale(scale.Abs());
		Vec3 uniformScale = scale.GetSign() * absUniformScale;
		if (IsValidScale(uniformScale))
			return uniformScale;

		return Sign(scale.GetX()) * absUniformScale;
	}

	// Register shape functions with the registry
	public static unsafe void Register()
	{
		foreach (ShapeSubType s1 in CompoundSubShapeTypes)
			foreach (ShapeSubType s2 in AllSubShapeTypes)
				CollisionDispatch.RegisterCastShape(s1, s2, &CastCompoundVsShape);
	}

	// See: Shape.RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref CenterOfMass);
		stream.Read(ref LocalBounds.Min);
		stream.Read(ref LocalBounds.Max);
		stream.Read(ref InnerRadius);

		// Read sub shapes
		stream.Read(SubShapes, (StreamIn s, ref SubShape element) =>
		{
			s.Read(ref element.UserData);
			s.Read(ref element.PositionCOM);
			s.Read(ref element.Rotation);
			element.IsRotationIdentity = element.Rotation == new Float3(0, 0, 0);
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
		uint n = (uint)SubShapes.Count - 1;
		return 32 - CountLeadingZeros(n);
	}

	/// <summary>
	/// Determine the inner radius of this shape
	/// </summary>
	protected void CalculateInnerRadius()
	{
		InnerRadius = FLT_MAX;
		foreach (SubShape s in SubShapes)
			{
				float innerRadiusB = s.Shape.GetInnerRadius();
				InnerRadius = (innerRadiusB < InnerRadius ? innerRadiusB : InnerRadius);
			}
	}

	/// <summary>
	/// Center of mass of the compound
	/// </summary>
	protected Vec3 CenterOfMass = Vec3.Zero();

	protected AABox LocalBounds = new(Vec3.Zero(), Vec3.Zero());

	protected List<SubShape> SubShapes = new();

	/// <summary>
	/// Smallest radius of GetInnerRadius() of child shapes
	/// </summary>
	protected float InnerRadius = FLT_MAX;

	// Helper functions called by CollisionDispatch
	private static void CastCompoundVsShape(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3 inScale, ShapeFilter shapeFilter, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		// Fetch compound shape from cast shape
		JPH.Assert(shapeCast.Shape.Type == ShapeType.Compound);
		CompoundShape compound = JPH.StaticCast<CompoundShape>(shapeCast.Shape);

		// Number of sub shapes
		int n = (int)compound.SubShapes.Count;

		// Determine amount of bits for sub shape
		uint subShapeBits = compound.GetSubShapeIDBits();

		// Recurse to sub shapes
		for (int i = 0; i < n; ++i)
		{
			SubShape shape = compound.SubShapes[i];

			// Create ID for sub shape
			SubShapeIDCreator shape1SubShapeId = subShapeIDCreator1.PushID((uint)i, subShapeBits);

			// Transform the shape cast and update the shape
			Mat44 transform = shapeCast.CenterOfMassStart * shape.GetLocalTransformNoScale(shapeCast.Scale);
			Vec3 scale = shape.TransformScale(shapeCast.Scale);
			ShapeCast shape_cast = new(shape.Shape, scale, transform, shapeCast.Direction);

			CollisionDispatch.CastShapeVsShapeLocalSpace(shape_cast, shapeCastSettings, inShape, inScale, shapeFilter, centerOfMassTransform2, shape1SubShapeId, subShapeIDCreator2, collector);

			if (collector.ShouldEarlyOut())
				break;
		}
	}
}
