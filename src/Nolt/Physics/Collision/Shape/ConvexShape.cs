// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that constructs a ConvexShape (abstract)
/// </summary>
public abstract class ConvexShapeSettings : ShapeSettings
{
	/// <summary>
	/// Constructor
	/// </summary>
	public ConvexShapeSettings()
	{
	}

	/// <summary>
	/// Constructor
	/// </summary>
	public ConvexShapeSettings(PhysicsMaterial inMaterial)
	{
		mMaterial = inMaterial;
	}

	/// <summary>
	/// Set the density of the object in kg / m^3
	/// </summary>
	public void SetDensity(float inDensity)
	{
		mDensity = inDensity;
	}

	// Properties

	/// <summary>
	/// Material assigned to this shape
	/// </summary>
	[Serialize(1)]
	public PhysicsMaterial mMaterial;

	/// <summary>
	/// Uniform density of the interior of the convex object (kg / m^3)
	/// </summary>
	[Serialize(0)]
	public float mDensity = 1000.0f;
}

/// <summary>
/// Base class for all convex shapes. Defines a virtual interface.
/// </summary>
public abstract class ConvexShape : Shape
{
	/// <summary>
	/// Constructor
	/// </summary>
	public ConvexShape(EShapeSubType inSubType) : base(EShapeType.Convex, inSubType) { }

	public ConvexShape(EShapeSubType inSubType, ConvexShapeSettings inSettings, out Result<Shape> outResult) : base(EShapeType.Convex, inSubType, inSettings, out outResult)
	{
		mMaterial = inSettings.mMaterial;
		mDensity = inSettings.mDensity;
	}

	public ConvexShape(EShapeSubType inSubType, PhysicsMaterial inMaterial) : base(EShapeType.Convex, inSubType)
	{
		mMaterial = inMaterial;
	}

	// See Shape::GetSubShapeIDBitsRecursive
	public override uint GetSubShapeIDBitsRecursive()
	{
		return 0;
	} // Convex shapes don't have sub shapes

	// See Shape::GetMaterial
	public override PhysicsMaterial GetMaterial(in SubShapeID inSubShapeID)
	{
		JPH.Assert(inSubShapeID.IsEmpty(), "Invalid subshape ID");
		return GetMaterial();
	}

	// See Shape::CastRay
	public override bool CastRay(in RayCast inRay, in SubShapeIDCreator inSubShapeIDCreator, ref RayCastResult ioHit)
	{
		// Note: This is a fallback routine, most convex shapes should implement a more performant version!

		// Create support function
		SupportBuffer buffer = SupportBuffer.sFromThreadPool();
		try
		{
			Support support = GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, ref buffer, Vec3.sOne());

			// Cast ray
			System.Runtime.CompilerServices.Unsafe.SkipInit(out GJKClosestPoint gjk); gjk.Init(); // Port: the source leaves the simplex arrays uninitialised
			if (gjk.CastRay(inRay.mOrigin, inRay.mDirection, cDefaultCollisionTolerance, ref support, ref ioHit.mFraction))
			{
				ioHit.mSubShapeID2 = inSubShapeIDCreator.GetID();
				return true;
			}

			return false;
		}
		finally
		{
			buffer.Release(); // Port: end of scope of the C++ buffer
		}
	}

	public override void CastRay(in RayCast inRay, in RayCastSettings inRayCastSettings, in SubShapeIDCreator inSubShapeIDCreator, CastRayCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		// Note: This is a fallback routine, most convex shapes should implement a more performant version!

		// Test shape filter
		inShapeFilter ??= new ShapeFilter();
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		// First do a normal raycast, limited to the early out fraction
		RayCastResult hit = new RayCastResult();
		hit.mFraction = ioCollector.GetEarlyOutFraction();
		if (CastRay(inRay, inSubShapeIDCreator, ref hit))
		{
			// Check front side
			if (inRayCastSettings.mTreatConvexAsSolid || hit.mFraction > 0.0f)
			{
				hit.mBodyID = TransformedShape.sGetBodyID(ioCollector.GetContext());
				ioCollector.AddHit(hit);
			}

			// Check if we want back facing hits and the collector still accepts additional hits
			if (inRayCastSettings.mBackFaceModeConvex == EBackFaceMode.CollideWithBackFaces && !ioCollector.ShouldEarlyOut())
			{
				// Invert the ray, going from the early out fraction back to the fraction where we found our forward hit
				float start_fraction = (ioCollector.GetEarlyOutFraction() < 1.0f ? ioCollector.GetEarlyOutFraction() : 1.0f);
				float delta_fraction = hit.mFraction - start_fraction;
				if (delta_fraction < 0.0f)
				{
					RayCast inverted_ray = new RayCast(inRay.mOrigin + start_fraction * inRay.mDirection, delta_fraction * inRay.mDirection);

					// Cast another ray
					RayCastResult inverted_hit = new RayCastResult();
					inverted_hit.mFraction = 1.0f;
					if (CastRay(inverted_ray, inSubShapeIDCreator, ref inverted_hit)
						&& inverted_hit.mFraction > 0.0f) // Ignore hits with fraction 0, this means the ray ends inside the object and we don't want to report it as a back facing hit
					{
						// Invert fraction and rescale it to the fraction of the original ray
						inverted_hit.mFraction = hit.mFraction + (inverted_hit.mFraction - 1.0f) * delta_fraction;
						inverted_hit.mBodyID = TransformedShape.sGetBodyID(ioCollector.GetContext());
						ioCollector.AddHit(inverted_hit);
					}
				}
			}
		}
	}

	public override void CollidePoint(Vec3Arg inPoint, in SubShapeIDCreator inSubShapeIDCreator, CollidePointCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		// Test shape filter
		inShapeFilter ??= new ShapeFilter();
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		// First test bounding box
		if (GetLocalBounds().Contains(inPoint))
		{
			// Create support function
			SupportBuffer buffer = SupportBuffer.sFromThreadPool();
			try
			{
				Support support = GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, ref buffer, Vec3.sOne());

				// Create support function for point
				PointConvexSupport point = new PointConvexSupport { mPoint = inPoint };

				// Test intersection
				System.Runtime.CompilerServices.Unsafe.SkipInit(out GJKClosestPoint gjk); gjk.Init(); // Port: the source leaves the simplex arrays uninitialised
				Vec3 v = inPoint;
				if (gjk.Intersects(ref support, ref point, cDefaultCollisionTolerance, ref v))
					ioCollector.AddHit(new CollidePointResult { mBodyID = TransformedShape.sGetBodyID(ioCollector.GetContext()), mSubShapeID2 = inSubShapeIDCreator.GetID() });
			}
			finally
			{
				buffer.Release(); // Port: end of scope of the C++ buffer
			}
		}
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext ioContext, in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale)
	{
		// static_assert(sizeof(CSGetTrianglesContext) <= sizeof(GetTrianglesContext), "GetTrianglesContext too small");
		// JPH.Assert(IsAligned(&ioContext, alignof(CSGetTrianglesContext)));
		ioContext.mData = new CSGetTrianglesContext(this, inPositionCOM, inRotation, inScale);
	}

	// See Shape::GetTrianglesNext
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int inMaxTrianglesRequested, Span<Float3> outTriangleVertices, Span<PhysicsMaterial> outMaterials = default)
	{
		JPH.Assert(inMaxTrianglesRequested >= cGetTrianglesMinTrianglesRequested);

		ref CSGetTrianglesContext context = ref Unsafe.Unbox<CSGetTrianglesContext>(ioContext.mData);

		int total_num_vertices = ((int)(sUnitSphereTriangles.size() - context.mCurrentVertex) < inMaxTrianglesRequested * 3 ? (int)(sUnitSphereTriangles.size() - context.mCurrentVertex) : inMaxTrianglesRequested * 3);

		int out_vertex = 0;
		if (context.mIsInsideOut)
		{
			// Store triangles flipped
			for (int v = (int)context.mCurrentVertex, v_end = (int)context.mCurrentVertex + total_num_vertices; v < v_end; v += 3)
			{
				(context.mLocalToWorld * context.mSupport.GetSupport(sUnitSphereTriangles[v])).StoreFloat3(out outTriangleVertices[out_vertex++]);
				(context.mLocalToWorld * context.mSupport.GetSupport(sUnitSphereTriangles[v + 2])).StoreFloat3(out outTriangleVertices[out_vertex++]);
				(context.mLocalToWorld * context.mSupport.GetSupport(sUnitSphereTriangles[v + 1])).StoreFloat3(out outTriangleVertices[out_vertex++]);
			}
		}
		else
		{
			// Store triangles
			for (int v = (int)context.mCurrentVertex, v_end = (int)context.mCurrentVertex + total_num_vertices; v < v_end; v += 3)
			{
				(context.mLocalToWorld * context.mSupport.GetSupport(sUnitSphereTriangles[v])).StoreFloat3(out outTriangleVertices[out_vertex++]);
				(context.mLocalToWorld * context.mSupport.GetSupport(sUnitSphereTriangles[v + 1])).StoreFloat3(out outTriangleVertices[out_vertex++]);
				(context.mLocalToWorld * context.mSupport.GetSupport(sUnitSphereTriangles[v + 2])).StoreFloat3(out outTriangleVertices[out_vertex++]);
			}
		}

		context.mCurrentVertex += (size_t)total_num_vertices;
		int total_num_triangles = total_num_vertices / 3;

		// Store materials
		if (!outMaterials.IsEmpty)
		{
			PhysicsMaterial material = GetMaterial();
			for (int m = 0; m < total_num_triangles; ++m)
				outMaterials[m] = material;
		}

		return total_num_triangles;
	}

	// See Shape::GetSubmergedVolume
	public override void GetSubmergedVolume(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in Plane inSurface, out float outTotalVolume, out float outSubmergedVolume, out Vec3 outCenterOfBuoyancy
#if JPH_DEBUG_RENDERER
		, RVec3Arg inBaseOffset
#endif
	)
	{
		// Calculate total volume
		Vec3 abs_scale = inScale.Abs();
		Vec3 extent = GetLocalBounds().GetExtent() * abs_scale;
		outTotalVolume = 8.0f * extent.GetX() * extent.GetY() * extent.GetZ();

		// Points of the bounding box
		Span<Vec3> points = [
			new Vec3(-1, -1, -1),
			new Vec3( 1, -1, -1),
			new Vec3(-1,  1, -1),
			new Vec3( 1,  1, -1),
			new Vec3(-1, -1,  1),
			new Vec3( 1, -1,  1),
			new Vec3(-1,  1,  1),
			new Vec3( 1,  1,  1),
		];

		// Faces of the bounding box
		// using Face = int[5];
		static int[] MAKE_FACE(int a, int b, int c, int d) => [a, b, c, d, ((1 << a) | (1 << b) | (1 << c) | (1 << d))]; // Last int is a bit mask that indicates which indices are used
		int[][] faces =
		[
			MAKE_FACE(0, 2, 3, 1),
			MAKE_FACE(4, 6, 2, 0),
			MAKE_FACE(4, 5, 7, 6),
			MAKE_FACE(1, 3, 7, 5),
			MAKE_FACE(2, 6, 7, 3),
			MAKE_FACE(0, 1, 5, 4),
		];

		PolyhedronSubmergedVolumeCalculator.Point[] buffer = new PolyhedronSubmergedVolumeCalculator.Point[8];
		PolyhedronSubmergedVolumeCalculator submerged_vol_calc = new PolyhedronSubmergedVolumeCalculator(inCenterOfMassTransform * Mat44.sScale(extent), points, Unsafe.SizeOf<Vec3>(), inSurface, buffer
#if JPH_DEBUG_RENDERER
			, inBaseOffset
#endif
		);

		if (submerged_vol_calc.AreAllAbove())
		{
			// We're above the water
			outSubmergedVolume = 0.0f;
			outCenterOfBuoyancy = Vec3.sZero();
		}
		else if (submerged_vol_calc.AreAllBelow())
		{
			// We're fully submerged
			outSubmergedVolume = outTotalVolume;
			outCenterOfBuoyancy = inCenterOfMassTransform.GetTranslation();
		}
		else
		{
			// Calculate submerged volume
			int reference_point_bit = 1 << submerged_vol_calc.GetReferencePointIdx();
			foreach (int[] f in faces)
			{
				// Test if this face includes the reference point
				if ((f[4] & reference_point_bit) == 0)
				{
					// Triangulate the face (a quad)
					submerged_vol_calc.AddFace(f[0], f[1], f[2]);
					submerged_vol_calc.AddFace(f[0], f[2], f[3]);
				}
			}

			submerged_vol_calc.GetResult(out outSubmergedVolume, out outCenterOfBuoyancy);
		}
	}

	/// <summary>
	/// Function that provides an interface for GJK
	/// </summary>
	public abstract class Support : ISupport
	{
		// Warning: Virtual destructor will not be called on this object!

		/// <summary>
		/// Calculate the support vector for this convex shape (includes / excludes the convex radius depending on how this was obtained).
		/// Support vector is relative to the center of mass of the shape.
		/// </summary>
		public abstract Vec3 GetSupport(Vec3Arg inDirection);

		/// <summary>
		/// Convex radius of shape. Collision detection on penetrating shapes is much more expensive,
		/// so you can add a radius around objects to increase the shape. This makes it far less likely that they will actually penetrate.
		/// </summary>
		public abstract float GetConvexRadius();
	}

	// Port: not in the source. ConvexShape::Support is a class with virtual functions in C++ and the GJK templates are instantiated over it
	// directly. In C# a generic instantiated over a class is shared code and calls GetSupport through interface dispatch (RhpInterfaceDispatch,
	// a cache probe per call) before the virtual call. This struct wrapper gives GJK its own instantiation, where the call is a plain virtual call.
	public readonly struct SupportRef : ISupport
	{
		public SupportRef(Support inSupport) { mSupport = inSupport; }

		public Vec3 GetSupport(Vec3Arg inDirection) { return mSupport.GetSupport(inDirection); }

		private readonly Support mSupport;
	}

	/// <summary>
	/// Buffer to hold a Support object, used to avoid dynamic memory allocations
	/// </summary>
	public struct SupportBuffer
	{
		// Perf (port deviation): in C++ GetSupportFunction placement-news the Support object into mData (uint8[4160]), storage the
		// caller declares on its stack, so nothing is allocated. C# cannot construct a class in caller storage, so the buffer holds
		// instead a SupportBufferStorage taken from a per-thread pool: one reusable instance of each concrete Support class.
		// Construct<T> hands back that instance, and the shape's Init(...) (its C++ constructor) resets every field, as the
		// placement new does. The storage returns to the pool in Release(), which the caller calls where the C++ buffer goes out of
		// scope; the Support object must not be used after that, as in C++. A buffer made with new SupportBuffer() (not from
		// sFromThreadPool) has no pool and Construct<T> returns a new object each time: used where the C++ buffer has no end of
		// scope the port can hook (a GetTrianglesContext) or off the hot path (debug drawing).
		private SupportBufferStorage mStorage;
		private bool mFromThreadPool;

		/// <summary>Port: a buffer whose Support objects are reused from this thread's pool. Call Release() where the C++ buffer goes out of scope.</summary>
		public static SupportBuffer sFromThreadPool()
		{
			SupportBuffer buffer = new SupportBuffer();
			buffer.mFromThreadPool = true;
			return buffer;
		}

		/// <summary>Port: two buffers from this thread's pool for one thread-static lookup (the lookup costs a helper call chain under Native AOT on macOS). Call Release() on each where the C++ buffers go out of scope.</summary>
		public static void sFromThreadPool(out SupportBuffer outBuffer1, out SupportBuffer outBuffer2)
		{
			SupportBufferStorage.sAcquirePair(out SupportBufferStorage storage1, out SupportBufferStorage storage2);
			outBuffer1 = new SupportBuffer { mStorage = storage1, mFromThreadPool = true };
			outBuffer2 = new SupportBuffer { mStorage = storage2, mFromThreadPool = true };
		}

		/// <summary>Port: the placement new of the source. Returns the object of type T that this buffer holds; the caller must Init it.</summary>
		// Port: inlined so that T is exact at each call site; as shared generic code the TypeIndex<T> and new T() lookups go through the generic dictionary
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public T Construct<T>() where T : Support, new()
		{
			if (!mFromThreadPool)
				return new T();
			mStorage ??= SupportBufferStorage.sAcquire();
			return mStorage.Get<T>();
		}

		/// <summary>Port: end of the buffer's scope in the source. Returns the storage to this thread's pool.</summary>
		public void Release()
		{
			if (mStorage != null)
			{
				SupportBufferStorage.sRelease(mStorage);
				mStorage = null;
			}
		}
	}

	/// <summary>
	/// Port: the storage behind a pooled SupportBuffer, one instance of each concrete Support class that has been asked for.
	/// The pool is per thread; a storage is in use from the first Construct on a buffer to its Release, and the pool grows to
	/// the largest number of buffers live at once on the thread (two to four per collision test, more when a collector
	/// callback runs another query while a buffer is live). Storages are found by a scan, so release order does not matter.
	/// </summary>
	internal sealed class SupportBufferStorage
	{
		[ThreadStatic] private static List<SupportBufferStorage> sPool;
		private static int sNumTypes;

		private static class TypeIndex<T>
		{
			// Port: slot plus one, zero until assigned. No initializer, so reading it needs no static constructor check (a readonly field
			// initialised by Interlocked.Increment runs a class constructor and costs a helper call at each use)
			public static int sValue;
		}

		[MethodImpl(MethodImplOptions.NoInlining)]
		private static int sAssignIndex<T>()
		{
			lock (sTypeLock)
			{
				if (TypeIndex<T>.sValue == 0)
					TypeIndex<T>.sValue = ++sNumTypes;
				return TypeIndex<T>.sValue;
			}
		}

		private static readonly object sTypeLock = new object();

		private Support[] mObjects = new Support[16];
		private bool mInUse;

		public static SupportBufferStorage sAcquire()
		{
			List<SupportBufferStorage> pool = sPool ??= new List<SupportBufferStorage>();
			foreach (SupportBufferStorage s in pool)
				if (!s.mInUse)
				{
					s.mInUse = true;
					return s;
				}
			SupportBufferStorage storage = new SupportBufferStorage();
			storage.mInUse = true;
			pool.Add(storage);
			return storage;
		}

		// Port: two storages for one thread-static lookup
		public static void sAcquirePair(out SupportBufferStorage outStorage1, out SupportBufferStorage outStorage2)
		{
			List<SupportBufferStorage> pool = sPool ??= new List<SupportBufferStorage>();
			SupportBufferStorage first = null;
			for (int i = 0; i < pool.Count; ++i)
			{
				SupportBufferStorage s = pool[i];
				if (s.mInUse)
					continue;
				s.mInUse = true;
				if (first == null)
					first = s;
				else
				{
					outStorage1 = first;
					outStorage2 = s;
					return;
				}
			}
			outStorage1 = first ?? sNew(pool);
			outStorage2 = sNew(pool);
		}

		[MethodImpl(MethodImplOptions.NoInlining)]
		private static SupportBufferStorage sNew(List<SupportBufferStorage> inPool)
		{
			SupportBufferStorage storage = new SupportBufferStorage();
			storage.mInUse = true;
			inPool.Add(storage);
			return storage;
		}

		public static void sRelease(SupportBufferStorage inStorage)
		{
			JPH.Assert(inStorage.mInUse);
			inStorage.mInUse = false;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public T Get<T>() where T : Support, new()
		{
			int index = TypeIndex<T>.sValue;
			if (index == 0)
				index = sAssignIndex<T>();
			index--;
			Support[] objects = mObjects;
			Support obj = (uint)index < (uint)objects.Length ? objects[index] : null;
			if (obj == null)
				return Create<T>(index);
			return System.Runtime.CompilerServices.Unsafe.As<T>(obj);
		}

		// Port: the miss path, kept out of Get<T> so that Get<T> stays small enough to inline
		[MethodImpl(MethodImplOptions.NoInlining)]
		private T Create<T>(int inIndex) where T : Support, new()
		{
			if (inIndex >= mObjects.Length)
				Array.Resize(ref mObjects, Math.Max(inIndex + 1, 2 * mObjects.Length));
			T obj = new T();
			mObjects[inIndex] = obj;
			return obj;
		}
	}

	/// <summary>
	/// How the GetSupport function should behave
	/// </summary>
	public enum ESupportMode
	{
		/// <summary>
		/// Return the shape excluding the convex radius, Support::GetConvexRadius will return the convex radius if there is one, but adding this radius may not result in the most accurate/efficient representation of shapes with sharp edges
		/// </summary>
		ExcludeConvexRadius,

		/// <summary>
		/// Return the shape including the convex radius, Support::GetSupport includes the convex radius if there is one, Support::GetConvexRadius will return 0
		/// </summary>
		IncludeConvexRadius,

		/// <summary>
		/// Use both Support::GetSupport add Support::GetConvexRadius to get a support point that matches the original shape as accurately/efficiently as possible
		/// </summary>
		Default,
	}

	/// <summary>
	/// Returns an object that provides the GetSupport function for this shape.
	/// inMode determines if this support function includes or excludes the convex radius.
	/// of the values returned by the GetSupport function. This improves numerical accuracy of the results.
	/// inScale scales this shape in local space.
	/// </summary>
	public abstract Support GetSupportFunction(ESupportMode inMode, ref SupportBuffer inBuffer, Vec3Arg inScale);

	/// <summary>
	/// Material of the shape
	/// </summary>
	public void SetMaterial(PhysicsMaterial inMaterial)
	{
		mMaterial = inMaterial;
	}

	public PhysicsMaterial GetMaterial()
	{
		return mMaterial != null ? mMaterial : PhysicsMaterial.sDefault;
	}

	/// <summary>
	/// Set density of the shape (kg / m^3)
	/// </summary>
	public void SetDensity(float inDensity)
	{
		mDensity = inDensity;
	}

	/// <summary>
	/// Get density of the shape (kg / m^3)
	/// </summary>
	public float GetDensity()
	{
		return mDensity;
	}

#if JPH_DEBUG_RENDERER
	// See Shape::DrawGetSupportFunction
	public override void DrawGetSupportFunction(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inDrawSupportDirection)
	{
		// Get the support function with convex radius
		SupportBuffer buffer = new SupportBuffer();
		Support support = GetSupportFunction(ESupportMode.ExcludeConvexRadius, ref buffer, inScale);
		AddConvexRadius<Support> add_convex = new AddConvexRadius<Support>(support, support.GetConvexRadius());

		// Draw the shape
		DebugRenderer.Geometry geometry = inRenderer.CreateTriangleGeometryForConvex((Vec3Arg inDirection) => new AddConvexRadius<Support>(support, support.GetConvexRadius()).GetSupport(inDirection));
		AABox bounds = geometry.mBounds.Transformed(inCenterOfMassTransform);
		float lod_scale_sq = geometry.mBounds.GetExtent().LengthSq();
		inRenderer.DrawGeometry(inCenterOfMassTransform, bounds, lod_scale_sq, inColor, geometry);

		if (inDrawSupportDirection)
		{
			// Iterate on all directions and draw the support point and an arrow in the direction that was sampled to test if the support points make sense
			foreach (Vec3 v in Vec3.sUnitSphere)
			{
				Vec3 direction = 0.05f * v;
				Vec3 pos = add_convex.GetSupport(direction);
				RVec3 from = inCenterOfMassTransform * pos;
				RVec3 to = inCenterOfMassTransform * (pos + direction);
				inRenderer.DrawMarker(from, Color.sWhite, 0.001f);
				inRenderer.DrawArrow(from, to, Color.sWhite, 0.001f);
			}
		}
	}

	// See Shape::DrawGetSupportingFace
	public override void DrawGetSupportingFace(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale)
	{
		// Sample directions and map which faces belong to which directions
		// using FaceToDirection = UnorderedMap<SupportingFace, Array<Vec3>>;
		UnorderedMap<StaticArray<Vec3, Storage_32<Vec3>>, List<Vec3>> faces = new UnorderedMap<StaticArray<Vec3, Storage_32<Vec3>>, List<Vec3>>();
		foreach (Vec3 v in Vec3.sUnitSphere)
		{
			Vec3 direction = 0.05f * v;

			StaticArray<Vec3, Storage_32<Vec3>> face = new StaticArray<Vec3, Storage_32<Vec3>>();
			GetSupportingFace(new SubShapeID(), direction, inScale, Mat44.sIdentity(), ref face);

			if (face.Count != 0)
			{
				JPH.Assert(face.Count >= 2, "The GetSupportingFace function should either return nothing or at least an edge");
				// Port: the source's operator [] default constructs the array; the C# indexer inserts null
				ref List<Vec3> face_directions = ref faces[face];
				face_directions ??= [];
				face_directions.Add(direction);
			}
		}

		// Draw each face in a unique color and draw corresponding directions
		int color_it = 0;
		foreach ((StaticArray<Vec3, Storage_32<Vec3>> Key, List<Vec3> Value) ftd in faces)
		{
			Color color = Color.sGetDistinctColor(color_it++);

			// Create copy of face (key in map is read only)
			StaticArray<Vec3, Storage_32<Vec3>> face = ftd.Key;

			// Displace the face a little bit forward so it is easier to see
			Vec3 normal = face.Count >= 3 ? (face[2] - face[1]).Cross(face[0] - face[1]).NormalizedOr(Vec3.sZero()) : Vec3.sZero();
			Vec3 displacement = 0.001f * normal;

			// Transform face to world space and calculate center of mass
			Vec3 com_ls = Vec3.sZero();
			foreach (ref Vec3 v in face.AsSpan())
			{
				v = inCenterOfMassTransform.Multiply3x3(v + displacement);
				com_ls += v;
			}
			RVec3 com = inCenterOfMassTransform.GetTranslation() + com_ls / (float)face.Count;

			// Draw the polygon and directions
			inRenderer.DrawWirePolygon(RMat44.sTranslation(inCenterOfMassTransform.GetTranslation()), ref face, color, face.Count >= 3 ? 0.001f : 0.0f);
			if (face.Count >= 3)
				inRenderer.DrawArrow(com, com + inCenterOfMassTransform.Multiply3x3(normal), color, 0.01f);
			foreach (ref Vec3 v in CollectionsMarshal.AsSpan(ftd.Value))
				inRenderer.DrawArrow(com, com + inCenterOfMassTransform.Multiply3x3(-v), color, 0.001f);
		}
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		inStream.Write(mDensity);
	}

	public override void SaveMaterialState(PhysicsMaterialList outMaterials)
	{
		outMaterials.Clear();
		outMaterials.Add(mMaterial);
	}

	public override void RestoreMaterialState(ReadOnlySpan<PhysicsMaterialRefC> inMaterials)
	{
		JPH.Assert(inMaterials.Length == 1);
		mMaterial = inMaterials[0];
	}

	// Register shape functions with the registry
	public static unsafe void sRegister()
	{
		foreach (EShapeSubType s1 in sConvexSubShapeTypes)
			foreach (EShapeSubType s2 in sConvexSubShapeTypes)
			{
				CollisionDispatch.sRegisterCollideShape(s1, s2, &sCollideConvexVsConvex);
				CollisionDispatch.sRegisterCastShape(s1, s2, &sCastConvexVsConvex);
			}
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		inStream.Read(ref mDensity);
	}

	/// <summary>
	/// Vertex list that forms a unit sphere
	/// </summary>
	protected static readonly StaticArray<Vec3, Storage_384<Vec3>> sUnitSphereTriangles = ((Func<StaticArray<Vec3, Storage_384<Vec3>>>)(() =>
	{
		const int level = 2;

		StaticArray<Vec3, Storage_384<Vec3>> verts = new StaticArray<Vec3, Storage_384<Vec3>>();
		GetTrianglesContextVertexList.sCreateHalfUnitSphereTop(ref verts, level);
		GetTrianglesContextVertexList.sCreateHalfUnitSphereBottom(ref verts, level);
		return verts;
	}))();

	// Class for GetTrianglesStart/Next
	private struct CSGetTrianglesContext
	{
		// Constructor
		public CSGetTrianglesContext(ConvexShape inShape, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale)
		{
			mLocalToWorld = Mat44.sRotationTranslation(inRotation, inPositionCOM) * Mat44.sScale(inScale);
			mIsInsideOut = ScaleHelpers.IsInsideOut(inScale);
			mSupport = inShape.GetSupportFunction(ESupportMode.IncludeConvexRadius, ref mSupportBuffer, Vec3.sOne());
		}

		public CSGetTrianglesContext() { }

		public SupportBuffer mSupportBuffer = new SupportBuffer();
		public Support mSupport;
		public Mat44 mLocalToWorld;
		public bool mIsInsideOut;
		public size_t mCurrentVertex = 0;
	}

	// Helper functions called by CollisionDispatch
	// Perf: locals are not zeroed on entry (the C++ leaves them uninitialised); every local here is written before it is read and none is stackalloc
	[System.Runtime.CompilerServices.SkipLocalsInit]
	private static void sCollideConvexVsConvex(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		// Get the shapes
		JPH.Assert(inShape1.GetType() == EShapeType.Convex);
		JPH.Assert(inShape2.GetType() == EShapeType.Convex);
		ConvexShape shape1 = JPH.sStaticCast<ConvexShape>(inShape1);
		ConvexShape shape2 = JPH.sStaticCast<ConvexShape>(inShape2);

		// Get transforms
		Mat44 inverse_transform1 = inCenterOfMassTransform1.InversedRotationTranslation();
		Mat44 transform_2_to_1 = inverse_transform1 * inCenterOfMassTransform2;

		// Get bounding boxes
		float max_separation_distance = inCollideShapeSettings.mMaxSeparationDistance;
		AABox shape1_bbox = shape1.GetLocalBounds().Scaled(inScale1);
		shape1_bbox.ExpandBy(Vec3.sReplicate(max_separation_distance));
		AABox shape2_bbox = shape2.GetLocalBounds().Scaled(inScale2);

		// Check if they overlap
		if (!new OrientedBox(transform_2_to_1, shape2_bbox).Overlaps(shape1_bbox))
			return;

		// Note: As we don't remember the penetration axis from the last iteration, and it is likely that shape2 is pushed out of
		// collision relative to shape1 by comparing their COM's, we use that as an initial penetration axis: shape2.com - shape1.com
		// This has been seen to improve performance by approx. 1% over using a fixed axis like (1, 0, 0).
		Vec3 penetration_axis = transform_2_to_1.GetTranslation();

		// Ensure that we do not pass in a near zero penetration axis
		if (penetration_axis.IsNearZero())
			penetration_axis = Vec3.sAxisX();

		Vec3 point1, point2;
		System.Runtime.CompilerServices.Unsafe.SkipInit(out EPAPenetrationDepth pen_depth); pen_depth.Init(); // Port: the source leaves the GJK simplex arrays uninitialised, a constructed struct zeroes them (228 bytes) per call

		// Perform GJK step
		// Port: the GJK step and the EPA step are separate methods so that this one has no exception region and none of the support wrapper structs
		// (which hold references, so RyuJIT zeroes them in the prolog), and the common case no longer pays for the EPA step's locals
		EPAPenetrationDepth.EStatus status = sCollideConvexVsConvexGJK(shape1, shape2, inScale1, inScale2, transform_2_to_1, max_separation_distance, inCollideShapeSettings.mCollisionTolerance, ref pen_depth, ref penetration_axis, out point1, out point2);

		// Check result of collision detection
		switch (status)
		{
			case EPAPenetrationDepth.EStatus.Colliding:
				break;

			case EPAPenetrationDepth.EStatus.NotColliding:
				return;

			case EPAPenetrationDepth.EStatus.Indeterminate:
				{
					// Need to run expensive EPA algorithm

					// We know we're overlapping at this point, so we can set the max separation distance to 0.
					// Numerically it is possible that GJK finds that the shapes are overlapping but EPA finds that they're separated.
					// In order to avoid this, we clamp the max separation distance to 1 so that we don't excessively inflate the shape,
					// but we still inflate it enough to avoid the case where EPA misses the collision.
					max_separation_distance = (1.0f < max_separation_distance ? 1.0f : max_separation_distance);

					if (!sCollideConvexVsConvexEPA(shape1, shape2, inScale1, inScale2, transform_2_to_1, max_separation_distance, inCollideShapeSettings.mPenetrationTolerance, ref pen_depth, out penetration_axis, out point1, out point2))
						return;
					break;
				}
		}

		// Check if the penetration is bigger than the early out fraction
		float penetration_depth = (point2 - point1).Length() - max_separation_distance;
		if (-penetration_depth >= ioCollector.GetEarlyOutFraction())
			return;

		// Correct point1 for the added separation distance
		float penetration_axis_len = penetration_axis.Length();
		if (penetration_axis_len > 0.0f)
			point1 -= penetration_axis * (max_separation_distance / penetration_axis_len);

		// Convert to world space
		point1 = inCenterOfMassTransform1 * point1;
		point2 = inCenterOfMassTransform1 * point2;
		Vec3 penetration_axis_world = inCenterOfMassTransform1.Multiply3x3(penetration_axis);

		// Create collision result
		CollideShapeResult result = new CollideShapeResult(point1, point2, penetration_axis_world, penetration_depth, inSubShapeIDCreator1.GetID(), inSubShapeIDCreator2.GetID(), TransformedShape.sGetBodyID(ioCollector.GetContext()));

		// Gather faces
		if (inCollideShapeSettings.mCollectFacesMode == ECollectFacesMode.CollectFaces)
		{
			// Get supporting face of shape 1
			shape1.GetSupportingFace(new SubShapeID(), -penetration_axis, inScale1, inCenterOfMassTransform1, ref result.mShape1Face);

			// Get supporting face of shape 2
			shape2.GetSupportingFace(new SubShapeID(), transform_2_to_1.Multiply3x3Transposed(penetration_axis), inScale2, inCenterOfMassTransform2, ref result.mShape2Face);
		}

		// Notify the collector
		ioCollector.AddHit(result);
	}

	// Port: the GJK step of sCollideConvexVsConvex (the scope of the source's excluding-convex-radius support buffers), see there
	[System.Runtime.CompilerServices.SkipLocalsInit]
	private static EPAPenetrationDepth.EStatus sCollideConvexVsConvexGJK(ConvexShape shape1, ConvexShape shape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg transform_2_to_1, float max_separation_distance, float inCollisionTolerance, ref EPAPenetrationDepth pen_depth, ref Vec3 penetration_axis, out Vec3 point1, out Vec3 point2)
	{
		// Create support function
		SupportBuffer.sFromThreadPool(out SupportBuffer buffer1_excl_cvx_radius, out SupportBuffer buffer2_excl_cvx_radius); // Port: both from one thread-static lookup
		Support shape1_excl_cvx_radius = shape1.GetSupportFunction(ConvexShape.ESupportMode.ExcludeConvexRadius, ref buffer1_excl_cvx_radius, inScale1);
		Support shape2_excl_cvx_radius = shape2.GetSupportFunction(ConvexShape.ESupportMode.ExcludeConvexRadius, ref buffer2_excl_cvx_radius, inScale2);

		// Transform shape 2 in the space of shape 1
		// Port: SupportRef gives the GJK step an unshared instantiation, see SupportRef
		SupportRef shape1_excl_cvx_radius_ref = new SupportRef(shape1_excl_cvx_radius);
		TransformedConvexObject<SupportRef> transformed2_excl_cvx_radius = new TransformedConvexObject<SupportRef>(transform_2_to_1, new SupportRef(shape2_excl_cvx_radius));

		// Perform GJK step
		EPAPenetrationDepth.EStatus status = pen_depth.GetPenetrationDepthStepGJK(ref shape1_excl_cvx_radius_ref, shape1_excl_cvx_radius.GetConvexRadius() + max_separation_distance, ref transformed2_excl_cvx_radius, shape2_excl_cvx_radius.GetConvexRadius(), inCollisionTolerance, ref penetration_axis, out point1, out point2);

		// Port: end of scope of the C++ buffers. No try/finally: only an assert failure can throw here, and then the storage merely stays in use
		buffer2_excl_cvx_radius.Release();
		buffer1_excl_cvx_radius.Release();
		return status;
	}

	// Port: the EPA step of sCollideConvexVsConvex (the Indeterminate case), kept out of line as it is rare and has an exception region
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
	[System.Runtime.CompilerServices.SkipLocalsInit]
	private static bool sCollideConvexVsConvexEPA(ConvexShape shape1, ConvexShape shape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg transform_2_to_1, float max_separation_distance, float inPenetrationTolerance, ref EPAPenetrationDepth pen_depth, out Vec3 penetration_axis, out Vec3 point1, out Vec3 point2)
	{
		// Create support function
		SupportBuffer buffer1_incl_cvx_radius = SupportBuffer.sFromThreadPool(), buffer2_incl_cvx_radius = SupportBuffer.sFromThreadPool();
		try
		{
			Support shape1_incl_cvx_radius = shape1.GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, ref buffer1_incl_cvx_radius, inScale1);
			Support shape2_incl_cvx_radius = shape2.GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, ref buffer2_incl_cvx_radius, inScale2);

			// Add separation distance
			AddConvexRadius<Support> shape1_add_max_separation_distance = new AddConvexRadius<Support>(shape1_incl_cvx_radius, max_separation_distance);

			// Transform shape 2 in the space of shape 1
			TransformedConvexObject<Support> transformed2_incl_cvx_radius = new TransformedConvexObject<Support>(transform_2_to_1, shape2_incl_cvx_radius);

			// Perform EPA step
			return pen_depth.GetPenetrationDepthStepEPA(ref shape1_add_max_separation_distance, ref transformed2_incl_cvx_radius, inPenetrationTolerance, out penetration_axis, out point1, out point2);
		}
		finally
		{
			// Port: end of scope of the C++ buffers (the case block)
			buffer2_incl_cvx_radius.Release();
			buffer1_incl_cvx_radius.Release();
		}
	}

	private static void sCastConvexVsConvex(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, CastShapeCollector ioCollector)
	{
		// Only supported for convex shapes
		JPH.Assert(inShapeCast.mShape.GetType() == EShapeType.Convex);
		ConvexShape cast_shape = JPH.sStaticCast<ConvexShape>(inShapeCast.mShape);

		JPH.Assert(inShape.GetType() == EShapeType.Convex);
		ConvexShape shape = JPH.sStaticCast<ConvexShape>(inShape);

		// Determine if we want to use the actual shape or a shrunken shape with convex radius
		ConvexShape.ESupportMode support_mode = inShapeCastSettings.mUseShrunkenShapeAndConvexRadius ? ConvexShape.ESupportMode.ExcludeConvexRadius : ConvexShape.ESupportMode.Default;

		// Create support function for shape to cast
		SupportBuffer cast_buffer = SupportBuffer.sFromThreadPool();
		SupportBuffer target_buffer = SupportBuffer.sFromThreadPool(); // Port: declared before the try so the finally can release it; the C++ declares it after cast_support
		try
		{
			Support cast_support = cast_shape.GetSupportFunction(support_mode, ref cast_buffer, inShapeCast.mScale);

			// Create support function for target shape
			Support target_support = shape.GetSupportFunction(support_mode, ref target_buffer, inScale);

			// Do a raycast against the result
			System.Runtime.CompilerServices.Unsafe.SkipInit(out EPAPenetrationDepth epa); epa.Init(); // Port: the source leaves the GJK simplex arrays uninitialised, a constructed struct zeroes them (228 bytes) per call
			float fraction = ioCollector.GetEarlyOutFraction();
			Vec3 contact_point_a = new Vec3(), contact_point_b = new Vec3(), contact_normal = new Vec3();
			if (epa.CastShape(inShapeCast.mCenterOfMassStart, inShapeCast.mDirection, inShapeCastSettings.mCollisionTolerance, inShapeCastSettings.mPenetrationTolerance, ref cast_support, ref target_support, cast_support.GetConvexRadius() + inShapeCastSettings.mExtraConvexRadius, target_support.GetConvexRadius(), inShapeCastSettings.mReturnDeepestPoint, ref fraction, ref contact_point_a, ref contact_point_b, ref contact_normal)
				&& (inShapeCastSettings.mBackFaceModeConvex == EBackFaceMode.CollideWithBackFaces
					|| contact_normal.Dot(inShapeCast.mDirection) >= 0.0f)) // Test if backfacing
			{
				// Convert to world space
				contact_point_a = inCenterOfMassTransform2 * contact_point_a;
				contact_point_b = inCenterOfMassTransform2 * contact_point_b;
				Vec3 contact_normal_world = inCenterOfMassTransform2.Multiply3x3(contact_normal);

				ShapeCastResult result = new ShapeCastResult(fraction, contact_point_a, contact_point_b, contact_normal_world, false, inSubShapeIDCreator1.GetID(), inSubShapeIDCreator2.GetID(), TransformedShape.sGetBodyID(ioCollector.GetContext()));

				// Early out if this hit is deeper than the collector's early out value
				if (fraction == 0.0f && -result.mPenetrationDepth >= ioCollector.GetEarlyOutFraction())
					return;

				// Gather faces
				if (inShapeCastSettings.mCollectFacesMode == ECollectFacesMode.CollectFaces)
				{
					// Get supporting face of shape 1
					Mat44 transform_1_to_2 = inShapeCast.mCenterOfMassStart;
					transform_1_to_2.SetTranslation(transform_1_to_2.GetTranslation() + fraction * inShapeCast.mDirection);
					cast_shape.GetSupportingFace(new SubShapeID(), transform_1_to_2.Multiply3x3Transposed(-contact_normal), inShapeCast.mScale, inCenterOfMassTransform2 * transform_1_to_2, ref result.mShape1Face);

					// Get supporting face of shape 2
					shape.GetSupportingFace(new SubShapeID(), contact_normal, inScale, inCenterOfMassTransform2, ref result.mShape2Face);
				}

				ioCollector.AddHit(result);
			}
		}
		finally
		{
			// Port: end of scope of the C++ buffers
			target_buffer.Release();
			cast_buffer.Release();
		}
	}

	// Properties

	/// <summary>
	/// Material assigned to this shape
	/// </summary>
	private PhysicsMaterial mMaterial;

	/// <summary>
	/// Uniform density of the interior of the convex object (kg / m^3)
	/// </summary>
	private float mDensity = 1000.0f;
}
