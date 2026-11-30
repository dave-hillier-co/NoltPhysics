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
	public ConvexShapeSettings(PhysicsMaterial material)
	{
		mMaterial = material;
	}

	/// <summary>
	/// Set the density of the object in kg / m^3
	/// </summary>
	public void SetDensity(float density) => mDensity = density;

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
	public ConvexShape(EShapeSubType subType) : base(EShapeType.Convex, subType) { }

	public ConvexShape(EShapeSubType subType, ConvexShapeSettings settings, out Result<Shape> result) : base(EShapeType.Convex, subType, settings, out result)
	{
		_material = settings.mMaterial;
		_density = settings.mDensity;
	}

	public ConvexShape(EShapeSubType subType, PhysicsMaterial material) : base(EShapeType.Convex, subType)
	{
		_material = material;
	}

	// See Shape::GetSubShapeIDBitsRecursive
	public override uint GetSubShapeIDBitsRecursive() => 0; // Convex shapes don't have sub shapes

	// See Shape::GetMaterial
	public override PhysicsMaterial GetMaterial(in SubShapeID subShapeID)
	{
		JPH.Assert(subShapeID.IsEmpty(), "Invalid subshape ID");
		return GetMaterial();
	}

	// See Shape::CastRay
	public override bool CastRay(in RayCast ray, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
	{
		// Note: This is a fallback routine, most convex shapes should implement a more performant version!

		// Create support function
		SupportBuffer buffer = SupportBuffer.sFromThreadPool();
		try
		{
			Support support = GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, ref buffer, Vec3.sOne());

			// Cast ray
			System.Runtime.CompilerServices.Unsafe.SkipInit(out GJKClosestPoint gjk); gjk.Init(); // Port: the source leaves the simplex arrays uninitialised
			if (gjk.CastRay(ray.mOrigin, ray.mDirection, cDefaultCollisionTolerance, ref support, ref hit.mFraction))
			{
				hit.mSubShapeID2 = subShapeIDCreator.GetID();
				return true;
			}

			return false;
		}
		finally
		{
			buffer.Release(); // Port: end of scope of the C++ buffer
		}
	}

	public override void CastRay(in RayCast ray, in RayCastSettings rayCastSettings, in SubShapeIDCreator subShapeIDCreator, CastRayCollector collector, ShapeFilter shapeFilter = null)
	{
		// Note: This is a fallback routine, most convex shapes should implement a more performant version!

		// Test shape filter
		shapeFilter ??= new ShapeFilter();
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		// First do a normal raycast, limited to the early out fraction
		RayCastResult hit = new();
		hit.mFraction = collector.GetEarlyOutFraction();
		if (CastRay(ray, subShapeIDCreator, ref hit))
		{
			// Check front side
			if (rayCastSettings.mTreatConvexAsSolid || hit.mFraction > 0.0f)
			{
				hit.mBodyID = TransformedShape.sGetBodyID(collector.GetContext());
				collector.AddHit(hit);
			}

			// Check if we want back facing hits and the collector still accepts additional hits
			if (rayCastSettings.mBackFaceModeConvex == EBackFaceMode.CollideWithBackFaces && !collector.ShouldEarlyOut())
			{
				// Invert the ray, going from the early out fraction back to the fraction where we found our forward hit
				float startFraction = (collector.GetEarlyOutFraction() < 1.0f ? collector.GetEarlyOutFraction() : 1.0f);
				float deltaFraction = hit.mFraction - startFraction;
				if (deltaFraction < 0.0f)
				{
					RayCast invertedRay = new(ray.mOrigin + startFraction * ray.mDirection, deltaFraction * ray.mDirection);

					// Cast another ray
					RayCastResult invertedHit = new();
					invertedHit.mFraction = 1.0f;
					if (CastRay(invertedRay, subShapeIDCreator, ref invertedHit)
						&& invertedHit.mFraction > 0.0f) // Ignore hits with fraction 0, this means the ray ends inside the object and we don't want to report it as a back facing hit
					{
						// Invert fraction and rescale it to the fraction of the original ray
						invertedHit.mFraction = hit.mFraction + (invertedHit.mFraction - 1.0f) * deltaFraction;
						invertedHit.mBodyID = TransformedShape.sGetBodyID(collector.GetContext());
						collector.AddHit(invertedHit);
					}
				}
			}
		}
	}

	public override void CollidePoint(Vec3Arg inPoint, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter = null)
	{
		// Test shape filter
		shapeFilter ??= new ShapeFilter();
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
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
				PointConvexSupport point = new() { mPoint = inPoint };

				// Test intersection
				System.Runtime.CompilerServices.Unsafe.SkipInit(out GJKClosestPoint gjk); gjk.Init(); // Port: the source leaves the simplex arrays uninitialised
				Vec3 v = inPoint;
				if (gjk.Intersects(ref support, ref point, cDefaultCollisionTolerance, ref v))
					collector.AddHit(new CollidePointResult { mBodyID = TransformedShape.sGetBodyID(collector.GetContext()), mSubShapeID2 = subShapeIDCreator.GetID() });
			}
			finally
			{
				buffer.Release(); // Port: end of scope of the C++ buffer
			}
		}
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext context, in AABox box, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale) =>
		// static_assert(sizeof(CSGetTrianglesContext) <= sizeof(GetTrianglesContext), "GetTrianglesContext too small");
		// JPH.Assert(IsAligned(&ioContext, alignof(CSGetTrianglesContext)));
		context.mData = new CSGetTrianglesContext(this, positionCOM, rotation, scale);

	// See Shape::GetTrianglesNext
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int maxTrianglesRequested, Span<Float3> triangleVertices, Span<PhysicsMaterial> materials = default)
	{
		JPH.Assert(maxTrianglesRequested >= cGetTrianglesMinTrianglesRequested);

		ref CSGetTrianglesContext context = ref Unsafe.Unbox<CSGetTrianglesContext>(ioContext.mData);

		int totalNumVertices = ((int)(sUnitSphereTriangles.size() - context.mCurrentVertex) < maxTrianglesRequested * 3 ? (int)(sUnitSphereTriangles.size() - context.mCurrentVertex) : maxTrianglesRequested * 3);

		int outVertex = 0;
		if (context.mIsInsideOut)
		{
			// Store triangles flipped
			for (int v = (int)context.mCurrentVertex, vEnd = (int)context.mCurrentVertex + totalNumVertices; v < vEnd; v += 3)
			{
				(context.mLocalToWorld * context.mSupport.GetSupport(sUnitSphereTriangles[v])).StoreFloat3(out triangleVertices[outVertex++]);
				(context.mLocalToWorld * context.mSupport.GetSupport(sUnitSphereTriangles[v + 2])).StoreFloat3(out triangleVertices[outVertex++]);
				(context.mLocalToWorld * context.mSupport.GetSupport(sUnitSphereTriangles[v + 1])).StoreFloat3(out triangleVertices[outVertex++]);
			}
		}
		else
		{
			// Store triangles
			for (int v = (int)context.mCurrentVertex, vEnd = (int)context.mCurrentVertex + totalNumVertices; v < vEnd; v += 3)
			{
				(context.mLocalToWorld * context.mSupport.GetSupport(sUnitSphereTriangles[v])).StoreFloat3(out triangleVertices[outVertex++]);
				(context.mLocalToWorld * context.mSupport.GetSupport(sUnitSphereTriangles[v + 1])).StoreFloat3(out triangleVertices[outVertex++]);
				(context.mLocalToWorld * context.mSupport.GetSupport(sUnitSphereTriangles[v + 2])).StoreFloat3(out triangleVertices[outVertex++]);
			}
		}

		context.mCurrentVertex += (size_t)totalNumVertices;
		int totalNumTriangles = totalNumVertices / 3;

		// Store materials
		if (!materials.IsEmpty)
		{
			PhysicsMaterial material = GetMaterial();
			for (int m = 0; m < totalNumTriangles; ++m)
				materials[m] = material;
		}

		return totalNumTriangles;
	}

	// See Shape::GetSubmergedVolume
	public override void GetSubmergedVolume(Mat44Arg centerOfMassTransform, Vec3Arg scale, in Plane surface, out float totalVolume, out float submergedVolume, out Vec3 centerOfBuoyancy
#if JPH_DEBUG_RENDERER
		, RVec3Arg baseOffset
#endif
	)
	{
		// Calculate total volume
		Vec3 absScale = scale.Abs();
		Vec3 extent = GetLocalBounds().GetExtent() * absScale;
		totalVolume = 8.0f * extent.GetX() * extent.GetY() * extent.GetZ();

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
		PolyhedronSubmergedVolumeCalculator submergedVolCalc = new(centerOfMassTransform * Mat44.sScale(extent), points, Unsafe.SizeOf<Vec3>(), surface, buffer
#if JPH_DEBUG_RENDERER
			, baseOffset
#endif
		);

		if (submergedVolCalc.AreAllAbove())
		{
			// We're above the water
			submergedVolume = 0.0f;
			centerOfBuoyancy = Vec3.sZero();
		}
		else if (submergedVolCalc.AreAllBelow())
		{
			// We're fully submerged
			submergedVolume = totalVolume;
			centerOfBuoyancy = centerOfMassTransform.GetTranslation();
		}
		else
		{
			// Calculate submerged volume
			int referencePointBit = 1 << submergedVolCalc.GetReferencePointIdx();
			foreach (int[] f in faces)
			{
				// Test if this face includes the reference point
				if ((f[4] & referencePointBit) == 0)
				{
					// Triangulate the face (a quad)
					submergedVolCalc.AddFace(f[0], f[1], f[2]);
					submergedVolCalc.AddFace(f[0], f[2], f[3]);
				}
			}

			submergedVolCalc.GetResult(out submergedVolume, out centerOfBuoyancy);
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
		public abstract Vec3 GetSupport(Vec3Arg direction);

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
		public SupportRef(Support support) { _support = support; }

		public Vec3 GetSupport(Vec3Arg direction) => _support.GetSupport(direction);

		private readonly Support _support;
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
		private SupportBufferStorage _storage;
		private bool _fromThreadPool;

		/// <summary>Port: a buffer whose Support objects are reused from this thread's pool. Call Release() where the C++ buffer goes out of scope.</summary>
		public static SupportBuffer sFromThreadPool()
		{
			SupportBuffer buffer = new();
			buffer._fromThreadPool = true;
			return buffer;
		}

		/// <summary>Port: two buffers from this thread's pool for one thread-static lookup (the lookup costs a helper call chain under Native AOT on macOS). Call Release() on each where the C++ buffers go out of scope.</summary>
		public static void sFromThreadPool(out SupportBuffer buffer1, out SupportBuffer buffer2)
		{
			SupportBufferStorage.sAcquirePair(out SupportBufferStorage storage1, out SupportBufferStorage storage2);
			buffer1 = new SupportBuffer { _storage = storage1, _fromThreadPool = true };
			buffer2 = new SupportBuffer { _storage = storage2, _fromThreadPool = true };
		}

		/// <summary>Port: the placement new of the source. Returns the object of type T that this buffer holds; the caller must Init it.</summary>
		// Port: inlined so that T is exact at each call site; as shared generic code the TypeIndex<T> and new T() lookups go through the generic dictionary
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public T Construct<T>() where T : Support, new()
		{
			if (!_fromThreadPool)
				return new T();
			_storage ??= SupportBufferStorage.sAcquire();
			return _storage.Get<T>();
		}

		/// <summary>Port: end of the buffer's scope in the source. Returns the storage to this thread's pool.</summary>
		public void Release()
		{
			if (_storage != null)
			{
				SupportBufferStorage.sRelease(_storage);
				_storage = null;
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

		private static readonly object sTypeLock = new();

		private Support[] _objects = new Support[16];
		private bool _inUse;

		public static SupportBufferStorage sAcquire()
		{
			List<SupportBufferStorage> pool = sPool ??= new List<SupportBufferStorage>();
			foreach (SupportBufferStorage s in pool)
				if (!s._inUse)
				{
					s._inUse = true;
					return s;
				}
			SupportBufferStorage storage = new();
			storage._inUse = true;
			pool.Add(storage);
			return storage;
		}

		// Port: two storages for one thread-static lookup
		public static void sAcquirePair(out SupportBufferStorage storage1, out SupportBufferStorage storage2)
		{
			List<SupportBufferStorage> pool = sPool ??= new List<SupportBufferStorage>();
			SupportBufferStorage first = null;
			for (int i = 0; i < pool.Count; ++i)
			{
				SupportBufferStorage s = pool[i];
				if (s._inUse)
					continue;
				s._inUse = true;
				if (first == null)
					first = s;
				else
				{
					storage1 = first;
					storage2 = s;
					return;
				}
			}
			storage1 = first ?? sNew(pool);
			storage2 = sNew(pool);
		}

		[MethodImpl(MethodImplOptions.NoInlining)]
		private static SupportBufferStorage sNew(List<SupportBufferStorage> pool)
		{
			SupportBufferStorage storage = new();
			storage._inUse = true;
			pool.Add(storage);
			return storage;
		}

		public static void sRelease(SupportBufferStorage storage)
		{
			JPH.Assert(storage._inUse);
			storage._inUse = false;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public T Get<T>() where T : Support, new()
		{
			int index = TypeIndex<T>.sValue;
			if (index == 0)
				index = sAssignIndex<T>();
			index--;
			Support[] objects = _objects;
			Support obj = (uint)index < (uint)objects.Length ? objects[index] : null;
			if (obj == null)
				return Create<T>(index);
			return System.Runtime.CompilerServices.Unsafe.As<T>(obj);
		}

		// Port: the miss path, kept out of Get<T> so that Get<T> stays small enough to inline
		[MethodImpl(MethodImplOptions.NoInlining)]
		private T Create<T>(int index) where T : Support, new()
		{
			if (index >= _objects.Length)
				Array.Resize(ref _objects, Math.Max(index + 1, 2 * _objects.Length));
			T obj = new();
			_objects[index] = obj;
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
	public abstract Support GetSupportFunction(ESupportMode mode, ref SupportBuffer buffer, Vec3Arg scale);

	/// <summary>
	/// Material of the shape
	/// </summary>
	public void SetMaterial(PhysicsMaterial material) => _material = material;

	public PhysicsMaterial GetMaterial() => _material ?? PhysicsMaterialRefC.sDefault;

	/// <summary>
	/// Set density of the shape (kg / m^3)
	/// </summary>
	public void SetDensity(float density) => _density = density;

	/// <summary>
	/// Get density of the shape (kg / m^3)
	/// </summary>
	public float GetDensity() => _density;

#if JPH_DEBUG_RENDERER
	// See Shape::DrawGetSupportFunction
	public override void DrawGetSupportFunction(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale, ColorArg color, bool drawSupportDirection)
	{
		// Get the support function with convex radius
		SupportBuffer buffer = new SupportBuffer();
		Support support = GetSupportFunction(ESupportMode.ExcludeConvexRadius, ref buffer, scale);
		AddConvexRadius<Support> addConvex = new AddConvexRadius<Support>(support, support.GetConvexRadius());

		// Draw the shape
		DebugRenderer.Geometry geometry = renderer.CreateTriangleGeometryForConvex((Vec3Arg inDirection) => new AddConvexRadius<Support>(support, support.GetConvexRadius()).GetSupport(inDirection));
		AABox bounds = geometry.mBounds.Transformed(centerOfMassTransform);
		float lodScaleSq = geometry.mBounds.GetExtent().LengthSq();
		renderer.DrawGeometry(centerOfMassTransform, bounds, lodScaleSq, color, geometry);

		if (drawSupportDirection)
		{
			// Iterate on all directions and draw the support point and an arrow in the direction that was sampled to test if the support points make sense
			foreach (Vec3 v in Vec3.sUnitSphere)
			{
				Vec3 direction = 0.05f * v;
				Vec3 pos = addConvex.GetSupport(direction);
				RVec3 from = centerOfMassTransform * pos;
				RVec3 to = centerOfMassTransform * (pos + direction);
				renderer.DrawMarker(from, Color.sWhite, 0.001f);
				renderer.DrawArrow(from, to, Color.sWhite, 0.001f);
			}
		}
	}

	// See Shape::DrawGetSupportingFace
	public override void DrawGetSupportingFace(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale)
	{
		// Sample directions and map which faces belong to which directions
		// using FaceToDirection = UnorderedMap<SupportingFace, Array<Vec3>>;
		UnorderedMap<StaticArray<Vec3, Storage_32<Vec3>>, List<Vec3>> faces = new UnorderedMap<StaticArray<Vec3, Storage_32<Vec3>>, List<Vec3>>();
		foreach (Vec3 v in Vec3.sUnitSphere)
		{
			Vec3 direction = 0.05f * v;

			StaticArray<Vec3, Storage_32<Vec3>> face = new StaticArray<Vec3, Storage_32<Vec3>>();
			GetSupportingFace(new SubShapeID(), direction, scale, Mat44.sIdentity(), ref face);

			if (face.Count != 0)
			{
				JPH.Assert(face.Count >= 2, "The GetSupportingFace function should either return nothing or at least an edge");
				// Port: the source's operator [] default constructs the array; the C# indexer inserts null
				ref List<Vec3> faceDirections = ref faces[face];
				faceDirections ??= [];
				faceDirections.Add(direction);
			}
		}

		// Draw each face in a unique color and draw corresponding directions
		int colorIt = 0;
		foreach ((StaticArray<Vec3, Storage_32<Vec3>> Key, List<Vec3> Value) ftd in faces)
		{
			Color color = Color.sGetDistinctColor(colorIt++);

			// Create copy of face (key in map is read only)
			StaticArray<Vec3, Storage_32<Vec3>> face = ftd.Key;

			// Displace the face a little bit forward so it is easier to see
			Vec3 normal = face.Count >= 3 ? (face[2] - face[1]).Cross(face[0] - face[1]).NormalizedOr(Vec3.sZero()) : Vec3.sZero();
			Vec3 displacement = 0.001f * normal;

			// Transform face to world space and calculate center of mass
			Vec3 comLs = Vec3.sZero();
			foreach (ref Vec3 v in face.AsSpan())
			{
				v = centerOfMassTransform.Multiply3x3(v + displacement);
				comLs += v;
			}
			RVec3 com = centerOfMassTransform.GetTranslation() + comLs / (float)face.Count;

			// Draw the polygon and directions
			renderer.DrawWirePolygon(RMat44.sTranslation(centerOfMassTransform.GetTranslation()), ref face, color, face.Count >= 3 ? 0.001f : 0.0f);
			if (face.Count >= 3)
				renderer.DrawArrow(com, com + centerOfMassTransform.Multiply3x3(normal), color, 0.01f);
			foreach (ref Vec3 v in CollectionsMarshal.AsSpan(ftd.Value))
				renderer.DrawArrow(com, com + centerOfMassTransform.Multiply3x3(-v), color, 0.001f);
		}
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(_density);
	}

	public override void SaveMaterialState(PhysicsMaterialList materials)
	{
		materials.Clear();
		materials.Add(_material);
	}

	public override void RestoreMaterialState(ReadOnlySpan<PhysicsMaterialRefC> materials)
	{
		JPH.Assert(materials.Length == 1);
		_material = materials[0];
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
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref _density);
	}

	/// <summary>
	/// Vertex list that forms a unit sphere
	/// </summary>
	protected static readonly StaticArray<Vec3, Storage_384<Vec3>> sUnitSphereTriangles = ((Func<StaticArray<Vec3, Storage_384<Vec3>>>)(() =>
	{
		const int level = 2;

		StaticArray<Vec3, Storage_384<Vec3>> verts = new();
		GetTrianglesContextVertexList.sCreateHalfUnitSphereTop(ref verts, level);
		GetTrianglesContextVertexList.sCreateHalfUnitSphereBottom(ref verts, level);
		return verts;
	}))();

	// Class for GetTrianglesStart/Next
	private struct CSGetTrianglesContext
	{
		// Constructor
		public CSGetTrianglesContext(ConvexShape shape, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale)
		{
			mLocalToWorld = Mat44.sRotationTranslation(rotation, positionCOM) * Mat44.sScale(scale);
			mIsInsideOut = ScaleHelpers.IsInsideOut(scale);
			mSupport = shape.GetSupportFunction(ESupportMode.IncludeConvexRadius, ref mSupportBuffer, Vec3.sOne());
		}

		public CSGetTrianglesContext() { }

		public SupportBuffer mSupportBuffer = new();
		public Support mSupport;
		public Mat44 mLocalToWorld;
		public bool mIsInsideOut;
		public size_t mCurrentVertex = 0;
	}

	// Helper functions called by CollisionDispatch
	// Perf: locals are not zeroed on entry (the C++ leaves them uninitialised); every local here is written before it is read and none is stackalloc
	[System.Runtime.CompilerServices.SkipLocalsInit]
	private static void sCollideConvexVsConvex(Shape inShape1, Shape inShape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		// Get the shapes
		JPH.Assert(inShape1.GetType() == EShapeType.Convex);
		JPH.Assert(inShape2.GetType() == EShapeType.Convex);
		ConvexShape shape1 = JPH.sStaticCast<ConvexShape>(inShape1);
		ConvexShape shape2 = JPH.sStaticCast<ConvexShape>(inShape2);

		// Get transforms
		Mat44 inverseTransform1 = centerOfMassTransform1.InversedRotationTranslation();
		Mat44 transform2To1 = inverseTransform1 * centerOfMassTransform2;

		// Get bounding boxes
		float maxSeparationDistance = collideShapeSettings.mMaxSeparationDistance;
		AABox shape1Bbox = shape1.GetLocalBounds().Scaled(scale1);
		shape1Bbox.ExpandBy(Vec3.sReplicate(maxSeparationDistance));
		AABox shape2Bbox = shape2.GetLocalBounds().Scaled(scale2);

		// Check if they overlap
		if (!new OrientedBox(transform2To1, shape2Bbox).Overlaps(shape1Bbox))
			return;

		// Note: As we don't remember the penetration axis from the last iteration, and it is likely that shape2 is pushed out of
		// collision relative to shape1 by comparing their COM's, we use that as an initial penetration axis: shape2.com - shape1.com
		// This has been seen to improve performance by approx. 1% over using a fixed axis like (1, 0, 0).
		Vec3 penetrationAxis = transform2To1.GetTranslation();

		// Ensure that we do not pass in a near zero penetration axis
		if (penetrationAxis.IsNearZero())
			penetrationAxis = Vec3.sAxisX();

		Vec3 point1, point2;
		System.Runtime.CompilerServices.Unsafe.SkipInit(out EPAPenetrationDepth penDepth); penDepth.Init(); // Port: the source leaves the GJK simplex arrays uninitialised, a constructed struct zeroes them (228 bytes) per call

		// Perform GJK step
		// Port: the GJK step and the EPA step are separate methods so that this one has no exception region and none of the support wrapper structs
		// (which hold references, so RyuJIT zeroes them in the prolog), and the common case no longer pays for the EPA step's locals
		EPAPenetrationDepth.EStatus status = sCollideConvexVsConvexGJK(shape1, shape2, scale1, scale2, transform2To1, maxSeparationDistance, collideShapeSettings.mCollisionTolerance, ref penDepth, ref penetrationAxis, out point1, out point2);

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
					maxSeparationDistance = (1.0f < maxSeparationDistance ? 1.0f : maxSeparationDistance);

					if (!sCollideConvexVsConvexEPA(shape1, shape2, scale1, scale2, transform2To1, maxSeparationDistance, collideShapeSettings.mPenetrationTolerance, ref penDepth, out penetrationAxis, out point1, out point2))
						return;
					break;
				}
		}

		// Check if the penetration is bigger than the early out fraction
		float penetrationDepth = (point2 - point1).Length() - maxSeparationDistance;
		if (-penetrationDepth >= collector.GetEarlyOutFraction())
			return;

		// Correct point1 for the added separation distance
		float penetrationAxisLen = penetrationAxis.Length();
		if (penetrationAxisLen > 0.0f)
			point1 -= penetrationAxis * (maxSeparationDistance / penetrationAxisLen);

		// Convert to world space
		point1 = centerOfMassTransform1 * point1;
		point2 = centerOfMassTransform1 * point2;
		Vec3 penetrationAxisWorld = centerOfMassTransform1.Multiply3x3(penetrationAxis);

		// Create collision result
		CollideShapeResult result = new(point1, point2, penetrationAxisWorld, penetrationDepth, subShapeIDCreator1.GetID(), subShapeIDCreator2.GetID(), TransformedShape.sGetBodyID(collector.GetContext()));

		// Gather faces
		if (collideShapeSettings.mCollectFacesMode == ECollectFacesMode.CollectFaces)
		{
			// Get supporting face of shape 1
			shape1.GetSupportingFace(new SubShapeID(), -penetrationAxis, scale1, centerOfMassTransform1, ref result.mShape1Face);

			// Get supporting face of shape 2
			shape2.GetSupportingFace(new SubShapeID(), transform2To1.Multiply3x3Transposed(penetrationAxis), scale2, centerOfMassTransform2, ref result.mShape2Face);
		}

		// Notify the collector
		collector.AddHit(result);
	}

	// Port: the GJK step of sCollideConvexVsConvex (the scope of the source's excluding-convex-radius support buffers), see there
	[System.Runtime.CompilerServices.SkipLocalsInit]
	private static EPAPenetrationDepth.EStatus sCollideConvexVsConvexGJK(ConvexShape shape1, ConvexShape shape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg transform2To1, float maxSeparationDistance, float collisionTolerance, ref EPAPenetrationDepth penDepth, ref Vec3 penetrationAxis, out Vec3 point1, out Vec3 point2)
	{
		// Create support function
		SupportBuffer.sFromThreadPool(out SupportBuffer buffer1ExclCvxRadius, out SupportBuffer buffer2ExclCvxRadius); // Port: both from one thread-static lookup
		Support shape1ExclCvxRadius = shape1.GetSupportFunction(ConvexShape.ESupportMode.ExcludeConvexRadius, ref buffer1ExclCvxRadius, scale1);
		Support shape2ExclCvxRadius = shape2.GetSupportFunction(ConvexShape.ESupportMode.ExcludeConvexRadius, ref buffer2ExclCvxRadius, scale2);

		// Transform shape 2 in the space of shape 1
		// Port: SupportRef gives the GJK step an unshared instantiation, see SupportRef
		SupportRef shape1ExclCvxRadiusRef = new(shape1ExclCvxRadius);
		TransformedConvexObject<SupportRef> transformed2ExclCvxRadius = new(transform2To1, new SupportRef(shape2ExclCvxRadius));

		// Perform GJK step
		EPAPenetrationDepth.EStatus status = penDepth.GetPenetrationDepthStepGJK(ref shape1ExclCvxRadiusRef, shape1ExclCvxRadius.GetConvexRadius() + maxSeparationDistance, ref transformed2ExclCvxRadius, shape2ExclCvxRadius.GetConvexRadius(), collisionTolerance, ref penetrationAxis, out point1, out point2);

		// Port: end of scope of the C++ buffers. No try/finally: only an assert failure can throw here, and then the storage merely stays in use
		buffer2ExclCvxRadius.Release();
		buffer1ExclCvxRadius.Release();
		return status;
	}

	// Port: the EPA step of sCollideConvexVsConvex (the Indeterminate case), kept out of line as it is rare and has an exception region
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
	[System.Runtime.CompilerServices.SkipLocalsInit]
	private static bool sCollideConvexVsConvexEPA(ConvexShape shape1, ConvexShape shape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg transform2To1, float maxSeparationDistance, float penetrationTolerance, ref EPAPenetrationDepth penDepth, out Vec3 penetrationAxis, out Vec3 point1, out Vec3 point2)
	{
		// Create support function
		SupportBuffer buffer1InclCvxRadius = SupportBuffer.sFromThreadPool(), buffer2InclCvxRadius = SupportBuffer.sFromThreadPool();
		try
		{
			Support shape1InclCvxRadius = shape1.GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, ref buffer1InclCvxRadius, scale1);
			Support shape2InclCvxRadius = shape2.GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, ref buffer2InclCvxRadius, scale2);

			// Add separation distance
			AddConvexRadius<Support> shape1AddMaxSeparationDistance = new(shape1InclCvxRadius, maxSeparationDistance);

			// Transform shape 2 in the space of shape 1
			TransformedConvexObject<Support> transformed2InclCvxRadius = new(transform2To1, shape2InclCvxRadius);

			// Perform EPA step
			return penDepth.GetPenetrationDepthStepEPA(ref shape1AddMaxSeparationDistance, ref transformed2InclCvxRadius, penetrationTolerance, out penetrationAxis, out point1, out point2);
		}
		finally
		{
			// Port: end of scope of the C++ buffers (the case block)
			buffer2InclCvxRadius.Release();
			buffer1InclCvxRadius.Release();
		}
	}

	private static void sCastConvexVsConvex(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3Arg scale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		// Only supported for convex shapes
		JPH.Assert(shapeCast.mShape.GetType() == EShapeType.Convex);
		ConvexShape castShape = JPH.sStaticCast<ConvexShape>(shapeCast.mShape);

		JPH.Assert(inShape.GetType() == EShapeType.Convex);
		ConvexShape shape = JPH.sStaticCast<ConvexShape>(inShape);

		// Determine if we want to use the actual shape or a shrunken shape with convex radius
		ConvexShape.ESupportMode supportMode = shapeCastSettings.mUseShrunkenShapeAndConvexRadius ? ConvexShape.ESupportMode.ExcludeConvexRadius : ConvexShape.ESupportMode.Default;

		// Create support function for shape to cast
		SupportBuffer castBuffer = SupportBuffer.sFromThreadPool();
		SupportBuffer targetBuffer = SupportBuffer.sFromThreadPool(); // Port: declared before the try so the finally can release it; the C++ declares it after cast_support
		try
		{
			Support castSupport = castShape.GetSupportFunction(supportMode, ref castBuffer, shapeCast.mScale);

			// Create support function for target shape
			Support targetSupport = shape.GetSupportFunction(supportMode, ref targetBuffer, scale);

			// Do a raycast against the result
			System.Runtime.CompilerServices.Unsafe.SkipInit(out EPAPenetrationDepth epa); epa.Init(); // Port: the source leaves the GJK simplex arrays uninitialised, a constructed struct zeroes them (228 bytes) per call
			float fraction = collector.GetEarlyOutFraction();
			Vec3 contactPointA = new(), contactPointB = new(), contactNormal = new();
			if (epa.CastShape(shapeCast.mCenterOfMassStart, shapeCast.mDirection, shapeCastSettings.mCollisionTolerance, shapeCastSettings.mPenetrationTolerance, ref castSupport, ref targetSupport, castSupport.GetConvexRadius() + shapeCastSettings.mExtraConvexRadius, targetSupport.GetConvexRadius(), shapeCastSettings.mReturnDeepestPoint, ref fraction, ref contactPointA, ref contactPointB, ref contactNormal)
				&& (shapeCastSettings.mBackFaceModeConvex == EBackFaceMode.CollideWithBackFaces
					|| contactNormal.Dot(shapeCast.mDirection) >= 0.0f)) // Test if backfacing
			{
				// Convert to world space
				contactPointA = centerOfMassTransform2 * contactPointA;
				contactPointB = centerOfMassTransform2 * contactPointB;
				Vec3 contactNormalWorld = centerOfMassTransform2.Multiply3x3(contactNormal);

				ShapeCastResult result = new(fraction, contactPointA, contactPointB, contactNormalWorld, false, subShapeIDCreator1.GetID(), subShapeIDCreator2.GetID(), TransformedShape.sGetBodyID(collector.GetContext()));

				// Early out if this hit is deeper than the collector's early out value
				if (fraction == 0.0f && -result.mPenetrationDepth >= collector.GetEarlyOutFraction())
					return;

				// Gather faces
				if (shapeCastSettings.mCollectFacesMode == ECollectFacesMode.CollectFaces)
				{
					// Get supporting face of shape 1
					Mat44 transform1To2 = shapeCast.mCenterOfMassStart;
					transform1To2.SetTranslation(transform1To2.GetTranslation() + fraction * shapeCast.mDirection);
					castShape.GetSupportingFace(new SubShapeID(), transform1To2.Multiply3x3Transposed(-contactNormal), shapeCast.mScale, centerOfMassTransform2 * transform1To2, ref result.mShape1Face);

					// Get supporting face of shape 2
					shape.GetSupportingFace(new SubShapeID(), contactNormal, scale, centerOfMassTransform2, ref result.mShape2Face);
				}

				collector.AddHit(result);
			}
		}
		finally
		{
			// Port: end of scope of the C++ buffers
			targetBuffer.Release();
			castBuffer.Release();
		}
	}

	// Properties

	/// <summary>
	/// Material assigned to this shape
	/// </summary>
	private PhysicsMaterial _material;

	/// <summary>
	/// Uniform density of the interior of the convex object (kg / m^3)
	/// </summary>
	private float _density = 1000.0f;
}
