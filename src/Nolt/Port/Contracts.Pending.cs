// Each contract interface is compiled once the types it mentions exist. The symbols are defined in
// Port.Symbols.props, which the port gate regenerates from port/symbols.json when a level is promoted.

using System;

namespace Nolt;

#if NOLT_HAS_ISupport
public interface ISupport
{
	Vec3 GetSupport(Vec3Arg direction);
}
#endif

#if NOLT_HAS_IQuadTreeVisitor
public interface IQuadTreeVisitor
{
	bool ShouldAbort();
	bool ShouldVisitNode(int stackTop);
	int VisitNodes(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 childNodeIDs, int stackTop);
	void VisitBody(in BodyID bodyID, int stackTop);
	void OnStackResized(size_t newStackSize);
}
#endif

#if NOLT_HAS_IHeightFieldVisitor
public interface IHeightFieldVisitor
{
	bool ShouldAbort();
	bool ShouldVisitRangeBlock(int stackTop);
	int VisitRangeBlock(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 properties, int stackTop);
	void VisitTriangle(uint x, uint y, uint triangle, Vec3Arg v0, Vec3Arg v1, Vec3Arg v2);
}
#endif

#if NOLT_HAS_INodeCodecVisitor
public interface INodeCodecVisitor<TTriangleContext>
{
	bool ShouldAbort();
	bool ShouldVisitNode(int stackTop);
	int VisitNodes(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 properties, int stackTop);
	void VisitTriangles(in TTriangleContext context, ReadOnlySpan<byte> triangles, int numTriangles, uint triangleBlockID);
}
#endif

#if NOLT_HAS_IMeshTriangleVisitor
public interface IMeshTriangleVisitor
{
	bool ShouldAbort();
	bool ShouldVisitNode(int stackTop);
	int VisitNodes(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 properties, int stackTop);
	void VisitTriangle(Vec3Arg v0, Vec3Arg v1, Vec3Arg v2, uint8 activeEdges, SubShapeID subShapeID2);
}
#endif

#if NOLT_HAS_IStaticCompoundVisitor
public interface IStaticCompoundVisitor
{
	bool ShouldAbort();
	bool ShouldVisitNode(int stackTop);
	int VisitNodes(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 properties, int stackTop);
	void VisitShape(in CompoundShape.SubShape subShape, uint32 subShapeIndex);
}
#endif

#if NOLT_HAS_IMutableCompoundVisitor
public interface IMutableCompoundVisitor<TResult>
{
	bool ShouldAbort();
	TResult TestBlock(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ);
	bool ShouldVisitBlock(TResult result);
	bool ShouldVisitSubShape(TResult result, uint indexInBlock);
	void VisitShape(in CompoundShape.SubShape subShape, uint32 subShapeIndex);
}
#endif

#if NOLT_HAS_IBinarySaveable
public interface IBinarySaveable<TSelf>
	where TSelf : class, IBinarySaveable<TSelf>
{
	void SaveBinaryState(StreamOut stream);
	static abstract Result<TSelf> sRestoreFromBinaryState(StreamIn stream);
}
#endif

#if NOLT_HAS_ICollectorContext
public interface ICollectorContext
{
	TransformedShape GetContext();
}
#endif

#if NOLT_HAS_IConstraintCallback
public interface IConstraintCallback
{
	void Invoke(Constraint constraint);
}
#endif

#if NOLT_HAS_IMotionPropertiesCallback
public interface IMotionPropertiesCallback
{
	void Invoke(MotionProperties motionProperties);
}
#endif
