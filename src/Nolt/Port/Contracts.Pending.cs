// Each contract interface is compiled once the types it mentions exist. The symbols are defined in
// Port.Symbols.props, which the port gate regenerates from port/symbols.json when a level is promoted.

using System;

namespace Nolt;

#if NOLT_HAS_ISupport
public interface ISupport
{
	Vec3 GetSupport(Vec3Arg inDirection);
}
#endif

#if NOLT_HAS_IQuadTreeVisitor
public interface IQuadTreeVisitor
{
	bool ShouldAbort();
	bool ShouldVisitNode(int inStackTop);
	int VisitNodes(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioChildNodeIDs, int inStackTop);
	void VisitBody(in BodyID inBodyID, int inStackTop);
	void OnStackResized(size_t inNewStackSize);
}
#endif

#if NOLT_HAS_IHeightFieldVisitor
public interface IHeightFieldVisitor
{
	bool ShouldAbort();
	bool ShouldVisitRangeBlock(int inStackTop);
	int VisitRangeBlock(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop);
	void VisitTriangle(uint inX, uint inY, uint inTriangle, Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2);
}
#endif

#if NOLT_HAS_INodeCodecVisitor
public interface INodeCodecVisitor<TTriangleContext>
{
	bool ShouldAbort();
	bool ShouldVisitNode(int inStackTop);
	int VisitNodes(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop);
	void VisitTriangles(in TTriangleContext ioContext, ReadOnlySpan<byte> inTriangles, int inNumTriangles, uint inTriangleBlockID);
}
#endif

#if NOLT_HAS_IMeshTriangleVisitor
public interface IMeshTriangleVisitor
{
	bool ShouldAbort();
	bool ShouldVisitNode(int inStackTop);
	int VisitNodes(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop);
	void VisitTriangle(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, SubShapeID inSubShapeID2);
}
#endif

#if NOLT_HAS_IStaticCompoundVisitor
public interface IStaticCompoundVisitor
{
	bool ShouldAbort();
	bool ShouldVisitNode(int inStackTop);
	int VisitNodes(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop);
	void VisitShape(in CompoundShape.SubShape inSubShape, uint32 inSubShapeIndex);
}
#endif

#if NOLT_HAS_IMutableCompoundVisitor
public interface IMutableCompoundVisitor<TResult>
{
	bool ShouldAbort();
	TResult TestBlock(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ);
	bool ShouldVisitBlock(TResult inResult);
	bool ShouldVisitSubShape(TResult inResult, uint inIndexInBlock);
	void VisitShape(in CompoundShape.SubShape inSubShape, uint32 inSubShapeIndex);
}
#endif

#if NOLT_HAS_IBinarySaveable
public interface IBinarySaveable<TSelf>
	where TSelf : class, IBinarySaveable<TSelf>
{
	void SaveBinaryState(StreamOut inStream);
	static abstract Result<TSelf> sRestoreFromBinaryState(StreamIn inStream);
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
	void Invoke(Constraint inConstraint);
}
#endif

#if NOLT_HAS_IMotionPropertiesCallback
public interface IMotionPropertiesCallback
{
	void Invoke(MotionProperties inMotionProperties);
}
#endif
