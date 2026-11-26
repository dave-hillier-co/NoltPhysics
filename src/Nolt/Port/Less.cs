namespace Nolt;

// The comparison parameter of the source's sort and heap templates (`template <class Iterator, class Compare>`).
// The source passes a lambda as a template argument, so the comparison is compiled into the algorithm. A delegate
// cannot be: every comparison is an indirect call and a capturing lambda allocates. A comparer is therefore a
// struct implementing ILess<T>, passed as a generic argument; the JIT specialises the algorithm for each struct.
// Invoke returns true when the first argument orders before the second.
public interface ILess<T>
{
	bool Invoke(T inLHS, T inRHS);
}

/// Adapts a delegate, for call sites that are not performance sensitive and keep the source's lambda
public readonly struct FuncLess<T> : ILess<T>
{
	private readonly Func<T, T, bool> mFunc;
	public FuncLess(Func<T, T, bool> inFunc) { mFunc = inFunc; }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public bool Invoke(T inLHS, T inRHS) => mFunc(inLHS, inRHS);
}

/// std::less: orders by the element type's own comparison
public readonly struct DefaultLess<T> : ILess<T> where T : IComparable<T>
{
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public bool Invoke(T inLHS, T inRHS) => inLHS.CompareTo(inRHS) < 0;
}
