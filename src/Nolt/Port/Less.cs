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

// The comparison of std::lower_bound and std::upper_bound, whose two arguments have different types: an element and
// the value searched for. Same reason as ILess<T>: a capturing lambda here allocated a closure and a delegate per call.
public interface ILess<TLeft, TRight>
{
	bool Invoke(TLeft inLHS, TRight inRHS);
}

/// Adapts a delegate, for call sites that are not performance sensitive and keep the source's lambda
public readonly struct FuncLess<TLeft, TRight> : ILess<TLeft, TRight>
{
	private readonly Func<TLeft, TRight, bool> mFunc;
	public FuncLess(Func<TLeft, TRight, bool> inFunc) { mFunc = inFunc; }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public bool Invoke(TLeft inLHS, TRight inRHS) => mFunc(inLHS, inRHS);
}
