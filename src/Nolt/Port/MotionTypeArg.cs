namespace Nolt;

// An EMotionType used as a non-type template argument (`template <EMotionType Type1, EMotionType Type2>`).
// The source instantiates such functions once per motion type pair and reaches them through a dispatch table, so
// every `if constexpr (Type1 == EMotionType::Dynamic)` is resolved at compile time. An ordinary parameter is tested
// at run time in every call. A function the source dispatches this way is therefore generic over a struct
// implementing IMotionTypeArg, and reads the value as Type1.Value; the JIT compiles one body per struct, with the
// tests folded, as the source's compiler does.
public interface IMotionTypeArg
{
	static abstract EMotionType Value { get; }
}

public struct MotionTypeStatic : IMotionTypeArg
{
	public static EMotionType Value { [MethodImpl(MethodImplOptions.AggressiveInlining)] get => EMotionType.Static; }
}

public struct MotionTypeKinematic : IMotionTypeArg
{
	public static EMotionType Value { [MethodImpl(MethodImplOptions.AggressiveInlining)] get => EMotionType.Kinematic; }
}

public struct MotionTypeDynamic : IMotionTypeArg
{
	public static EMotionType Value { [MethodImpl(MethodImplOptions.AggressiveInlining)] get => EMotionType.Dynamic; }
}
