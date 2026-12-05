// Port: written by hand (type map entry "Ref<T>, RefConst<T> and raw pointers as hash keys"). The source hashes a Ref<T> or T* key
// by its address (Hash<Ref<T>> hashes GetPtr()); a managed reference has no address, so the key's identity hash stands in. Only the
// iteration order of the map depends on it, as in the source, where the address differs from run to run too.

namespace Nolt;

/// <summary>Hash of a class key by identity, the counterpart of the source's pointer hash</summary>
public readonly struct ReferenceHash<T> : IHashFunction<T> where T : class
{
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public ulong Invoke(in T key) => Hash((ulong)(uint)RuntimeHelpers.GetHashCode(key));
}

/// <summary>Equality of a class key by identity, the counterpart of comparing pointers</summary>
public readonly struct ReferenceKeyEqual<T> : IKeyEqual<T> where T : class
{
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public bool Invoke(in T key1, in T key2) => ReferenceEquals(key1, key2);
}
