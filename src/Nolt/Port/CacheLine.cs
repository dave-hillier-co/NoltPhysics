namespace Nolt;

// alignas(JPH_CACHE_LINE_SIZE) on a member. The runtime lays out the fields of a class, and of a struct that holds
// references, in an order of its own, and managed objects are not cache line aligned, so neither the attribute nor a
// padding field next to the member can be expressed directly. A member the source aligns is instead placed in a
// sequential block without references, between CacheLineBytes paddings, so no other field can share its cache line;
// the type reaches it through a ref property of the source's name.
[InlineArray(JPH_CACHE_LINE_SIZE)]
public struct CacheLineBytes
{
	private uint8 _element0;
}
