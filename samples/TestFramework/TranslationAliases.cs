// The source's integer and argument aliases, which the translation keeps (conventions, section 7). The library replaced them
// with the types themselves (port/idioms.md); Idiomize does the same here once this project's translation is green, and then
// this file is deleted.
global using uint8 = byte;
global using uint16 = ushort;
global using uint32 = uint;
global using uint64 = ulong;
global using int32 = int;
global using int64 = long;
global using size_t = nuint;
global using BVec16Arg = Nolt.BVec16;
global using ColorArg = Nolt.Color;
global using DMat44Arg = Nolt.DMat44;
global using DVec3Arg = Nolt.DVec3;
global using Mat44Arg = Nolt.Mat44;
global using QuatArg = Nolt.Quat;
global using UVec4Arg = Nolt.UVec4;
global using Vec3Arg = Nolt.Vec3;
global using Vec4Arg = Nolt.Vec4;
