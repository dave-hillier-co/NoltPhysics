using System.Text;

namespace Nolt.Tests.Hand;

// Serializable test types, written the way translated units look: [Serialize(n)] in registration order, base classes through
// inheritance, Ref<T> as a plain reference. The same types exist in a C++ program built against Jolt that produced the reference
// streams below (see CppFullText and CppFullBinary).

public enum OSHandEnum : byte
{
	A,
	B,
	C
}

public struct OSHandStruct
{
	public OSHandStruct()
	{
	}

	[Serialize(0, "mX")]
	public float X = 0;

	[System.Runtime.CompilerServices.InlineArray(3)]
	public struct mIdx_Array
	{
		private uint _element0;
	}

	[Serialize(1, "mIdx")]
	public mIdx_Array Idx;
}

public class OSHandValueClass
{
	[Serialize(0, "mName")]
	public string Name = "";
}

public class OSHandBase
{
	[Serialize(0, "mUInt8")]
	public byte UInt8 = 0;
	[Serialize(1, "mUInt16")]
	public ushort UInt16 = 0;
	[Serialize(2, "mInt")]
	public int Int = 0;
	[Serialize(3, "mUInt32")]
	public uint UInt32 = 0;
	[Serialize(4, "mUInt64")]
	public ulong UInt64 = 0;
	[Serialize(5, "mFloat")]
	public float Float = 0;
	[Serialize(6, "mDouble")]
	public double Double = 0;
	[Serialize(7, "mBool")]
	public bool Bool = false;
	[Serialize(8, "mString")]
	public string String = "";
	[Serialize(9, "mFloat3")]
	public Float3 Float3 = new();
	[Serialize(10, "mFloat4")]
	public Float4 Float4 = new();
	[Serialize(11, "mDouble3")]
	public Double3 Double3 = new();
	[Serialize(12, "mVec3")]
	public Vec3 Vec3 = Vec3.Zero();
	[Serialize(13, "mDVec3")]
	public DVec3 DVec3 = DVec3.Zero();
	[Serialize(14, "mVec4")]
	public Vec4 Vec4 = Vec4.Zero();
	[Serialize(15, "mUVec4")]
	public UVec4 UVec4 = UVec4.Zero();
	[Serialize(16, "mQuat")]
	public Quat Quat = Quat.Identity();
	[Serialize(17, "mMat44")]
	public Mat44 Mat44 = Mat44.Identity();
	[Serialize(18, "mDMat44")]
	public DMat44 DMat44 = DMat44.Identity();
}

public class OSHandDerived : OSHandBase
{
	public struct Inner
	{
		public Inner()
		{
		}

		[Serialize(0, "mValue")]
		public int Value = 0;
	}

	[Serialize(0, "mEnum")]
	public OSHandEnum Enum = OSHandEnum.A;
	[Serialize(1, "mInts")]
	public List<int> Ints = new();
	[Serialize(2, "mBools")]
	public StaticArray<bool, Storage_10<bool>> Bools = new();
	[Serialize(3, "mFloats")]
	public float[] Floats = new float[3];
	[Serialize(4, "mNested")]
	public List<List<int>> Nested = new();
	[Serialize(5, "mStruct")]
	public OSHandStruct Struct = new();
	[Serialize(6, "mStructs")]
	public List<OSHandStruct> Structs = new();
	[Serialize(7)]
	public Inner mInner = new();
	[Serialize(8, "mValueClasses"), SerializeInstance]
	public List<OSHandValueClass> ValueClasses = new();
	[Serialize(9, "mRef")]
	public OSHandBase? Ref = null;
	[Serialize(10, "mRefConst")]
	public OSHandBase? RefConst = null;
	[Serialize(11, "mPointer"), SerializePointer]
	public OSHandDerived? Pointer = null;
	[Serialize(12, "mRefs")]
	public List<OSHandBase?> Refs = new();
}

public class OSHandSmall
{
	[Serialize(0, "mA")]
	public uint A = 0;
	[Serialize(1, "mName")]
	public string Name = "";
	[Serialize(2, "mNext")]
	public OSHandSmall? Next = null;
}

// C#-only types: a pointer inside a struct inside a struct inside a list or StaticArray, which is resolved after the struct was copied to its owner
public struct OSHandLinkInner
{
	public OSHandLinkInner()
	{
	}

	[Serialize(0, "mTarget")]
	public OSHandSmall? Target = null;
}

public struct OSHandLink
{
	public OSHandLink()
	{
	}

	[Serialize(0, "mId")]
	public int Id = 0;
	[Serialize(1, "mInner")]
	public OSHandLinkInner Inner = new();
}

public class OSHandHolder
{
	[Serialize(0, "mLinks")]
	public List<OSHandLink> Links = new();
	[Serialize(1, "mFixed")]
	public StaticArray<OSHandLink, Storage_4<OSHandLink>> Fixed = new();
	[Serialize(2, "mOwner")]
	public OSHandSmall? Owner = null;
}

// A struct that derives from another in the source, flattened: the base's members are repeated first, with the base's numbers
public struct OSHandKeyframe
{
	public OSHandKeyframe()
	{
	}

	// Members of OSHandJointState
	[Serialize(0, "mRotation")]
	public Quat Rotation = Quat.Identity();
	[Serialize(1, "mTranslation")]
	public Vec3 Translation = Vec3.Zero();

	// Members of OSHandKeyframe
	[Serialize(0, "mTime")]
	public float Time = 0;
}

// Members of members registered under an alias, as MotorSettings does with mSpringSettings.mMode, interleaved with ordinary attributes
public struct OSHandSpring
{
	public OSHandEnum Mode;
	public float Frequency;
	public float Damping;
}

public class OSHandMotor
{
	[Serialize(0, "mMinForce")]
	public float MinForce = 0;
	[SerializeMember(1, nameof(OSHandSpring.Mode), "mSpringMode")]
	[SerializeMember(2, nameof(OSHandSpring.Frequency), "mFrequency")]
	[SerializeMember(4, nameof(OSHandSpring.Damping), "mDamping")]
	public OSHandSpring Spring;
	[Serialize(3, "mMaxForce")]
	public float MaxForce = 0;
}

public class ObjectStreamHandTests
{
	// The serializable types of these tests, declared as the source declares them with JPH_IMPLEMENT_SERIALIZABLE_*
	static ObjectStreamHandTests()
	{
		PortRTTI.Declare<OSHandStruct>();
		PortRTTI.DeclareInlineArray<OSHandStruct.mIdx_Array>();
		PortRTTI.Declare<OSHandValueClass>();
		PortRTTI.Declare<OSHandBase>();
		PortRTTI.Declare<OSHandDerived>();
		PortRTTI.Declare<OSHandDerived.Inner>();
		PortRTTI.Declare<OSHandSmall>();
		PortRTTI.Declare<OSHandLinkInner>();
		PortRTTI.Declare<OSHandLink>();
		PortRTTI.Declare<OSHandHolder>();
		PortRTTI.Declare<OSHandKeyframe>();
		PortRTTI.Declare<OSHandSpring>();
		PortRTTI.Declare<OSHandMotor>();
	}

	private static void Register()
	{
		Factory.Instance ??= new Factory();
		Factory factory = Factory.Instance;
		factory.Register(typeof(OSHandDerived));
		factory.Register(typeof(OSHandSmall));
		factory.Register(typeof(OSHandHolder));
	}

	private static OSHandDerived CreateFull()
	{
		OSHandDerived a = new();
		OSHandDerived b = new();
		OSHandBase c = new();
		a.UInt8 = 0xab;
		a.UInt16 = 0xbeef;
		a.Int = -123456;
		a.UInt32 = 0xf1f2f3f4;
		a.UInt64 = 0xf5f6f7f8f9fafbfc;
		a.Float = 0.12345f;
		a.Double = DBL_EPSILON;
		a.Bool = true;
		a.String = "line\n\t\"quoted\" \\ end";
		a.Float3 = new Float3(1.5f, -2.25f, 1.0e-10f);
		a.Float4 = new Float4(3.14159274f, 100000000.0f, 1.0e-5f, -0.0f);
		a.Double3 = new Double3(0.1, 1.0e300, -2.5);
		a.Vec3 = new Vec3(6, 7, 8);
		a.DVec3 = new DVec3(7.000000001, 8, 9);
		a.Vec4 = new Vec4(9, 10, 11, 12);
		a.UVec4 = new UVec4(12, 11, 9, 0xffffffff);
		a.Quat = new Quat(0.1f, 0.2f, 0.3f, 0.9f);
		a.Mat44 = new Mat44(new Vec4(1.1f, 2, 3, 4), new Vec4(5, 6.5f, 7, 8), new Vec4(9, 10, 11.25f, 12), new Vec4(13, 14, 15, 16.125f));
		a.DMat44 = new DMat44(new Vec4(1, 0, 0, 0), new Vec4(0, 0.5f, 0, 0), new Vec4(0, 0, 2, 0), new DVec3(20.5, 21, 1.0e10 + 0.5));
		a.Enum = OSHandEnum.C;
		a.Ints = [1, 2, 3, -4, 5];
		a.Bools.push_back(true);
		a.Bools.push_back(false);
		a.Bools.push_back(true);
		a.Floats[0] = 1.0f;
		a.Floats[1] = 2.5f;
		a.Floats[2] = -3.0f;
		a.Nested = [[10, 11], [], [12, 13, 14]];
		a.Struct.X = 0.5f;
		a.Struct.Idx[0] = 1; a.Struct.Idx[1] = 2; a.Struct.Idx[2] = 3;
		OSHandStruct s1 = new(); s1.X = 1.25f; s1.Idx[0] = 4; s1.Idx[1] = 5; s1.Idx[2] = 6;
		OSHandStruct s2 = new(); s2.X = 2.5f; s2.Idx[0] = 7; s2.Idx[1] = 8; s2.Idx[2] = 9;
		a.Structs = [s1, s2];
		a.mInner.Value = 42;
		a.ValueClasses = [new OSHandValueClass { Name = "a" }, new OSHandValueClass { Name = "value" }];
		a.Ref = b;
		a.RefConst = c;
		a.Pointer = b;
		a.Refs = [b, c, null, a];

		b.Float = 4.5f;
		b.String = "value";
		b.Ref = a;

		c.Int = 7;
		return a;
	}

	private static void CompareBase(OSHandBase expected, OSHandBase actual)
	{
		Xunit.Assert.Equal(expected.GetType(), actual.GetType());
		Xunit.Assert.Equal(expected.UInt8, actual.UInt8);
		Xunit.Assert.Equal(expected.UInt16, actual.UInt16);
		Xunit.Assert.Equal(expected.Int, actual.Int);
		Xunit.Assert.Equal(expected.UInt32, actual.UInt32);
		Xunit.Assert.Equal(expected.UInt64, actual.UInt64);
		Xunit.Assert.Equal(BitConverter.SingleToUInt32Bits(expected.Float), BitConverter.SingleToUInt32Bits(actual.Float));
		Xunit.Assert.Equal(BitConverter.DoubleToUInt64Bits(expected.Double), BitConverter.DoubleToUInt64Bits(actual.Double));
		Xunit.Assert.Equal(expected.Bool, actual.Bool);
		Xunit.Assert.Equal(expected.String, actual.String);
		Xunit.Assert.True(expected.Float3 == actual.Float3);
		Xunit.Assert.True(expected.Float4 == actual.Float4);
		Xunit.Assert.Equal(BitConverter.SingleToUInt32Bits(expected.Float4.w), BitConverter.SingleToUInt32Bits(actual.Float4.w)); // -0
		Xunit.Assert.True(expected.Double3 == actual.Double3);
		Xunit.Assert.True(expected.Vec3 == actual.Vec3);
		Xunit.Assert.True(expected.DVec3 == actual.DVec3);
		Xunit.Assert.True(expected.Vec4 == actual.Vec4);
		Xunit.Assert.True(expected.UVec4 == actual.UVec4);
		Xunit.Assert.True(expected.Quat == actual.Quat);
		Xunit.Assert.True(expected.Mat44 == actual.Mat44);
		Xunit.Assert.True(expected.DMat44 == actual.DMat44);
	}

	private static void CompareFull(OSHandDerived expected, OSHandDerived actual)
	{
		CompareBase(expected, actual);
		Xunit.Assert.Equal(expected.Enum, actual.Enum);
		Xunit.Assert.Equal(expected.Ints, actual.Ints);
		Xunit.Assert.True(expected.Bools == actual.Bools);
		Xunit.Assert.Equal(expected.Floats, actual.Floats);
		Xunit.Assert.Equal(expected.Nested.Count, actual.Nested.Count);
		for (int i = 0; i < expected.Nested.Count; ++i)
			Xunit.Assert.Equal(expected.Nested[i], actual.Nested[i]);
		CompareStruct(expected.Struct, actual.Struct);
		Xunit.Assert.Equal(expected.Structs.Count, actual.Structs.Count);
		for (int i = 0; i < expected.Structs.Count; ++i)
			CompareStruct(expected.Structs[i], actual.Structs[i]);
		Xunit.Assert.Equal(expected.mInner.Value, actual.mInner.Value);
		Xunit.Assert.Equal(expected.ValueClasses.Count, actual.ValueClasses.Count);
		for (int i = 0; i < expected.ValueClasses.Count; ++i)
			Xunit.Assert.Equal(expected.ValueClasses[i].Name, actual.ValueClasses[i].Name);
	}

	private static void CompareStruct(in OSHandStruct expected, in OSHandStruct actual)
	{
		Xunit.Assert.Equal(expected.X, actual.X);
		for (int i = 0; i < 3; ++i)
			Xunit.Assert.Equal(expected.Idx[i], actual.Idx[i]);
	}

	// The object graph of CreateFull: a -> b (mRef, mPointer, mRefs[0]), b -> a (cycle), a -> c (mRefConst, mRefs[1]), a -> a (mRefs[3])
	private static void CompareGraph(OSHandDerived expected, OSHandDerived actual)
	{
		CompareFull(expected, actual);
		OSHandDerived b = Xunit.Assert.IsType<OSHandDerived>(actual.Ref);
		Xunit.Assert.NotSame(expected.Ref, b);
		CompareFull((OSHandDerived)expected.Ref!, b);
		Xunit.Assert.Same(b, actual.Pointer);
		Xunit.Assert.Same(actual, b.Ref);
		Xunit.Assert.Null(b.Pointer);
		OSHandBase c = Xunit.Assert.IsType<OSHandBase>(actual.RefConst);
		CompareBase(expected.RefConst!, c);
		Xunit.Assert.Equal(4, actual.Refs.Count);
		Xunit.Assert.Same(b, actual.Refs[0]);
		Xunit.Assert.Same(c, actual.Refs[1]);
		Xunit.Assert.Null(actual.Refs[2]);
		Xunit.Assert.Same(actual, actual.Refs[3]);
	}

	private static byte[] Write<T>(T inObject, ObjectStream.StreamType type)
	{
		using MemoryStream stream = new();
		Xunit.Assert.True(ObjectStreamOut.sWriteObject(stream, type, inObject));
		return stream.ToArray();
	}

	private static T Read<T>(byte[] data) where T : class
	{
		using MemoryStream stream = new(data);
		Xunit.Assert.True(ObjectStreamIn.sReadObject(stream, out T? result));
		return result!;
	}

	[Fact]
	public void TextRoundTrip()
	{
		Register();
		OSHandDerived a = CreateFull();
		OSHandDerived r = Read<OSHandDerived>(Write(a, ObjectStream.StreamType.Text));
		CompareGraph(a, r);
	}

	[Fact]
	public void BinaryRoundTrip()
	{
		Register();
		OSHandDerived a = CreateFull();
		OSHandDerived r = Read<OSHandDerived>(Write(a, ObjectStream.StreamType.Binary));
		CompareGraph(a, r);
	}

	[Fact]
	public void StringBuilderRoundTrip()
	{
		Register();
		OSHandDerived a = CreateFull();
		foreach (ObjectStream.StreamType type in new[] { ObjectStream.StreamType.Text, ObjectStream.StreamType.Binary })
		{
			StringBuilder stream = new();
			Xunit.Assert.True(ObjectStreamOut.sWriteObject(stream, type, a));
			Xunit.Assert.True(ObjectStreamIn.sReadObject(stream, out OSHandDerived? r));
			CompareGraph(a, r!);
		}
	}

	[Fact]
	public void FileRoundTrip()
	{
		Register();
		OSHandDerived a = CreateFull();
		string path = Path.Combine(Path.GetTempPath(), "ObjectStreamHandTests_" + Guid.NewGuid().ToString("N") + ".bos");
		try
		{
			Xunit.Assert.True(ObjectStreamOut.sWriteObject(path, ObjectStream.StreamType.Binary, a));
			Xunit.Assert.True(ObjectStreamIn.sReadObject(path, out OSHandDerived? r));
			CompareGraph(a, r!);
		}
		finally
		{
			File.Delete(path);
		}
		Xunit.Assert.False(ObjectStreamIn.sReadObject(path, out OSHandDerived? missing));
		Xunit.Assert.Null(missing);
	}

	private static OSHandSmall CreateSmall()
	{
		OSHandSmall b = new() { A = 2, Name = "ab" };
		return new OSHandSmall { A = 1, Name = "ab", Next = b };
	}

	// What ObjectStreamTextOut writes for CreateSmall, derived from ObjectStreamOut.cpp and ObjectStreamTextOut.cpp
	private const string SmallText =
		"TOS 1.00" +
		"\r\n\r\ndeclare OSHandSmall 3" +
		"\r\n  mA uint32" +
		"\r\n  mName string" +
		"\r\n  mNext instance OSHandSmall " +
		"\r\n\r\nobject OSHandSmall 00000001" +
		"\r\n  1" +
		"\r\n  \"ab\"" +
		"\r\n  00000002" +
		"\r\n\r\nobject OSHandSmall 00000002" +
		"\r\n  2" +
		"\r\n  \"ab\"" +
		"\r\n  00000000";

	[Fact]
	public void TextMatchesSourceWriter()
	{
		Register();
		Xunit.Assert.Equal(SmallText, Encoding.ASCII.GetString(Write(CreateSmall(), ObjectStream.StreamType.Text)));
	}

	private static void Add(List<byte> bytes, uint value)
	{
		bytes.Add((byte)value);
		bytes.Add((byte)(value >> 8));
		bytes.Add((byte)(value >> 16));
		bytes.Add((byte)(value >> 24));
	}

	private static void Add(List<byte> bytes, string inString)
	{
		Add(bytes, (uint)inString.Length);
		bytes.AddRange(Encoding.ASCII.GetBytes(inString));
	}

	[Fact]
	public void BinaryMatchesSourceWriter()
	{
		Register();

		// What ObjectStreamBinaryOut writes for CreateSmall: EOSDataType as 4 bytes (Declare 0, Object 1, Instance 2, T_uint32 8, T_String 12),
		// a new string as its length and bytes, a repeated one as its id (0x80000000 for the first string written)
		List<byte> expected = new();
		expected.AddRange(Encoding.ASCII.GetBytes("BOS 1.00"));
		Add(expected, 0);						// Declare
		Add(expected, "OSHandSmall");			// 0x80000000
		Add(expected, 3);						// Attribute count
		Add(expected, "mA");					// 0x80000001
		Add(expected, 8);						// T_uint32
		Add(expected, "mName");					// 0x80000002
		Add(expected, 12);						// T_String
		Add(expected, "mNext");					// 0x80000003
		Add(expected, 2);						// Instance (a Ref<T> declares as an instance)
		Add(expected, 0x80000000);				// "OSHandSmall"
		Add(expected, 1);						// Object
		Add(expected, 0x80000000);				// "OSHandSmall"
		Add(expected, 1);						// Identifier
		Add(expected, 1);						// mA
		Add(expected, "ab");					// mName, 0x80000004
		Add(expected, 2);						// mNext
		Add(expected, 1);						// Object
		Add(expected, 0x80000000);				// "OSHandSmall"
		Add(expected, 2);						// Identifier
		Add(expected, 2);						// mA
		Add(expected, 0x80000004);				// mName "ab"
		Add(expected, 0);						// mNext: null

		Xunit.Assert.Equal(expected.ToArray(), Write(CreateSmall(), ObjectStream.StreamType.Binary));
	}

	[Fact]
	public void TextMatchesCppOutput()
	{
		Register();
		Xunit.Assert.Equal(CppFullText, Encoding.UTF8.GetString(Write(CreateFull(), ObjectStream.StreamType.Text)));
	}

	[Fact]
	public void BinaryMatchesCppOutput()
	{
		Register();
		Xunit.Assert.Equal(Convert.FromBase64String(CppFullBinary), Write(CreateFull(), ObjectStream.StreamType.Binary));
	}

	[Fact]
	public void ReadsCppOutput()
	{
		Register();
		OSHandDerived a = CreateFull();
		CompareGraph(a, Read<OSHandDerived>(Encoding.UTF8.GetBytes(CppFullText)));
		CompareGraph(a, Read<OSHandDerived>(Convert.FromBase64String(CppFullBinary)));
	}

	[Fact]
	public void ReadSkipsUnknownAndToleratesMissingAttributes()
	{
		Register();

		// mExtra is not an attribute of OSHandSmall, mName is declared with another type, mOther is an instance of an unknown class
		// and mNext is not in the stream at all
		string text =
			"TOS 1.00" +
			"\r\n\r\ndeclare OSHandNotRegistered 1" +
			"\r\n  mV int" +
			"\r\n\r\ndeclare OSHandSmall 5" +
			"\r\n  mA uint32" +
			"\r\n  mExtra array float" +
			"\r\n  mOther instance OSHandNotRegistered " +
			"\r\n  mName string" +
			"\r\n  mUnused uint64" +
			"\r\n\r\nobject OSHandSmall 00000001" +
			"\r\n  5" +
			"\r\n  2" +
			"\r\n    1.5" +
			"\r\n    2.5" +
			"\r\n    9" +
			"\r\n  \"hello\"" +
			"\r\n  18446744073709551615";
		OSHandSmall r = Read<OSHandSmall>(Encoding.ASCII.GetBytes(text));
		Xunit.Assert.Equal(5u, r.A);
		Xunit.Assert.Equal("hello", r.Name);
		Xunit.Assert.Null(r.Next);

		// An attribute with a type that does not match is skipped, the member keeps its default
		string mismatch =
			"TOS 1.00" +
			"\r\n\r\ndeclare OSHandSmall 2" +
			"\r\n  mA float" +
			"\r\n  mName string" +
			"\r\n\r\nobject OSHandSmall 00000001" +
			"\r\n  5.5" +
			"\r\n  \"x\"";
		OSHandSmall m = Read<OSHandSmall>(Encoding.ASCII.GetBytes(mismatch));
		Xunit.Assert.Equal(0u, m.A);
		Xunit.Assert.Equal("x", m.Name);
	}

	[Fact]
	public void ReadRejectsBadHeaderAndVersion()
	{
		Register();
		using (MemoryStream s = new(Encoding.ASCII.GetBytes("XOS 1.00")))
			Xunit.Assert.False(ObjectStreamIn.sReadObject(s, out OSHandSmall? _));
		using (MemoryStream s = new(Encoding.ASCII.GetBytes("TOS 2.00\r\n")))
			Xunit.Assert.False(ObjectStreamIn.sReadObject(s, out OSHandSmall? _));
		using (MemoryStream s = new(Encoding.ASCII.GetBytes("TOS 1.01\r\n")))
			Xunit.Assert.False(ObjectStreamIn.sReadObject(s, out OSHandSmall? _));

		// Main object of another type
		Xunit.Assert.False(ObjectStreamIn.sReadObject(new MemoryStream(Encoding.ASCII.GetBytes(SmallText)), out OSHandDerived? wrong));
		Xunit.Assert.Null(wrong);
	}

	[Fact]
	public void PointerInsideStructInsideListIsResolved()
	{
		Register();
		OSHandSmall owner = CreateSmall();
		OSHandHolder holder = new() { Owner = owner };
		holder.Links.Add(new OSHandLink { Id = 1, Inner = new OSHandLinkInner { Target = owner.Next } });
		holder.Links.Add(new OSHandLink { Id = 2, Inner = new OSHandLinkInner { Target = owner } });
		holder.Fixed.push_back(new OSHandLink { Id = 3, Inner = new OSHandLinkInner { Target = owner } });

		foreach (ObjectStream.StreamType type in new[] { ObjectStream.StreamType.Text, ObjectStream.StreamType.Binary })
		{
			OSHandHolder r = Read<OSHandHolder>(Write(holder, type));
			OSHandSmall o = r.Owner!;
			Xunit.Assert.Equal(2, r.Links.Count);
			Xunit.Assert.Equal(1, r.Links[0].Id);
			Xunit.Assert.Same(o.Next, r.Links[0].Inner.Target);
			Xunit.Assert.Same(o, r.Links[1].Inner.Target);
			Xunit.Assert.Equal(1u, r.Fixed.size());
			Xunit.Assert.Equal(3, r.Fixed[0].Id);
			Xunit.Assert.Same(o, r.Fixed[0].Inner.Target);
		}
	}

	[Fact]
	public void FlattenedStructKeepsBaseAttributesFirst()
	{
		SerializableAttribute[] attributes = SerializableAttribute.GetAttributes(typeof(OSHandKeyframe));
		Xunit.Assert.Equal(new[] { "mRotation", "mTranslation", "mTime" }, Array.ConvertAll(attributes, a => a.GetName()));
	}

	// The types TypeDeclarations.cpp declares carry their attribute lists in SerializableAttribute, by stream name and field
	[Theory]
	[InlineData(typeof(Color), new[] { "r", "g", "b", "a" })]
	[InlineData(typeof(AABox), new[] { "mMin", "mMax" })]
	[InlineData(typeof(Triangle), new[] { "mV", "mMaterialIndex", "mUserData" })]
	[InlineData(typeof(IndexedTriangleNoMaterial), new[] { "mIdx" })]
	[InlineData(typeof(IndexedTriangle), new[] { "mIdx", "mMaterialIndex", "mUserData" })]
	[InlineData(typeof(Plane), new[] { "mNormalAndConstant" })]
	public void TypeDeclarationsResolveEveryField(System.Type type, string[] names)
	{
		RegisterTypes();
		SerializableAttribute[] attributes = SerializableAttribute.GetAttributes(type);
		Xunit.Assert.Equal(names, Array.ConvertAll(attributes, a => a.GetName()));
	}

	[Fact]
	public void NestedTypesUseJoltNames() => Xunit.Assert.Contains("declare OSHandDerived::Inner 1", Encoding.UTF8.GetString(Write(CreateFull(), ObjectStream.StreamType.Text)));

	private static string FormatFloat(float value)
	{
		using MemoryStream stream = new();
		ObjectStreamTextOut writer = new(stream);
		writer.WritePrimitiveData(value);
		return Encoding.ASCII.GetString(stream.ToArray(), 8, (int)stream.Length - 8);
	}

	private static string FormatDouble(double value)
	{
		using MemoryStream stream = new();
		ObjectStreamTextOut writer = new(stream);
		writer.WritePrimitiveData(value);
		return Encoding.ASCII.GetString(stream.ToArray(), 8, (int)stream.Length - 8);
	}

	[Fact]
	public void NumbersAreFormattedAsTheSource()
	{
		// Values as they appear in Jolt's Assets/Human.tof, written by the C++ library
		Xunit.Assert.Equal("0.931122005", FormatFloat(0.931122005f));
		Xunit.Assert.Equal("-0.0230349991", FormatFloat(-0.0230349991f));
		Xunit.Assert.Equal("0.150000006", FormatFloat(0.15f));
		Xunit.Assert.Equal("0.0500000007", FormatFloat(0.05f));
		Xunit.Assert.Equal("47.1238899", FormatFloat(47.1238899f));
		Xunit.Assert.Equal("500", FormatFloat(500.0f));
		Xunit.Assert.Equal("0.000290353579", FormatFloat(0.000290353579f));
		Xunit.Assert.Equal("-0.00113988295", FormatFloat(-0.00113988295f));
		Xunit.Assert.Equal("0", FormatFloat(0.0f));

		// %.9g and %.17g edge cases
		Xunit.Assert.Equal("-0", FormatFloat(-0.0f));
		Xunit.Assert.Equal("1.00000001e-10", FormatFloat(1.0e-10f));
		Xunit.Assert.Equal("9.99999975e-06", FormatFloat(1.0e-5f));
		Xunit.Assert.Equal("100000000", FormatFloat(100000000.0f));
		Xunit.Assert.Equal("1e+10", FormatFloat(1.0e10f));
		Xunit.Assert.Equal("2.2204460492503131e-16", FormatDouble(DBL_EPSILON));
		Xunit.Assert.Equal("0.10000000000000001", FormatDouble(0.1));
		Xunit.Assert.Equal("1.0000000000000001e+300", FormatDouble(1.0e300));
		Xunit.Assert.Equal("-2.5", FormatDouble(-2.5));
	}

	[Fact]
	public void FloatsRoundTripThroughText()
	{
		Register();
		uint[] bits = [0x00000001, 0x007fffff, 0x00800000, 0x3f800001, 0x7f7fffff, 0x80000000, 0xbf9d70a4, 0x3dcccccd, 0x4e6e6b28];
		foreach (uint b in bits)
		{
			OSHandBase o = new() { Float = BitConverter.UInt32BitsToSingle(b), Double = BitConverter.UInt32BitsToSingle(b) / 3.0 };
			OSHandBase r = Read<OSHandBase>(Write(o, ObjectStream.StreamType.Text));
			Xunit.Assert.Equal(b, BitConverter.SingleToUInt32Bits(r.Float));
			Xunit.Assert.Equal(BitConverter.DoubleToUInt64Bits(o.Double), BitConverter.DoubleToUInt64Bits(r.Double));
		}
	}

	// Written by ObjectStreamOut::sWriteObject in a C++ program built against Jolt, for the same types and the values of CreateFull
	private const string CppFullText =
		"TOS 1.00" +
		"\r\n" +
		"\r\ndeclare OSHandDerived 32" +
		"\r\n  mUInt8 uint8" +
		"\r\n  mUInt16 uint16" +
		"\r\n  mInt int" +
		"\r\n  mUInt32 uint32" +
		"\r\n  mUInt64 uint64" +
		"\r\n  mFloat float" +
		"\r\n  mDouble double" +
		"\r\n  mBool bool" +
		"\r\n  mString string" +
		"\r\n  mFloat3 float3" +
		"\r\n  mFloat4 float4" +
		"\r\n  mDouble3 double3" +
		"\r\n  mVec3 vec3" +
		"\r\n  mDVec3 dvec3" +
		"\r\n  mVec4 vec4" +
		"\r\n  mUVec4 uvec4" +
		"\r\n  mQuat quat" +
		"\r\n  mMat44 mat44" +
		"\r\n  mDMat44 dmat44" +
		"\r\n  mEnum uint32" +
		"\r\n  mInts array int" +
		"\r\n  mBools array bool" +
		"\r\n  mFloats array float" +
		"\r\n  mNested array array int" +
		"\r\n  mStruct instance OSHandStruct " +
		"\r\n  mStructs array instance OSHandStruct " +
		"\r\n  mInner instance OSHandDerived::Inner " +
		"\r\n  mValueClasses array instance OSHandValueClass " +
		"\r\n  mRef instance OSHandBase " +
		"\r\n  mRefConst instance OSHandBase " +
		"\r\n  mPointer pointer OSHandDerived " +
		"\r\n  mRefs array instance OSHandBase " +
		"\r\n" +
		"\r\ndeclare OSHandStruct 2" +
		"\r\n  mX float" +
		"\r\n  mIdx array uint32" +
		"\r\n" +
		"\r\ndeclare OSHandDerived::Inner 1" +
		"\r\n  mValue int" +
		"\r\n" +
		"\r\ndeclare OSHandValueClass 1" +
		"\r\n  mName string" +
		"\r\n" +
		"\r\ndeclare OSHandBase 19" +
		"\r\n  mUInt8 uint8" +
		"\r\n  mUInt16 uint16" +
		"\r\n  mInt int" +
		"\r\n  mUInt32 uint32" +
		"\r\n  mUInt64 uint64" +
		"\r\n  mFloat float" +
		"\r\n  mDouble double" +
		"\r\n  mBool bool" +
		"\r\n  mString string" +
		"\r\n  mFloat3 float3" +
		"\r\n  mFloat4 float4" +
		"\r\n  mDouble3 double3" +
		"\r\n  mVec3 vec3" +
		"\r\n  mDVec3 dvec3" +
		"\r\n  mVec4 vec4" +
		"\r\n  mUVec4 uvec4" +
		"\r\n  mQuat quat" +
		"\r\n  mMat44 mat44" +
		"\r\n  mDMat44 dmat44" +
		"\r\n" +
		"\r\nobject OSHandDerived 00000001" +
		"\r\n  171" +
		"\r\n  48879" +
		"\r\n  -123456" +
		"\r\n  4059231220" +
		"\r\n  17723626032281091068" +
		"\r\n  0.123450004" +
		"\r\n  2.2204460492503131e-16" +
		"\r\n  true" +
		"\r\n  \"line\\n\\t\\\"quoted\\\" \\\\ end\"" +
		"\r\n  1.5 -2.25 1.00000001e-10" +
		"\r\n  3.14159274 100000000 9.99999975e-06 -0" +
		"\r\n  0.10000000000000001 1.0000000000000001e+300 -2.5" +
		"\r\n  6 7 8" +
		"\r\n  7.0000000010000001 8 9" +
		"\r\n  9 10 11 12" +
		"\r\n  12 11 9 4294967295" +
		"\r\n  0.100000001 0.200000003 0.300000012 0.899999976" +
		"\r\n  1.10000002 2 3 4 5 6.5 7 8 9 10 11.25 12 13 14 15 16.125" +
		"\r\n  1 0 0 0 0 0.5 0 0 0 0 2 0 20.5 21 10000000000.5" +
		"\r\n  2" +
		"\r\n  5" +
		"\r\n    1" +
		"\r\n    2" +
		"\r\n    3" +
		"\r\n    -4" +
		"\r\n    5" +
		"\r\n  3" +
		"\r\n    true" +
		"\r\n    false" +
		"\r\n    true" +
		"\r\n  3" +
		"\r\n    1" +
		"\r\n    2.5" +
		"\r\n    -3" +
		"\r\n  3" +
		"\r\n    2" +
		"\r\n      10" +
		"\r\n      11" +
		"\r\n    0" +
		"\r\n    3" +
		"\r\n      12" +
		"\r\n      13" +
		"\r\n      14" +
		"\r\n    0.5" +
		"\r\n    3" +
		"\r\n      1" +
		"\r\n      2" +
		"\r\n      3" +
		"\r\n  2" +
		"\r\n      1.25" +
		"\r\n      3" +
		"\r\n        4" +
		"\r\n        5" +
		"\r\n        6" +
		"\r\n      2.5" +
		"\r\n      3" +
		"\r\n        7" +
		"\r\n        8" +
		"\r\n        9" +
		"\r\n    42" +
		"\r\n  2" +
		"\r\n      \"a\"" +
		"\r\n      \"value\"" +
		"\r\n  00000002" +
		"\r\n  00000003" +
		"\r\n  00000002" +
		"\r\n  4" +
		"\r\n    00000002" +
		"\r\n    00000003" +
		"\r\n    00000000" +
		"\r\n    00000001" +
		"\r\n" +
		"\r\nobject OSHandDerived 00000002" +
		"\r\n  0" +
		"\r\n  0" +
		"\r\n  0" +
		"\r\n  0" +
		"\r\n  0" +
		"\r\n  4.5" +
		"\r\n  0" +
		"\r\n  false" +
		"\r\n  \"value\"" +
		"\r\n  0 0 0" +
		"\r\n  0 0 0 0" +
		"\r\n  0 0 0" +
		"\r\n  0 0 0" +
		"\r\n  0 0 0" +
		"\r\n  0 0 0 0" +
		"\r\n  0 0 0 0" +
		"\r\n  0 0 0 1" +
		"\r\n  1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1" +
		"\r\n  1 0 0 0 0 1 0 0 0 0 1 0 0 0 0" +
		"\r\n  0" +
		"\r\n  0" +
		"\r\n  0" +
		"\r\n  3" +
		"\r\n    0" +
		"\r\n    0" +
		"\r\n    0" +
		"\r\n  0" +
		"\r\n    0" +
		"\r\n    3" +
		"\r\n      0" +
		"\r\n      0" +
		"\r\n      0" +
		"\r\n  0" +
		"\r\n    0" +
		"\r\n  0" +
		"\r\n  00000001" +
		"\r\n  00000000" +
		"\r\n  00000000" +
		"\r\n  0" +
		"\r\n" +
		"\r\nobject OSHandBase 00000003" +
		"\r\n  0" +
		"\r\n  0" +
		"\r\n  7" +
		"\r\n  0" +
		"\r\n  0" +
		"\r\n  0" +
		"\r\n  0" +
		"\r\n  false" +
		"\r\n  \"\"" +
		"\r\n  0 0 0" +
		"\r\n  0 0 0 0" +
		"\r\n  0 0 0" +
		"\r\n  0 0 0" +
		"\r\n  0 0 0" +
		"\r\n  0 0 0 0" +
		"\r\n  0 0 0 0" +
		"\r\n  0 0 0 1" +
		"\r\n  1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1" +
		"\r\n  1 0 0 0 0 1 0 0 0 0 1 0 0 0 0";

	private const string CppFullBinary =
		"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";

	private static OSHandMotor CreateMotor() => new OSHandMotor { MinForce = -1.5f, MaxForce = 2.5f, Spring = new OSHandSpring { Mode = OSHandEnum.C, Frequency = 3.25f, Damping = 0.5f } };

	private static void CompareMotor(OSHandMotor expected, OSHandMotor actual)
	{
		Xunit.Assert.Equal(expected.MinForce, actual.MinForce);
		Xunit.Assert.Equal(expected.MaxForce, actual.MaxForce);
		Xunit.Assert.Equal(expected.Spring.Mode, actual.Spring.Mode);
		Xunit.Assert.Equal(expected.Spring.Frequency, actual.Spring.Frequency);
		Xunit.Assert.Equal(expected.Spring.Damping, actual.Spring.Damping);
	}

	[Fact]
	public void MemberOfMemberTextRoundTrip()
	{
		Factory.Instance ??= new Factory();
		Factory.Instance.Register(typeof(OSHandMotor));
		OSHandMotor a = CreateMotor();
		byte[] data = Write(a, ObjectStream.StreamType.Text);
		string text = Encoding.UTF8.GetString(data);

		string[] declared = { "mMinForce", "mSpringMode", "mFrequency", "mMaxForce", "mDamping" };
		int previous = text.IndexOf("declare OSHandMotor 5", StringComparison.Ordinal);
		Xunit.Assert.True(previous >= 0, text);
		foreach (string name in declared)
		{
			int at = text.IndexOf("\r\n  " + name + " ", previous, StringComparison.Ordinal);
			Xunit.Assert.True(at > previous, text);
			previous = at;
		}
		Xunit.Assert.Contains("\r\n  -1.5\r\n  2\r\n  3.25\r\n  2.5\r\n  0.5", text.Substring(text.IndexOf("object OSHandMotor", StringComparison.Ordinal)));

		CompareMotor(a, Read<OSHandMotor>(data));
	}

	[Fact]
	public void MemberOfMemberBinaryRoundTrip()
	{
		Factory.Instance ??= new Factory();
		Factory.Instance.Register(typeof(OSHandMotor));
		OSHandMotor a = CreateMotor();
		CompareMotor(a, Read<OSHandMotor>(Write(a, ObjectStream.StreamType.Binary)));
	}
}
