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

	[Serialize(0)]
	public float mX = 0;

	[System.Runtime.CompilerServices.InlineArray(3)]
	public struct mIdx_Array
	{
		private uint32 mElement0;
	}

	[Serialize(1)]
	public mIdx_Array mIdx;
}

public class OSHandValueClass
{
	[Serialize(0)]
	public string mName = "";
}

public class OSHandBase
{
	[Serialize(0)]
	public uint8 mUInt8 = 0;
	[Serialize(1)]
	public uint16 mUInt16 = 0;
	[Serialize(2)]
	public int mInt = 0;
	[Serialize(3)]
	public uint32 mUInt32 = 0;
	[Serialize(4)]
	public uint64 mUInt64 = 0;
	[Serialize(5)]
	public float mFloat = 0;
	[Serialize(6)]
	public double mDouble = 0;
	[Serialize(7)]
	public bool mBool = false;
	[Serialize(8)]
	public string mString = "";
	[Serialize(9)]
	public Float3 mFloat3 = new Float3();
	[Serialize(10)]
	public Float4 mFloat4 = new Float4();
	[Serialize(11)]
	public Double3 mDouble3 = new Double3();
	[Serialize(12)]
	public Vec3 mVec3 = Vec3.sZero();
	[Serialize(13)]
	public DVec3 mDVec3 = DVec3.sZero();
	[Serialize(14)]
	public Vec4 mVec4 = Vec4.sZero();
	[Serialize(15)]
	public UVec4 mUVec4 = UVec4.sZero();
	[Serialize(16)]
	public Quat mQuat = Quat.sIdentity();
	[Serialize(17)]
	public Mat44 mMat44 = Mat44.sIdentity();
	[Serialize(18)]
	public DMat44 mDMat44 = DMat44.sIdentity();
}

public class OSHandDerived : OSHandBase
{
	public struct Inner
	{
		public Inner()
		{
		}

		[Serialize(0)]
		public int mValue = 0;
	}

	[Serialize(0)]
	public OSHandEnum mEnum = OSHandEnum.A;
	[Serialize(1)]
	public List<int> mInts = new List<int>();
	[Serialize(2)]
	public StaticArray<bool, Storage_10<bool>> mBools = new StaticArray<bool, Storage_10<bool>>();
	[Serialize(3)]
	public float[] mFloats = new float[3];
	[Serialize(4)]
	public List<List<int>> mNested = new List<List<int>>();
	[Serialize(5)]
	public OSHandStruct mStruct = new OSHandStruct();
	[Serialize(6)]
	public List<OSHandStruct> mStructs = new List<OSHandStruct>();
	[Serialize(7)]
	public Inner mInner = new Inner();
	[Serialize(8), SerializeInstance]
	public List<OSHandValueClass> mValueClasses = new List<OSHandValueClass>();
	[Serialize(9)]
	public OSHandBase? mRef = null;
	[Serialize(10)]
	public OSHandBase? mRefConst = null;
	[Serialize(11), SerializePointer]
	public OSHandDerived? mPointer = null;
	[Serialize(12)]
	public List<OSHandBase?> mRefs = new List<OSHandBase?>();
}

public class OSHandSmall
{
	[Serialize(0)]
	public uint32 mA = 0;
	[Serialize(1)]
	public string mName = "";
	[Serialize(2)]
	public OSHandSmall? mNext = null;
}

// C#-only types: a pointer inside a struct inside a struct inside a list or StaticArray, which is resolved after the struct was copied to its owner
public struct OSHandLinkInner
{
	public OSHandLinkInner()
	{
	}

	[Serialize(0)]
	public OSHandSmall? mTarget = null;
}

public struct OSHandLink
{
	public OSHandLink()
	{
	}

	[Serialize(0)]
	public int mId = 0;
	[Serialize(1)]
	public OSHandLinkInner mInner = new OSHandLinkInner();
}

public class OSHandHolder
{
	[Serialize(0)]
	public List<OSHandLink> mLinks = new List<OSHandLink>();
	[Serialize(1)]
	public StaticArray<OSHandLink, Storage_4<OSHandLink>> mFixed = new StaticArray<OSHandLink, Storage_4<OSHandLink>>();
	[Serialize(2)]
	public OSHandSmall? mOwner = null;
}

// A struct that derives from another in the source, flattened: the base's members are repeated first, with the base's numbers
public struct OSHandKeyframe
{
	public OSHandKeyframe()
	{
	}

	// Members of OSHandJointState
	[Serialize(0)]
	public Quat mRotation = Quat.sIdentity();
	[Serialize(1)]
	public Vec3 mTranslation = Vec3.sZero();

	// Members of OSHandKeyframe
	[Serialize(0)]
	public float mTime = 0;
}

// Members of members registered under an alias, as MotorSettings does with mSpringSettings.mMode, interleaved with ordinary attributes
public struct OSHandSpring
{
	public OSHandEnum mMode;
	public float mFrequency;
	public float mDamping;
}

public class OSHandMotor
{
	[Serialize(0)]
	public float mMinForce = 0;
	[SerializeMember(1, nameof(OSHandSpring.mMode), "mSpringMode")]
	[SerializeMember(2, nameof(OSHandSpring.mFrequency), "mFrequency")]
	[SerializeMember(4, nameof(OSHandSpring.mDamping), "mDamping")]
	public OSHandSpring mSpring;
	[Serialize(3)]
	public float mMaxForce = 0;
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
		Factory.sInstance ??= new Factory();
		Factory factory = Factory.sInstance;
		factory.Register(typeof(OSHandDerived));
		factory.Register(typeof(OSHandSmall));
		factory.Register(typeof(OSHandHolder));
	}

	private static OSHandDerived CreateFull()
	{
		OSHandDerived a = new OSHandDerived();
		OSHandDerived b = new OSHandDerived();
		OSHandBase c = new OSHandBase();
		a.mUInt8 = 0xab;
		a.mUInt16 = 0xbeef;
		a.mInt = -123456;
		a.mUInt32 = 0xf1f2f3f4;
		a.mUInt64 = 0xf5f6f7f8f9fafbfc;
		a.mFloat = 0.12345f;
		a.mDouble = DBL_EPSILON;
		a.mBool = true;
		a.mString = "line\n\t\"quoted\" \\ end";
		a.mFloat3 = new Float3(1.5f, -2.25f, 1.0e-10f);
		a.mFloat4 = new Float4(3.14159274f, 100000000.0f, 1.0e-5f, -0.0f);
		a.mDouble3 = new Double3(0.1, 1.0e300, -2.5);
		a.mVec3 = new Vec3(6, 7, 8);
		a.mDVec3 = new DVec3(7.000000001, 8, 9);
		a.mVec4 = new Vec4(9, 10, 11, 12);
		a.mUVec4 = new UVec4(12, 11, 9, 0xffffffff);
		a.mQuat = new Quat(0.1f, 0.2f, 0.3f, 0.9f);
		a.mMat44 = new Mat44(new Vec4(1.1f, 2, 3, 4), new Vec4(5, 6.5f, 7, 8), new Vec4(9, 10, 11.25f, 12), new Vec4(13, 14, 15, 16.125f));
		a.mDMat44 = new DMat44(new Vec4(1, 0, 0, 0), new Vec4(0, 0.5f, 0, 0), new Vec4(0, 0, 2, 0), new DVec3(20.5, 21, 1.0e10 + 0.5));
		a.mEnum = OSHandEnum.C;
		a.mInts = [1, 2, 3, -4, 5];
		a.mBools.push_back(true);
		a.mBools.push_back(false);
		a.mBools.push_back(true);
		a.mFloats[0] = 1.0f;
		a.mFloats[1] = 2.5f;
		a.mFloats[2] = -3.0f;
		a.mNested = [[10, 11], [], [12, 13, 14]];
		a.mStruct.mX = 0.5f;
		a.mStruct.mIdx[0] = 1; a.mStruct.mIdx[1] = 2; a.mStruct.mIdx[2] = 3;
		OSHandStruct s1 = new OSHandStruct(); s1.mX = 1.25f; s1.mIdx[0] = 4; s1.mIdx[1] = 5; s1.mIdx[2] = 6;
		OSHandStruct s2 = new OSHandStruct(); s2.mX = 2.5f; s2.mIdx[0] = 7; s2.mIdx[1] = 8; s2.mIdx[2] = 9;
		a.mStructs = [s1, s2];
		a.mInner.mValue = 42;
		a.mValueClasses = [new OSHandValueClass { mName = "a" }, new OSHandValueClass { mName = "value" }];
		a.mRef = b;
		a.mRefConst = c;
		a.mPointer = b;
		a.mRefs = [b, c, null, a];

		b.mFloat = 4.5f;
		b.mString = "value";
		b.mRef = a;

		c.mInt = 7;
		return a;
	}

	private static void CompareBase(OSHandBase inExpected, OSHandBase inActual)
	{
		Xunit.Assert.Equal(inExpected.GetType(), inActual.GetType());
		Xunit.Assert.Equal(inExpected.mUInt8, inActual.mUInt8);
		Xunit.Assert.Equal(inExpected.mUInt16, inActual.mUInt16);
		Xunit.Assert.Equal(inExpected.mInt, inActual.mInt);
		Xunit.Assert.Equal(inExpected.mUInt32, inActual.mUInt32);
		Xunit.Assert.Equal(inExpected.mUInt64, inActual.mUInt64);
		Xunit.Assert.Equal(BitConverter.SingleToUInt32Bits(inExpected.mFloat), BitConverter.SingleToUInt32Bits(inActual.mFloat));
		Xunit.Assert.Equal(BitConverter.DoubleToUInt64Bits(inExpected.mDouble), BitConverter.DoubleToUInt64Bits(inActual.mDouble));
		Xunit.Assert.Equal(inExpected.mBool, inActual.mBool);
		Xunit.Assert.Equal(inExpected.mString, inActual.mString);
		Xunit.Assert.True(inExpected.mFloat3 == inActual.mFloat3);
		Xunit.Assert.True(inExpected.mFloat4 == inActual.mFloat4);
		Xunit.Assert.Equal(BitConverter.SingleToUInt32Bits(inExpected.mFloat4.w), BitConverter.SingleToUInt32Bits(inActual.mFloat4.w)); // -0
		Xunit.Assert.True(inExpected.mDouble3 == inActual.mDouble3);
		Xunit.Assert.True(inExpected.mVec3 == inActual.mVec3);
		Xunit.Assert.True(inExpected.mDVec3 == inActual.mDVec3);
		Xunit.Assert.True(inExpected.mVec4 == inActual.mVec4);
		Xunit.Assert.True(inExpected.mUVec4 == inActual.mUVec4);
		Xunit.Assert.True(inExpected.mQuat == inActual.mQuat);
		Xunit.Assert.True(inExpected.mMat44 == inActual.mMat44);
		Xunit.Assert.True(inExpected.mDMat44 == inActual.mDMat44);
	}

	private static void CompareFull(OSHandDerived inExpected, OSHandDerived inActual)
	{
		CompareBase(inExpected, inActual);
		Xunit.Assert.Equal(inExpected.mEnum, inActual.mEnum);
		Xunit.Assert.Equal(inExpected.mInts, inActual.mInts);
		Xunit.Assert.True(inExpected.mBools == inActual.mBools);
		Xunit.Assert.Equal(inExpected.mFloats, inActual.mFloats);
		Xunit.Assert.Equal(inExpected.mNested.Count, inActual.mNested.Count);
		for (int i = 0; i < inExpected.mNested.Count; ++i)
			Xunit.Assert.Equal(inExpected.mNested[i], inActual.mNested[i]);
		CompareStruct(inExpected.mStruct, inActual.mStruct);
		Xunit.Assert.Equal(inExpected.mStructs.Count, inActual.mStructs.Count);
		for (int i = 0; i < inExpected.mStructs.Count; ++i)
			CompareStruct(inExpected.mStructs[i], inActual.mStructs[i]);
		Xunit.Assert.Equal(inExpected.mInner.mValue, inActual.mInner.mValue);
		Xunit.Assert.Equal(inExpected.mValueClasses.Count, inActual.mValueClasses.Count);
		for (int i = 0; i < inExpected.mValueClasses.Count; ++i)
			Xunit.Assert.Equal(inExpected.mValueClasses[i].mName, inActual.mValueClasses[i].mName);
	}

	private static void CompareStruct(in OSHandStruct inExpected, in OSHandStruct inActual)
	{
		Xunit.Assert.Equal(inExpected.mX, inActual.mX);
		for (int i = 0; i < 3; ++i)
			Xunit.Assert.Equal(inExpected.mIdx[i], inActual.mIdx[i]);
	}

	// The object graph of CreateFull: a -> b (mRef, mPointer, mRefs[0]), b -> a (cycle), a -> c (mRefConst, mRefs[1]), a -> a (mRefs[3])
	private static void CompareGraph(OSHandDerived inExpected, OSHandDerived inActual)
	{
		CompareFull(inExpected, inActual);
		OSHandDerived b = Xunit.Assert.IsType<OSHandDerived>(inActual.mRef);
		Xunit.Assert.NotSame(inExpected.mRef, b);
		CompareFull((OSHandDerived)inExpected.mRef!, b);
		Xunit.Assert.Same(b, inActual.mPointer);
		Xunit.Assert.Same(inActual, b.mRef);
		Xunit.Assert.Null(b.mPointer);
		OSHandBase c = Xunit.Assert.IsType<OSHandBase>(inActual.mRefConst);
		CompareBase(inExpected.mRefConst!, c);
		Xunit.Assert.Equal(4, inActual.mRefs.Count);
		Xunit.Assert.Same(b, inActual.mRefs[0]);
		Xunit.Assert.Same(c, inActual.mRefs[1]);
		Xunit.Assert.Null(inActual.mRefs[2]);
		Xunit.Assert.Same(inActual, inActual.mRefs[3]);
	}

	private static byte[] Write<T>(T inObject, ObjectStream.EStreamType inType)
	{
		using MemoryStream stream = new MemoryStream();
		Xunit.Assert.True(ObjectStreamOut.sWriteObject(stream, inType, inObject));
		return stream.ToArray();
	}

	private static T Read<T>(byte[] inData) where T : class
	{
		using MemoryStream stream = new MemoryStream(inData);
		Xunit.Assert.True(ObjectStreamIn.sReadObject(stream, out T? result));
		return result!;
	}

	[Fact]
	public void TextRoundTrip()
	{
		Register();
		OSHandDerived a = CreateFull();
		OSHandDerived r = Read<OSHandDerived>(Write(a, ObjectStream.EStreamType.Text));
		CompareGraph(a, r);
	}

	[Fact]
	public void BinaryRoundTrip()
	{
		Register();
		OSHandDerived a = CreateFull();
		OSHandDerived r = Read<OSHandDerived>(Write(a, ObjectStream.EStreamType.Binary));
		CompareGraph(a, r);
	}

	[Fact]
	public void StringBuilderRoundTrip()
	{
		Register();
		OSHandDerived a = CreateFull();
		foreach (ObjectStream.EStreamType type in new[] { ObjectStream.EStreamType.Text, ObjectStream.EStreamType.Binary })
		{
			StringBuilder stream = new StringBuilder();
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
			Xunit.Assert.True(ObjectStreamOut.sWriteObject(path, ObjectStream.EStreamType.Binary, a));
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
		OSHandSmall b = new OSHandSmall { mA = 2, mName = "ab" };
		return new OSHandSmall { mA = 1, mName = "ab", mNext = b };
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
		Xunit.Assert.Equal(SmallText, Encoding.ASCII.GetString(Write(CreateSmall(), ObjectStream.EStreamType.Text)));
	}

	private static void Add(List<byte> ioBytes, uint32 inValue)
	{
		ioBytes.Add((byte)inValue);
		ioBytes.Add((byte)(inValue >> 8));
		ioBytes.Add((byte)(inValue >> 16));
		ioBytes.Add((byte)(inValue >> 24));
	}

	private static void Add(List<byte> ioBytes, string inString)
	{
		Add(ioBytes, (uint32)inString.Length);
		ioBytes.AddRange(Encoding.ASCII.GetBytes(inString));
	}

	[Fact]
	public void BinaryMatchesSourceWriter()
	{
		Register();

		// What ObjectStreamBinaryOut writes for CreateSmall: EOSDataType as 4 bytes (Declare 0, Object 1, Instance 2, T_uint32 8, T_String 12),
		// a new string as its length and bytes, a repeated one as its id (0x80000000 for the first string written)
		List<byte> expected = new List<byte>();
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

		Xunit.Assert.Equal(expected.ToArray(), Write(CreateSmall(), ObjectStream.EStreamType.Binary));
	}

	[Fact]
	public void TextMatchesCppOutput()
	{
		Register();
		Xunit.Assert.Equal(CppFullText, Encoding.UTF8.GetString(Write(CreateFull(), ObjectStream.EStreamType.Text)));
	}

	[Fact]
	public void BinaryMatchesCppOutput()
	{
		Register();
		Xunit.Assert.Equal(Convert.FromBase64String(CppFullBinary), Write(CreateFull(), ObjectStream.EStreamType.Binary));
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
		Xunit.Assert.Equal(5u, r.mA);
		Xunit.Assert.Equal("hello", r.mName);
		Xunit.Assert.Null(r.mNext);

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
		Xunit.Assert.Equal(0u, m.mA);
		Xunit.Assert.Equal("x", m.mName);
	}

	[Fact]
	public void ReadRejectsBadHeaderAndVersion()
	{
		Register();
		using (MemoryStream s = new MemoryStream(Encoding.ASCII.GetBytes("XOS 1.00")))
			Xunit.Assert.False(ObjectStreamIn.sReadObject(s, out OSHandSmall? _));
		using (MemoryStream s = new MemoryStream(Encoding.ASCII.GetBytes("TOS 2.00\r\n")))
			Xunit.Assert.False(ObjectStreamIn.sReadObject(s, out OSHandSmall? _));
		using (MemoryStream s = new MemoryStream(Encoding.ASCII.GetBytes("TOS 1.01\r\n")))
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
		OSHandHolder holder = new OSHandHolder { mOwner = owner };
		holder.mLinks.Add(new OSHandLink { mId = 1, mInner = new OSHandLinkInner { mTarget = owner.mNext } });
		holder.mLinks.Add(new OSHandLink { mId = 2, mInner = new OSHandLinkInner { mTarget = owner } });
		holder.mFixed.push_back(new OSHandLink { mId = 3, mInner = new OSHandLinkInner { mTarget = owner } });

		foreach (ObjectStream.EStreamType type in new[] { ObjectStream.EStreamType.Text, ObjectStream.EStreamType.Binary })
		{
			OSHandHolder r = Read<OSHandHolder>(Write(holder, type));
			OSHandSmall o = r.mOwner!;
			Xunit.Assert.Equal(2, r.mLinks.Count);
			Xunit.Assert.Equal(1, r.mLinks[0].mId);
			Xunit.Assert.Same(o.mNext, r.mLinks[0].mInner.mTarget);
			Xunit.Assert.Same(o, r.mLinks[1].mInner.mTarget);
			Xunit.Assert.Equal(1u, r.mFixed.size());
			Xunit.Assert.Equal(3, r.mFixed[0].mId);
			Xunit.Assert.Same(o, r.mFixed[0].mInner.mTarget);
		}
	}

	[Fact]
	public void FlattenedStructKeepsBaseAttributesFirst()
	{
		SerializableAttribute[] attributes = SerializableAttribute.sGetAttributes(typeof(OSHandKeyframe));
		Xunit.Assert.Equal(new[] { "mRotation", "mTranslation", "mTime" }, Array.ConvertAll(attributes, a => a.GetName()));
	}

	[Fact]
	public void NestedTypesUseJoltNames()
	{
		Xunit.Assert.Contains("declare OSHandDerived::Inner 1", Encoding.UTF8.GetString(Write(CreateFull(), ObjectStream.EStreamType.Text)));
	}

	private static string FormatFloat(float inValue)
	{
		using MemoryStream stream = new MemoryStream();
		ObjectStreamTextOut writer = new ObjectStreamTextOut(stream);
		writer.WritePrimitiveData(inValue);
		return Encoding.ASCII.GetString(stream.ToArray(), 8, (int)stream.Length - 8);
	}

	private static string FormatDouble(double inValue)
	{
		using MemoryStream stream = new MemoryStream();
		ObjectStreamTextOut writer = new ObjectStreamTextOut(stream);
		writer.WritePrimitiveData(inValue);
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
		uint32[] bits = [0x00000001, 0x007fffff, 0x00800000, 0x3f800001, 0x7f7fffff, 0x80000000, 0xbf9d70a4, 0x3dcccccd, 0x4e6e6b28];
		foreach (uint32 b in bits)
		{
			OSHandBase o = new OSHandBase { mFloat = BitConverter.UInt32BitsToSingle(b), mDouble = BitConverter.UInt32BitsToSingle(b) / 3.0 };
			OSHandBase r = Read<OSHandBase>(Write(o, ObjectStream.EStreamType.Text));
			Xunit.Assert.Equal(b, BitConverter.SingleToUInt32Bits(r.mFloat));
			Xunit.Assert.Equal(BitConverter.DoubleToUInt64Bits(o.mDouble), BitConverter.DoubleToUInt64Bits(r.mDouble));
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
		"Qk9TIDEuMDAAAAAADQAAAE9TSGFuZERlcml2ZWQgAAAABgAAAG1VSW50OAUAAAAHAAAAbVVJbnQxNgYAAAAEAAAAbUludAcAAAAHAAAAbVVJbnQzMggAAAAH" +
		"AAAAbVVJbnQ2NAkAAAAGAAAAbUZsb2F0CgAAAAcAAABtRG91YmxlEgAAAAUAAABtQm9vbAsAAAAHAAAAbVN0cmluZwwAAAAHAAAAbUZsb2F0Mw0AAAAHAAAA" +
		"bUZsb2F0NBYAAAAIAAAAbURvdWJsZTMVAAAABQAAAG1WZWMzDgAAAAYAAABtRFZlYzMTAAAABQAAAG1WZWM0DwAAAAYAAABtVVZlYzQXAAAABQAAAG1RdWF0" +
		"EAAAAAYAAABtTWF0NDQRAAAABwAAAG1ETWF0NDQUAAAABQAAAG1FbnVtCAAAAAUAAABtSW50cwQAAAAHAAAABgAAAG1Cb29scwQAAAALAAAABwAAAG1GbG9h" +
		"dHMEAAAACgAAAAcAAABtTmVzdGVkBAAAAAQAAAAHAAAABwAAAG1TdHJ1Y3QCAAAADAAAAE9TSGFuZFN0cnVjdAgAAABtU3RydWN0cwQAAAACAAAAGgAAgAYA" +
		"AABtSW5uZXICAAAAFAAAAE9TSGFuZERlcml2ZWQ6OklubmVyDQAAAG1WYWx1ZUNsYXNzZXMEAAAAAgAAABAAAABPU0hhbmRWYWx1ZUNsYXNzBAAAAG1SZWYC" +
		"AAAACgAAAE9TSGFuZEJhc2UJAAAAbVJlZkNvbnN0AgAAACEAAIAIAAAAbVBvaW50ZXIDAAAAAAAAgAUAAABtUmVmcwQAAAACAAAAIQAAgAAAAAAaAACAAgAA" +
		"AAIAAABtWAoAAAAEAAAAbUlkeAQAAAAIAAAAAAAAAB0AAIABAAAABgAAAG1WYWx1ZQcAAAAAAAAAHwAAgAEAAAAFAAAAbU5hbWUMAAAAAAAAACEAAIATAAAA" +
		"AQAAgAUAAAACAACABgAAAAMAAIAHAAAABAAAgAgAAAAFAACACQAAAAYAAIAKAAAABwAAgBIAAAAIAACACwAAAAkAAIAMAAAACgAAgA0AAAALAACAFgAAAAwA" +
		"AIAVAAAADQAAgA4AAAAOAACAEwAAAA8AAIAPAAAAEAAAgBcAAAARAACAEAAAABIAAIARAAAAEwAAgBQAAAABAAAAAAAAgAEAAACr777AHf7/9PPy8fz7+vn4" +
		"9/b1W9P8PQAAAAAAALA8ARQAAABsaW5lCgkicXVvdGVkIiBcIGVuZAAAwD8AABDA/+bbLtsPSUAgvL5MrMUnNwAAAICamZmZmZm5P5x1AIg85Dd+AAAAAAAA" +
		"BMAAAMBAAADgQAAAAEEMLhEAAAAcQAAAAAAAACBAAAAAAAAAIkAAABBBAAAgQQAAMEEAAEBBDAAAAAsAAAAJAAAA/////83MzD3NzEw+mpmZPmZmZj/NzIw/" +
		"AAAAQAAAQEAAAIBAAACgQAAA0EAAAOBAAAAAQQAAEEEAACBBAAA0QQAAQEEAAFBBAABgQQAAcEEAAIFBAACAPwAAAAAAAAAAAAAAAAAAAAAAAAA/AAAAAAAA" +
		"AAAAAAAAAAAAAAAAAEAAAAAAAAAAAACANEAAAAAAAAA1QAAABCBfoAJCAgAAAAUAAAABAAAAAgAAAAMAAAD8////BQAAAAMAAAABAAEDAAAAAACAPwAAIEAA" +
		"AEDAAwAAAAIAAAAKAAAACwAAAAAAAAADAAAADAAAAA0AAAAOAAAAAAAAPwMAAAABAAAAAgAAAAMAAAACAAAAAACgPwMAAAAEAAAABQAAAAYAAAAAACBAAwAA" +
		"AAcAAAAIAAAACQAAACoAAAACAAAAAQAAAGEFAAAAdmFsdWUCAAAAAwAAAAIAAAAEAAAAAgAAAAMAAAAAAAAAAQAAAAEAAAAAAACAAgAAAAAAAAAAAAAAAAAA" +
		"AAAAAAAAAAAAAJBAAAAAAAAAAAAAKwAAgAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA" +
		"AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAgD8AAIA/AAAAAAAAAAAAAAAAAAAA" +
		"AAAAgD8AAAAAAAAAAAAAAAAAAAAAAACAPwAAAAAAAAAAAAAAAAAAAAAAAIA/AACAPwAAAAAAAAAAAAAAAAAAAAAAAIA/AAAAAAAAAAAAAAAAAAAAAAAAgD8A" +
		"AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAwAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAwAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA" +
		"AAEAAAAAAAAAAAAAAAAAAAABAAAAIQAAgAMAAAAAAAAHAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA" +
		"AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA" +
		"AAAAAAAAAAAAAAAAAAAAAAAAAIA/AACAPwAAAAAAAAAAAAAAAAAAAAAAAIA/AAAAAAAAAAAAAAAAAAAAAAAAgD8AAAAAAAAAAAAAAAAAAAAAAACAPwAAgD8A" +
		"AAAAAAAAAAAAAAAAAAAAAACAPwAAAAAAAAAAAAAAAAAAAAAAAIA/AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA==";

	private static OSHandMotor CreateMotor()
	{
		return new OSHandMotor { mMinForce = -1.5f, mMaxForce = 2.5f, mSpring = new OSHandSpring { mMode = OSHandEnum.C, mFrequency = 3.25f, mDamping = 0.5f } };
	}

	private static void CompareMotor(OSHandMotor inExpected, OSHandMotor inActual)
	{
		Xunit.Assert.Equal(inExpected.mMinForce, inActual.mMinForce);
		Xunit.Assert.Equal(inExpected.mMaxForce, inActual.mMaxForce);
		Xunit.Assert.Equal(inExpected.mSpring.mMode, inActual.mSpring.mMode);
		Xunit.Assert.Equal(inExpected.mSpring.mFrequency, inActual.mSpring.mFrequency);
		Xunit.Assert.Equal(inExpected.mSpring.mDamping, inActual.mSpring.mDamping);
	}

	[Fact]
	public void MemberOfMemberTextRoundTrip()
	{
		Factory.sInstance ??= new Factory();
		Factory.sInstance.Register(typeof(OSHandMotor));
		OSHandMotor a = CreateMotor();
		byte[] data = Write(a, ObjectStream.EStreamType.Text);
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
		Factory.sInstance ??= new Factory();
		Factory.sInstance.Register(typeof(OSHandMotor));
		OSHandMotor a = CreateMotor();
		CompareMotor(a, Read<OSHandMotor>(Write(a, ObjectStream.EStreamType.Binary)));
	}
}
