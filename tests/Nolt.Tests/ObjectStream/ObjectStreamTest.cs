// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Linq;
using System.Text;
using static Nolt.TestEnumEnumerators;

namespace Nolt;

public enum TestEnum
{
	A,
	B,
	C
}

// Enumerators of TestEnum, emitted so unqualified uses compile. They cannot extend JPH here: a second JPH in the test assembly would hide the library's JPH.
internal static class TestEnumEnumerators
{
	internal const TestEnum A = TestEnum.A;
	internal const TestEnum B = TestEnum.B;
	internal const TestEnum C = TestEnum.C;
}

internal class TestSerializableBase
{
	public TestSerializableBase()
	{
	}

	public TestSerializableBase(TestSerializableBase rhs)
	{
		UInt8 = rhs.UInt8;
		UInt16 = rhs.UInt16;
		Int = rhs.Int;
		UInt32 = rhs.UInt32;
		UInt64 = rhs.UInt64;
		Float = rhs.Float;
		Double = rhs.Double;
		Bool = rhs.Bool;
		Float3 = rhs.Float3;
		Float4 = rhs.Float4;
		Double3 = rhs.Double3;
		Quat = rhs.Quat;
		Vec3 = rhs.Vec3;
		DVec3 = rhs.DVec3;
		Vec4 = rhs.Vec4;
		UVec4 = rhs.UVec4;
		Mat44 = rhs.Mat44;
		DMat44 = rhs.DMat44;
		String = rhs.String;
	}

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
	[Serialize(8, "mFloat3")]
	public Float3 Float3 = new();
	[Serialize(9, "mFloat4")]
	public Float4 Float4 = new();
	[Serialize(10, "mDouble3")]
	public Double3 Double3 = new();
	[Serialize(11, "mQuat")]
	public Quat Quat = Quat.Identity();
	[Serialize(12, "mVec3")]
	public Vec3 Vec3 = Vec3.Zero();
	[Serialize(13, "mDVec3")]
	public DVec3 DVec3 = DVec3.Zero();
	[Serialize(14, "mVec4")]
	public Vec4 Vec4 = Vec4.Zero();
	[Serialize(15, "mUVec4")]
	public UVec4 UVec4 = UVec4.Zero();
	[Serialize(16, "mMat44")]
	public Mat44 Mat44 = Mat44.Identity();
	[Serialize(17, "mDMat44")]
	public DMat44 DMat44 = DMat44.Identity();
	[Serialize(18, "mString")]
	public string String = "";
}

internal class TestSerializableBase2
{
	public TestSerializableBase2()
	{
	}

	public TestSerializableBase2(TestSerializableBase2 rhs)
	{
		Base2 = rhs.Base2;
	}

	[Serialize(0, "mBase2")]
	public uint Base2 = 0;
}

internal class TestSerializable : TestSerializableBase
{
	public TestSerializable()
	{
	}

	public TestSerializable(TestSerializable rhs) : base(rhs)
	{
		Base2 = rhs.Base2;
		Enum = rhs.Enum;
		IntVector = new List<int>(rhs.IntVector);
		BoolVector = rhs.BoolVector;
		rhs.FloatVector.AsSpan().CopyTo(FloatVector);
		for (int i = 0; i < ArrayOfVector.Length; ++i)
			ArrayOfVector[i] = new List<float>(rhs.ArrayOfVector[i]);
		VectorOfVector = new List<List<int>>();
		foreach (List<int> inner in rhs.VectorOfVector)
			VectorOfVector.Add(new List<int>(inner));
		Pointer = rhs.Pointer;
		Reference = rhs.Reference;
		ReferenceConst = rhs.ReferenceConst;
	}

	// Members of TestSerializableBase2 (second base of the source, flattened here; numbered first so the stream order is Base, Base2, own as JPH_ADD_BASE_CLASS gives it)
	[Serialize(0, "mBase2")]
	public uint Base2 = 0;

	// Members of TestSerializable
	[Serialize(1, "mEnum")]
	public TestEnum Enum = A;
	[Serialize(2, "mIntVector")]
	public List<int> IntVector = new();
	[Serialize(3, "mBoolVector")]
	public StaticArray<bool, Storage_10<bool>> BoolVector = new();
	[Serialize(4, "mFloatVector")]
	public float[] FloatVector = [0, 0, 0];
	[Serialize(5, "mArrayOfVector")]
	public List<float>[] ArrayOfVector = [new List<float>(), new List<float>(), new List<float>()];
	[Serialize(6, "mVectorOfVector")]
	public List<List<int>> VectorOfVector = new();
	[SerializePointer]
	[Serialize(7, "mPointer")]
	public TestSerializable? Pointer = null;
	[Serialize(8, "mReference")]
	public TestSerializable? Reference = null;
	[Serialize(9, "mReferenceConst")]
	public TestSerializable? ReferenceConst = null;
}

public class ObjectStreamTest
{
	// JPH_IMPLEMENT_SERIALIZABLE_VIRTUAL(TestSerializableBase), (TestSerializableBase2) and (TestSerializable)
	static ObjectStreamTest()
	{
		PortRTTI.Declare<TestSerializableBase>();
		PortRTTI.Declare<TestSerializableBase2>();
		PortRTTI.Declare<TestSerializable>();
	}

	private static TestSerializable CreateTestObject()
	{
		TestSerializable test = new();
		test.UInt8 = 0xff;
		test.UInt16 = 0xffff;
		test.Int = -1;
		test.UInt32 = 0xf1f2f3f4;
		test.UInt64 = 0xf5f6f7f8f9fafbfc;
		test.Float = 0.12345f;
		test.Double = DBL_EPSILON;
		test.Bool = true;
		test.Float3 = new Float3(9, 10, 11);
		test.Float4 = new Float4(11, 9, 10, 12);
		test.Double3 = new Double3(10, 11, 12);
		test.Vec3 = new Vec3(6, 7, 8);
		test.DVec3 = new DVec3(7, 8, 9);
		test.Vec4 = new Vec4(9, 10, 11, 12);
		test.UVec4 = new UVec4(12, 11, 9, 10);
		test.Quat = Quat.Rotation(Vec3.AxisX(), 0.1234f);
		test.Mat44 = Mat44.RotationTranslation(Quat.Rotation(Vec3.AxisY(), 0.4567f), new Vec3(13, 14, 15));
		test.DMat44 = DMat44.RotationTranslation(Quat.Rotation(Vec3.AxisY(), 0.789f), new DVec3(20, 21, 22));
		test.String = "\"test string\"";
		test.Enum = B;
		test.IntVector = [1, 2, 3, 4, 5];
		test.BoolVector.push_back(true);
		test.BoolVector.push_back(false);
		test.BoolVector.push_back(true);
		test.FloatVector[0] = 1.0f;
		test.FloatVector[1] = 2.0f;
		test.FloatVector[2] = 3.0f;
		test.ArrayOfVector[0] = [1, 2, 3];
		test.ArrayOfVector[1] = [4, 5];
		test.ArrayOfVector[2] = [6, 7, 8, 9];
		test.VectorOfVector = [[10, 11], [12, 13, 14], [15, 16, 17, 18]];
		test.Base2 = 0x9876;

		TestSerializable test2 = new();
		test2.Float = 4.5f;
		test.Pointer = test2;
		test.Reference = test2;
		test.ReferenceConst = test2;

		return test;
	}

	private static void CompareObjects(TestSerializable input, TestSerializable output)
	{
		CHECK(input.UInt8 == output.UInt8);
		CHECK((int)input.UInt16 == (int)output.UInt16);
		CHECK(input.Int == output.Int);
		CHECK(input.UInt32 == output.UInt32);
		CHECK(input.UInt64 == output.UInt64);
		CHECK(input.Float == output.Float);
		CHECK(input.Double == output.Double);
		CHECK(input.Bool == output.Bool);
		CHECK(input.Float3 == output.Float3);
		CHECK(input.Float4 == output.Float4);
		CHECK(input.Double3 == output.Double3);
		CHECK(input.Quat == output.Quat);
		CHECK(input.Vec3 == output.Vec3);
		CHECK(input.DVec3 == output.DVec3);
		CHECK(input.Vec4 == output.Vec4);
		CHECK(input.UVec4 == output.UVec4);
		CHECK(input.Mat44 == output.Mat44);
		CHECK(input.DMat44 == output.DMat44);
		CHECK(input.String == output.String);
		CHECK(input.Enum == output.Enum);
		CHECK(input.IntVector.SequenceEqual(output.IntVector));
		CHECK(input.BoolVector == output.BoolVector);

		for (uint i = 0; i < input.FloatVector.Length; ++i)
			CHECK(input.FloatVector[i] == output.FloatVector[i]);

		for (uint i = 0; i < input.ArrayOfVector.Length; ++i)
			CHECK(input.ArrayOfVector[i].SequenceEqual(output.ArrayOfVector[i]));

		CHECK(input.VectorOfVector.Count == output.VectorOfVector.Count && input.VectorOfVector.Zip(output.VectorOfVector).All(p => p.First.SequenceEqual(p.Second)));

		CHECK(output.Pointer == output.Reference);
		CHECK(output.Pointer == output.ReferenceConst);

		if (input.Pointer == null)
			CHECK(output.Pointer == null);
		else
		{
			CHECK(input.Pointer != output.Pointer);
			CompareObjects(input.Pointer, output.Pointer);
			// Original: CHECK(inOutput->mReference->GetRefCount() == uint32(2));
			// References are plain and uncounted in C#; a count of 2 means mReference and mReferenceConst are the two holders of the one object that was read back
			CHECK(object.ReferenceEquals(output.Reference, output.ReferenceConst));
			// Original: CHECK(inOutput->mReferenceConst->GetRefCount() == uint32(2));
			// Same object again, seen from mReferenceConst; also the object mPointer refers to
			CHECK(object.ReferenceEquals(output.ReferenceConst, output.Pointer));
		}

		CHECK(input.Base2 == output.Base2);
	}

	[Fact]
	public void TestObjectStreamLoadSaveText()
	{
		Factory.Instance.Register(typeof(TestSerializable));

		TestSerializable test = CreateTestObject();

		var stream = new StringBuilder();
		CHECK(ObjectStreamOut.sWriteObject(stream, ObjectStreamOut.StreamType.Text, test));

		TestSerializable? testOut = null;
		CHECK(ObjectStreamIn.sReadObject(stream, out testOut));
		if (testOut == null)
			return;

		// Check that DynamicCast returns the right offsets
		CHECK((testOut as TestSerializable) == testOut);
		CHECK((testOut as TestSerializableBase) == (TestSerializableBase)testOut);
		// Original: CHECK(DynamicCast<TestSerializableBase2>(test_out) == static_cast<TestSerializableBase2 *>(test_out));
		// TestSerializableBase2 is not a base of TestSerializable in C# (single inheritance; its field is repeated in TestSerializable), so there is no second base sub-object whose pointer offset could be checked

		CompareObjects(test, testOut);
	}

	[Fact]
	public void TestObjectStreamLoadSaveBinary()
	{
		Factory.Instance.Register(typeof(TestSerializable));

		TestSerializable test = CreateTestObject();

		var stream = new StringBuilder();
		CHECK(ObjectStreamOut.sWriteObject(stream, ObjectStreamOut.StreamType.Binary, test));

		TestSerializable? testOut = null;
		CHECK(ObjectStreamIn.sReadObject(stream, out testOut));
		if (testOut == null)
			return;

		CompareObjects(test, testOut);
	}
}
