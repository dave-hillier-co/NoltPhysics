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
		mUInt8 = rhs.mUInt8;
		mUInt16 = rhs.mUInt16;
		mInt = rhs.mInt;
		mUInt32 = rhs.mUInt32;
		mUInt64 = rhs.mUInt64;
		mFloat = rhs.mFloat;
		mDouble = rhs.mDouble;
		mBool = rhs.mBool;
		mFloat3 = rhs.mFloat3;
		mFloat4 = rhs.mFloat4;
		mDouble3 = rhs.mDouble3;
		mQuat = rhs.mQuat;
		mVec3 = rhs.mVec3;
		mDVec3 = rhs.mDVec3;
		mVec4 = rhs.mVec4;
		mUVec4 = rhs.mUVec4;
		mMat44 = rhs.mMat44;
		mDMat44 = rhs.mDMat44;
		mString = rhs.mString;
	}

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
	public Float3 mFloat3 = new();
	[Serialize(9)]
	public Float4 mFloat4 = new();
	[Serialize(10)]
	public Double3 mDouble3 = new();
	[Serialize(11)]
	public Quat mQuat = Quat.sIdentity();
	[Serialize(12)]
	public Vec3 mVec3 = Vec3.sZero();
	[Serialize(13)]
	public DVec3 mDVec3 = DVec3.sZero();
	[Serialize(14)]
	public Vec4 mVec4 = Vec4.sZero();
	[Serialize(15)]
	public UVec4 mUVec4 = UVec4.sZero();
	[Serialize(16)]
	public Mat44 mMat44 = Mat44.sIdentity();
	[Serialize(17)]
	public DMat44 mDMat44 = DMat44.sIdentity();
	[Serialize(18)]
	public string mString = "";
}

internal class TestSerializableBase2
{
	public TestSerializableBase2()
	{
	}

	public TestSerializableBase2(TestSerializableBase2 rhs)
	{
		mBase2 = rhs.mBase2;
	}

	[Serialize(0)]
	public uint32 mBase2 = 0;
}

internal class TestSerializable : TestSerializableBase
{
	public TestSerializable()
	{
	}

	public TestSerializable(TestSerializable rhs) : base(rhs)
	{
		mBase2 = rhs.mBase2;
		mEnum = rhs.mEnum;
		mIntVector = new List<int>(rhs.mIntVector);
		mBoolVector = rhs.mBoolVector;
		rhs.mFloatVector.AsSpan().CopyTo(mFloatVector);
		for (int i = 0; i < mArrayOfVector.Length; ++i)
			mArrayOfVector[i] = new List<float>(rhs.mArrayOfVector[i]);
		mVectorOfVector = new List<List<int>>();
		foreach (List<int> inner in rhs.mVectorOfVector)
			mVectorOfVector.Add(new List<int>(inner));
		mPointer = rhs.mPointer;
		mReference = rhs.mReference;
		mReferenceConst = rhs.mReferenceConst;
	}

	// Members of TestSerializableBase2 (second base of the source, flattened here; numbered first so the stream order is Base, Base2, own as JPH_ADD_BASE_CLASS gives it)
	[Serialize(0)]
	public uint32 mBase2 = 0;

	// Members of TestSerializable
	[Serialize(1)]
	public TestEnum mEnum = A;
	[Serialize(2)]
	public List<int> mIntVector = new();
	[Serialize(3)]
	public StaticArray<bool, Storage_10<bool>> mBoolVector = new();
	[Serialize(4)]
	public float[] mFloatVector = [0, 0, 0];
	[Serialize(5)]
	public List<float>[] mArrayOfVector = [new List<float>(), new List<float>(), new List<float>()];
	[Serialize(6)]
	public List<List<int>> mVectorOfVector = new();
	[SerializePointer]
	[Serialize(7)]
	public TestSerializable? mPointer = null;
	[Serialize(8)]
	public TestSerializable? mReference = null;
	[Serialize(9)]
	public TestSerializable? mReferenceConst = null;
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
		test.mUInt8 = 0xff;
		test.mUInt16 = 0xffff;
		test.mInt = -1;
		test.mUInt32 = 0xf1f2f3f4;
		test.mUInt64 = 0xf5f6f7f8f9fafbfc;
		test.mFloat = 0.12345f;
		test.mDouble = DBL_EPSILON;
		test.mBool = true;
		test.mFloat3 = new Float3(9, 10, 11);
		test.mFloat4 = new Float4(11, 9, 10, 12);
		test.mDouble3 = new Double3(10, 11, 12);
		test.mVec3 = new Vec3(6, 7, 8);
		test.mDVec3 = new DVec3(7, 8, 9);
		test.mVec4 = new Vec4(9, 10, 11, 12);
		test.mUVec4 = new UVec4(12, 11, 9, 10);
		test.mQuat = Quat.sRotation(Vec3.sAxisX(), 0.1234f);
		test.mMat44 = Mat44.sRotationTranslation(Quat.sRotation(Vec3.sAxisY(), 0.4567f), new Vec3(13, 14, 15));
		test.mDMat44 = DMat44.sRotationTranslation(Quat.sRotation(Vec3.sAxisY(), 0.789f), new DVec3(20, 21, 22));
		test.mString = "\"test string\"";
		test.mEnum = B;
		test.mIntVector = [1, 2, 3, 4, 5];
		test.mBoolVector.push_back(true);
		test.mBoolVector.push_back(false);
		test.mBoolVector.push_back(true);
		test.mFloatVector[0] = 1.0f;
		test.mFloatVector[1] = 2.0f;
		test.mFloatVector[2] = 3.0f;
		test.mArrayOfVector[0] = [1, 2, 3];
		test.mArrayOfVector[1] = [4, 5];
		test.mArrayOfVector[2] = [6, 7, 8, 9];
		test.mVectorOfVector = [[10, 11], [12, 13, 14], [15, 16, 17, 18]];
		test.mBase2 = 0x9876;

		TestSerializable test2 = new();
		test2.mFloat = 4.5f;
		test.mPointer = test2;
		test.mReference = test2;
		test.mReferenceConst = test2;

		return test;
	}

	private static void CompareObjects(TestSerializable input, TestSerializable output)
	{
		CHECK(input.mUInt8 == output.mUInt8);
		CHECK((int)input.mUInt16 == (int)output.mUInt16);
		CHECK(input.mInt == output.mInt);
		CHECK(input.mUInt32 == output.mUInt32);
		CHECK(input.mUInt64 == output.mUInt64);
		CHECK(input.mFloat == output.mFloat);
		CHECK(input.mDouble == output.mDouble);
		CHECK(input.mBool == output.mBool);
		CHECK(input.mFloat3 == output.mFloat3);
		CHECK(input.mFloat4 == output.mFloat4);
		CHECK(input.mDouble3 == output.mDouble3);
		CHECK(input.mQuat == output.mQuat);
		CHECK(input.mVec3 == output.mVec3);
		CHECK(input.mDVec3 == output.mDVec3);
		CHECK(input.mVec4 == output.mVec4);
		CHECK(input.mUVec4 == output.mUVec4);
		CHECK(input.mMat44 == output.mMat44);
		CHECK(input.mDMat44 == output.mDMat44);
		CHECK(input.mString == output.mString);
		CHECK(input.mEnum == output.mEnum);
		CHECK(input.mIntVector.SequenceEqual(output.mIntVector));
		CHECK(input.mBoolVector == output.mBoolVector);

		for (uint32 i = 0; i < input.mFloatVector.Length; ++i)
			CHECK(input.mFloatVector[i] == output.mFloatVector[i]);

		for (uint32 i = 0; i < input.mArrayOfVector.Length; ++i)
			CHECK(input.mArrayOfVector[i].SequenceEqual(output.mArrayOfVector[i]));

		CHECK(input.mVectorOfVector.Count == output.mVectorOfVector.Count && input.mVectorOfVector.Zip(output.mVectorOfVector).All(p => p.First.SequenceEqual(p.Second)));

		CHECK(output.mPointer == output.mReference);
		CHECK(output.mPointer == output.mReferenceConst);

		if (input.mPointer == null)
			CHECK(output.mPointer == null);
		else
		{
			CHECK(input.mPointer != output.mPointer);
			CompareObjects(input.mPointer, output.mPointer);
			// Original: CHECK(inOutput->mReference->GetRefCount() == uint32(2));
			// References are plain and uncounted in C#; a count of 2 means mReference and mReferenceConst are the two holders of the one object that was read back
			CHECK(object.ReferenceEquals(output.mReference, output.mReferenceConst));
			// Original: CHECK(inOutput->mReferenceConst->GetRefCount() == uint32(2));
			// Same object again, seen from mReferenceConst; also the object mPointer refers to
			CHECK(object.ReferenceEquals(output.mReferenceConst, output.mPointer));
		}

		CHECK(input.mBase2 == output.mBase2);
	}

	[Fact]
	public void TestObjectStreamLoadSaveText()
	{
		Factory.sInstance.Register(typeof(TestSerializable));

		TestSerializable test = CreateTestObject();

		var stream = new StringBuilder();
		CHECK(ObjectStreamOut.sWriteObject(stream, ObjectStreamOut.EStreamType.Text, test));

		TestSerializable? test_out = null;
		CHECK(ObjectStreamIn.sReadObject(stream, out test_out));
		if (test_out == null)
			return;

		// Check that DynamicCast returns the right offsets
		CHECK((test_out as TestSerializable) == test_out);
		CHECK((test_out as TestSerializableBase) == (TestSerializableBase)test_out);
		// Original: CHECK(DynamicCast<TestSerializableBase2>(test_out) == static_cast<TestSerializableBase2 *>(test_out));
		// TestSerializableBase2 is not a base of TestSerializable in C# (single inheritance; its field is repeated in TestSerializable), so there is no second base sub-object whose pointer offset could be checked

		CompareObjects(test, test_out);
	}

	[Fact]
	public void TestObjectStreamLoadSaveBinary()
	{
		Factory.sInstance.Register(typeof(TestSerializable));

		TestSerializable test = CreateTestObject();

		var stream = new StringBuilder();
		CHECK(ObjectStreamOut.sWriteObject(stream, ObjectStreamOut.EStreamType.Binary, test));

		TestSerializable? test_out = null;
		CHECK(ObjectStreamIn.sReadObject(stream, out test_out));
		if (test_out == null)
			return;

		CompareObjects(test, test_out);
	}
}
