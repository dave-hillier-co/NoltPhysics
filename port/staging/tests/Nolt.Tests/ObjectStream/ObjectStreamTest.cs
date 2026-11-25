// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Text;

namespace Nolt;

public enum TestEnum
{
	A,
	B,
	C
}

public static partial class JPH
{
	// Enumerators of TestEnum, emitted so unqualified uses compile
	internal const TestEnum A = TestEnum.A;
	internal const TestEnum B = TestEnum.B;
	internal const TestEnum C = TestEnum.C;
}

internal class TestSerializableBase
{
	public TestSerializableBase()
	{
	}

	public TestSerializableBase(TestSerializableBase inRHS)
	{
		mUInt8 = inRHS.mUInt8;
		mUInt16 = inRHS.mUInt16;
		mInt = inRHS.mInt;
		mUInt32 = inRHS.mUInt32;
		mUInt64 = inRHS.mUInt64;
		mFloat = inRHS.mFloat;
		mDouble = inRHS.mDouble;
		mBool = inRHS.mBool;
		mFloat3 = inRHS.mFloat3;
		mFloat4 = inRHS.mFloat4;
		mDouble3 = inRHS.mDouble3;
		mQuat = inRHS.mQuat;
		mVec3 = inRHS.mVec3;
		mDVec3 = inRHS.mDVec3;
		mVec4 = inRHS.mVec4;
		mUVec4 = inRHS.mUVec4;
		mMat44 = inRHS.mMat44;
		mDMat44 = inRHS.mDMat44;
		mString = inRHS.mString;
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
	public Float3 mFloat3 = new Float3();
	[Serialize(9)]
	public Float4 mFloat4 = new Float4();
	[Serialize(10)]
	public Double3 mDouble3 = new Double3();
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

	public TestSerializableBase2(TestSerializableBase2 inRHS)
	{
		mBase2 = inRHS.mBase2;
	}

	[Serialize(0)]
	public uint32 mBase2 = 0;
}

// PORT-TODO(flatten): the source derives from TestSerializableBase and TestSerializableBase2; C# allows one base class, so only TestSerializableBase is the base here
internal class TestSerializable : TestSerializableBase
{
	public TestSerializable()
	{
	}

	public TestSerializable(TestSerializable inRHS) : base(inRHS)
	{
		mEnum = inRHS.mEnum;
		mIntVector = new List<int>(inRHS.mIntVector);
		mBoolVector = inRHS.mBoolVector;
		inRHS.mFloatVector.AsSpan().CopyTo(mFloatVector);
		for (int i = 0; i < mArrayOfVector.Length; ++i)
			mArrayOfVector[i] = new List<float>(inRHS.mArrayOfVector[i]);
		mVectorOfVector = new List<List<int>>();
		foreach (List<int> inner in inRHS.mVectorOfVector)
			mVectorOfVector.Add(new List<int>(inner));
		mPointer = inRHS.mPointer;
		mReference = inRHS.mReference;
		mReferenceConst = inRHS.mReferenceConst;
	}

	[Serialize(0)]
	public TestEnum mEnum = A;
	[Serialize(1)]
	public List<int> mIntVector = new List<int>();
	[Serialize(2)]
	public StaticArray_10<bool> mBoolVector = new StaticArray_10<bool>();
	[Serialize(3)]
	public float[] mFloatVector = [0, 0, 0];
	[Serialize(4)]
	public List<float>[] mArrayOfVector = [new List<float>(), new List<float>(), new List<float>()];
	[Serialize(5)]
	public List<List<int>> mVectorOfVector = new List<List<int>>();
	[SerializePointer]
	[Serialize(6)]
	public TestSerializable? mPointer = null;
	[Serialize(7)]
	public TestSerializable? mReference = null;
	[Serialize(8)]
	public TestSerializable? mReferenceConst = null;
}

public class ObjectStreamTest
{
	private static TestSerializable CreateTestObject()
	{
		TestSerializable test = new TestSerializable();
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
		// PORT-TODO(flatten): mBase2 is declared on TestSerializableBase2, which is not a base of TestSerializable in C#
		test.mBase2 = 0x9876;

		TestSerializable test2 = new TestSerializable();
		test2.mFloat = 4.5f;
		test.mPointer = test2;
		test.mReference = test2;
		test.mReferenceConst = test2;

		return test;
	}

	private static void CompareObjects(TestSerializable inInput, TestSerializable inOutput)
	{
		CHECK(inInput.mUInt8 == inOutput.mUInt8);
		CHECK((int)inInput.mUInt16 == (int)inOutput.mUInt16);
		CHECK(inInput.mInt == inOutput.mInt);
		CHECK(inInput.mUInt32 == inOutput.mUInt32);
		CHECK(inInput.mUInt64 == inOutput.mUInt64);
		CHECK(inInput.mFloat == inOutput.mFloat);
		CHECK(inInput.mDouble == inOutput.mDouble);
		CHECK(inInput.mBool == inOutput.mBool);
		CHECK(inInput.mFloat3 == inOutput.mFloat3);
		CHECK(inInput.mFloat4 == inOutput.mFloat4);
		CHECK(inInput.mDouble3 == inOutput.mDouble3);
		CHECK(inInput.mQuat == inOutput.mQuat);
		CHECK(inInput.mVec3 == inOutput.mVec3);
		CHECK(inInput.mDVec3 == inOutput.mDVec3);
		CHECK(inInput.mVec4 == inOutput.mVec4);
		CHECK(inInput.mUVec4 == inOutput.mUVec4);
		CHECK(inInput.mMat44 == inOutput.mMat44);
		CHECK(inInput.mDMat44 == inOutput.mDMat44);
		CHECK(inInput.mString == inOutput.mString);
		CHECK(inInput.mEnum == inOutput.mEnum);
		// PORT-TODO(other): Array<T> == compares contents in the source; List<T> == compares references
		CHECK(inInput.mIntVector == inOutput.mIntVector);
		// PORT-TODO(other): StaticArray == is not mapped by the conventions
		CHECK(inInput.mBoolVector == inOutput.mBoolVector);

		// PORT-TODO(other): size() of a C array is not mapped by the conventions
		for (uint32 i = 0; i < size(inInput.mFloatVector); ++i)
			CHECK(inInput.mFloatVector[i] == inOutput.mFloatVector[i]);

		// PORT-TODO(other): size() of a C array is not mapped by the conventions
		for (uint32 i = 0; i < size(inInput.mArrayOfVector); ++i)
			// PORT-TODO(other): Array<T> == compares contents in the source; List<T> == compares references
			CHECK(inInput.mArrayOfVector[i] == inOutput.mArrayOfVector[i]);

		// PORT-TODO(other): Array<T> == compares contents in the source; List<T> == compares references
		CHECK(inInput.mVectorOfVector == inOutput.mVectorOfVector);

		CHECK(inOutput.mPointer == inOutput.mReference);
		CHECK(inOutput.mPointer == inOutput.mReferenceConst);

		if (inInput.mPointer == null)
			CHECK(inOutput.mPointer == null);
		else
		{
			CHECK(inInput.mPointer != inOutput.mPointer);
			CompareObjects(inInput.mPointer, inOutput.mPointer);
			// PORT-TODO(other): Ref GetRefCount has no equivalent; review the call site
			CHECK(inOutput.mReference.GetRefCount() == (uint32)2);
			// PORT-TODO(other): Ref GetRefCount has no equivalent; review the call site
			CHECK(inOutput.mReferenceConst.GetRefCount() == (uint32)2);
		}

		// PORT-TODO(flatten): mBase2 is declared on TestSerializableBase2, which is not a base of TestSerializable in C#
		CHECK(inInput.mBase2 == inOutput.mBase2);
	}

	[Fact]
	public void TestObjectStreamLoadSaveText()
	{
		Factory.sInstance.Register(typeof(TestSerializable));

		TestSerializable test = CreateTestObject();

		var stream = new StringBuilder();
		CHECK(ObjectStreamOut.sWriteObject(stream, ObjectStreamOut.EStreamType.Text, test));

		TestSerializable? test_out = null;
		CHECK(ObjectStreamIn.sReadObject(stream, test_out));
		if (test_out == null)
			return;

		// Check that DynamicCast returns the right offsets
		CHECK((test_out as TestSerializable) == test_out);
		CHECK((test_out as TestSerializableBase) == (TestSerializableBase)test_out);
		// PORT-TODO(flatten): TestSerializableBase2 is not a base of TestSerializable in C#
		CHECK((test_out as TestSerializableBase2) == (TestSerializableBase2)test_out);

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
		CHECK(ObjectStreamIn.sReadObject(stream, test_out));
		if (test_out == null)
			return;

		CompareObjects(test, test_out);
	}
}
