// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// A simple triangle and its material
/// </summary>
public struct Triangle
{
	/// <summary>
	/// Constructor
	/// </summary>
	public Triangle() { }

	public Triangle(in Float3 inV1, in Float3 inV2, in Float3 inV3, uint32 inMaterialIndex = 0, uint32 inUserData = 0)
	{
		mV = [inV1, inV2, inV3];
		mMaterialIndex = inMaterialIndex;
		mUserData = inUserData;
	}

	public Triangle(Vec3Arg inV1, Vec3Arg inV2, Vec3Arg inV3, uint32 inMaterialIndex = 0, uint32 inUserData = 0)
	{
		mMaterialIndex = inMaterialIndex;
		mUserData = inUserData;
		// PORT-TODO(type): StoreFloat3 takes a pointer to a struct element (&mV[n]); the pointer-parameter mapping for struct kinds is not in the brief
		inV1.StoreFloat3(&mV[0]);
		inV2.StoreFloat3(&mV[1]);
		inV3.StoreFloat3(&mV[2]);
	}

	/// <summary>
	/// Get center of triangle
	/// </summary>
	public readonly Vec3 GetCentroid()
	{
		return (Vec3.sLoadFloat3Unsafe(mV[0]) + Vec3.sLoadFloat3Unsafe(mV[1]) + Vec3.sLoadFloat3Unsafe(mV[2])) * (1.0f / 3.0f);
	}

	[System.Runtime.CompilerServices.InlineArray(3)]
	public struct mV_Array
	{
		private Float3 mElement0;
	}

	/// <summary>
	/// Vertices
	/// </summary>
	public mV_Array mV;

	/// <summary>
	/// Follows mV[3] so that we can read mV as 4 vectors
	/// </summary>
	public uint32 mMaterialIndex = 0;

	/// <summary>
	/// User data that can be used for anything by the application, e.g. for tracking the original index of the triangle
	/// </summary>
	public uint32 mUserData = 0;
}

// using TriangleList = Array<Triangle>;
