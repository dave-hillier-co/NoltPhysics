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

	public Triangle(in Float3 v1, in Float3 v2, in Float3 v3, uint32 materialIndex = 0, uint32 userData = 0)
	{
		mV[0] = v1;
		mV[1] = v2;
		mV[2] = v3;
		mMaterialIndex = materialIndex;
		mUserData = userData;
	}

	public Triangle(Vec3Arg v1, Vec3Arg v2, Vec3Arg v3, uint32 materialIndex = 0, uint32 userData = 0)
	{
		mMaterialIndex = materialIndex;
		mUserData = userData;
		v1.StoreFloat3(out mV[0]);
		v2.StoreFloat3(out mV[1]);
		v3.StoreFloat3(out mV[2]);
	}

	/// <summary>
	/// Get center of triangle
	/// </summary>
	public readonly Vec3 GetCentroid() => (Vec3.sLoadFloat3Unsafe(mV[0]) + Vec3.sLoadFloat3Unsafe(mV[1]) + Vec3.sLoadFloat3Unsafe(mV[2])) * (1.0f / 3.0f);

	[System.Runtime.CompilerServices.InlineArray(3)]
	public struct mV_Array
	{
		private Float3 _element0;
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
