// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>Camera position and orientation</summary>
public struct CameraState
{
	public CameraState()
	{
		mPos = RVec3.sZero();
		mForward = new Vec3(0, 0, -1);
		mUp = new Vec3(0, 1, 0);
		mFOVY = DegreesToRadians(70.0f);
	}

	/// <summary>Camera position</summary>
	public RVec3 mPos;

	/// <summary>Camera forward vector</summary>
	public Vec3 mForward;

	/// <summary>Camera up vector</summary>
	public Vec3 mUp;

	/// <summary>Field of view in radians in up direction</summary>
	public float mFOVY;
}
