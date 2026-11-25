// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Sample implementation of PhysicsMaterial that just holds the needed properties directly
/// </summary>
public class PhysicsMaterialSimple : PhysicsMaterial
{
	/// <summary>
	/// Constructor
	/// </summary>
	public PhysicsMaterialSimple()
	{
	}

	public PhysicsMaterialSimple(string inName, ColorArg inColor)
	{
		mDebugName = inName;
		mDebugColor = inColor;
	}

	// Properties
	public override string GetDebugName()
	{
		return mDebugName;
	}

	public override Color GetDebugColor()
	{
		return mDebugColor;
	}

	// See: PhysicsMaterial::SaveBinaryState
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		inStream.Write(mDebugName);
		inStream.Write(mDebugColor);
	}

	// See: PhysicsMaterial::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		inStream.Read(ref mDebugName);
		inStream.Read(ref mDebugColor);
	}

	/// <summary>
	/// Name of the material, used for debugging purposes
	/// </summary>
	[Serialize(0)]
	private string mDebugName = "";

	/// <summary>
	/// Color of the material, used to render the shapes
	/// </summary>
	[Serialize(1)]
	private Color mDebugColor = Color.sGrey;
}
