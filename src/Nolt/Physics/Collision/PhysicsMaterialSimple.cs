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

	public PhysicsMaterialSimple(string name, ColorArg color)
	{
		mDebugName = name;
		mDebugColor = color;
	}

	// Properties
	public override string GetDebugName() => mDebugName;

	public override Color GetDebugColor() => mDebugColor;

	// See: PhysicsMaterial::SaveBinaryState
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(mDebugName);
		stream.Write(mDebugColor);
	}

	// See: PhysicsMaterial::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mDebugName);
		stream.Read(ref mDebugColor);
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
