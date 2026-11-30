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
		_debugName = name;
		_debugColor = color;
	}

	// Properties
	public override string GetDebugName() => _debugName;

	public override Color GetDebugColor() => _debugColor;

	// See: PhysicsMaterial::SaveBinaryState
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(_debugName);
		stream.Write(_debugColor);
	}

	// See: PhysicsMaterial::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref _debugName);
		stream.Read(ref _debugColor);
	}

	/// <summary>
	/// Name of the material, used for debugging purposes
	/// </summary>
	[Serialize(0, "mDebugName")]
	private string _debugName = "";

	/// <summary>
	/// Color of the material, used to render the shapes
	/// </summary>
	[Serialize(1, "mDebugColor")]
	private Color _debugColor = Color.sGrey;
}
