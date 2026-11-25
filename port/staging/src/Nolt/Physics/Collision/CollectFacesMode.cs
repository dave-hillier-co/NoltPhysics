// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Whether or not to collect faces, used by CastShape and CollideShape
/// </summary>
public enum ECollectFacesMode : uint8
{
	/// <summary>
	/// mShape1/2Face is desired
	/// </summary>
	CollectFaces,
	/// <summary>
	/// mShape1/2Face is not desired
	/// </summary>
	NoFaces
}
