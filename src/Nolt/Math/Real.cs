// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Math/Real.h selects the precision of positions: Real, RVec3, RMat44 and their argument aliases are
// float based by default and double based when JPH_DOUBLE_PRECISION is defined. A C# alias cannot be
// declared in a namespace for the whole project, so each one is a global using in Aliases.g.cs, which
// the port gate generates from port/aliases.json. JPH_RVECTOR_ALIGNMENT is declared with the other
// alignment constants in Core/Core.cs.

namespace Nolt;
