// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Enum used by PhysicsSystem to report error conditions during the PhysicsSystem::Update call. This is a bit field, multiple errors can trigger in the same update.
/// </summary>
public enum EPhysicsUpdateError : uint32
{
	/// <summary>No errors</summary>
	None					= 0,
	/// <summary>The manifold cache is full, this means that the total number of contacts between bodies is too high. Some contacts were ignored. Increase inMaxContactConstraints in PhysicsSystem::Init.</summary>
	ManifoldCacheFull		= 1 << 0,
	/// <summary>The body pair cache is full, this means that too many bodies contacted. Some contacts were ignored. Increase inMaxBodyPairs in PhysicsSystem::Init.</summary>
	BodyPairCacheFull		= 1 << 1,
	/// <summary>The contact constraints buffer is full. Some contacts were ignored. Increase inMaxContactConstraints in PhysicsSystem::Init.</summary>
	ContactConstraintsFull	= 1 << 2,
}

// PORT-TODO(other): C# does not allow operator declarations outside a type that contains one of its operands, and an enum cannot declare operators, so the OR and AND operators below are not declared. The built-in enum | and & operators on EPhysicsUpdateError provide the same bitwise result, and |= is derived by C# from |.
// /// OR operator for EPhysicsUpdateError
// inline EPhysicsUpdateError operator | (EPhysicsUpdateError inA, EPhysicsUpdateError inB)
// {
// 	return static_cast<EPhysicsUpdateError>(static_cast<uint32>(inA) | static_cast<uint32>(inB));
// }
//
// /// OR operator for EPhysicsUpdateError
// inline EPhysicsUpdateError operator |= (EPhysicsUpdateError &ioA, EPhysicsUpdateError inB)
// {
// 	ioA = ioA | inB;
// 	return ioA;
// }
//
// /// AND operator for EPhysicsUpdateError
// inline EPhysicsUpdateError operator & (EPhysicsUpdateError inA, EPhysicsUpdateError inB)
// {
// 	return static_cast<EPhysicsUpdateError>(static_cast<uint32>(inA) & static_cast<uint32>(inB));
// }
