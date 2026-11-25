// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Enum used in BodyCreationSettings and MotionProperties to indicate which degrees of freedom a body has
/// </summary>
public enum EAllowedDOFs : uint8
{
	/// <summary>
	/// No degrees of freedom are allowed. Note that this is not valid and will crash. Use a static body instead.
	/// </summary>
	None = 0b000000,

	/// <summary>
	/// All degrees of freedom are allowed
	/// </summary>
	All = 0b111111,

	/// <summary>
	/// Body can move in world space X axis
	/// </summary>
	TranslationX = 0b000001,

	/// <summary>
	/// Body can move in world space Y axis
	/// </summary>
	TranslationY = 0b000010,

	/// <summary>
	/// Body can move in world space Z axis
	/// </summary>
	TranslationZ = 0b000100,

	/// <summary>
	/// Body can rotate around world space X axis
	/// </summary>
	RotationX = 0b001000,

	/// <summary>
	/// Body can rotate around world space Y axis
	/// </summary>
	RotationY = 0b010000,

	/// <summary>
	/// Body can rotate around world space Z axis
	/// </summary>
	RotationZ = 0b100000,

	/// <summary>
	/// Body can only move in X and Y axis and rotate around Z axis
	/// </summary>
	Plane2D = TranslationX | TranslationY | RotationZ,
}

/// <summary>
/// Bitwise OR operator for EAllowedDOFs
/// </summary>
// PORT-TODO(other): free operator on enum EAllowedDOFs cannot be declared in static class JPH; C# enums provide | natively
// constexpr EAllowedDOFs operator | (EAllowedDOFs inLHS, EAllowedDOFs inRHS)
// {
// 	return EAllowedDOFs(uint8(inLHS) | uint8(inRHS));
// }

/// <summary>
/// Bitwise AND operator for EAllowedDOFs
/// </summary>
// PORT-TODO(other): free operator on enum EAllowedDOFs cannot be declared in static class JPH; C# enums provide & natively
// constexpr EAllowedDOFs operator & (EAllowedDOFs inLHS, EAllowedDOFs inRHS)
// {
// 	return EAllowedDOFs(uint8(inLHS) & uint8(inRHS));
// }

/// <summary>
/// Bitwise XOR operator for EAllowedDOFs
/// </summary>
// PORT-TODO(other): free operator on enum EAllowedDOFs cannot be declared in static class JPH; C# enums provide ^ natively
// constexpr EAllowedDOFs operator ^ (EAllowedDOFs inLHS, EAllowedDOFs inRHS)
// {
// 	return EAllowedDOFs(uint8(inLHS) ^ uint8(inRHS));
// }

/// <summary>
/// Bitwise NOT operator for EAllowedDOFs
/// </summary>
// PORT-TODO(other): free operator on enum EAllowedDOFs cannot be declared in static class JPH; C# enums provide ~ natively
// constexpr EAllowedDOFs operator ~ (EAllowedDOFs inAllowedDOFs)
// {
// 	return EAllowedDOFs(~uint8(inAllowedDOFs));
// }

/// <summary>
/// Bitwise OR assignment operator for EAllowedDOFs
/// </summary>
// PORT-TODO(other): free compound operator on enum EAllowedDOFs cannot be declared in static class JPH; C# derives |= from |
// constexpr EAllowedDOFs & operator |= (EAllowedDOFs &ioLHS, EAllowedDOFs inRHS)
// {
// 	ioLHS = ioLHS | inRHS;
// 	return ioLHS;
// }

/// <summary>
/// Bitwise AND assignment operator for EAllowedDOFs
/// </summary>
// PORT-TODO(other): free compound operator on enum EAllowedDOFs cannot be declared in static class JPH; C# derives &= from &
// constexpr EAllowedDOFs & operator &= (EAllowedDOFs &ioLHS, EAllowedDOFs inRHS)
// {
// 	ioLHS = ioLHS & inRHS;
// 	return ioLHS;
// }

/// <summary>
/// Bitwise XOR assignment operator for EAllowedDOFs
/// </summary>
// PORT-TODO(other): free compound operator on enum EAllowedDOFs cannot be declared in static class JPH; C# derives ^= from ^
// constexpr EAllowedDOFs & operator ^= (EAllowedDOFs &ioLHS, EAllowedDOFs inRHS)
// {
// 	ioLHS = ioLHS ^ inRHS;
// 	return ioLHS;
// }
