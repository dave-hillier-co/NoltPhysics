// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;
using System.Runtime.CompilerServices;

namespace Nolt;

/// <summary>
/// An object layer can be mapped to a broadphase layer. Objects with the same broadphase layer will end up in the same sub structure (usually a tree) of the broadphase.
/// When there are many layers, this reduces the total amount of sub structures the broad phase needs to manage. Usually you want objects that don't collide with each other
/// in different broad phase layers, but there could be exceptions if objects layers only contain a minor amount of objects so it is not beneficial to give each layer its
/// own sub structure in the broadphase.
/// Note: This class requires explicit casting from and to Type to avoid confusion with ObjectLayer
/// </summary>
public struct BroadPhaseLayer
{
	// using Type = uint8;

	// BroadPhaseLayer() = default;

	/// <summary>
	/// Constructor
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public BroadPhaseLayer(uint8 inValue)
	{
		mValue = inValue;
	}

	// BroadPhaseLayer(const BroadPhaseLayer &) = default;
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public BroadPhaseLayer(in BroadPhaseLayer inRHS)
	{
		mValue = inRHS.mValue;
	}

	// BroadPhaseLayer &operator = (const BroadPhaseLayer &) = default;
	// C# assignment copies the fields; no declaration is needed.

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator ==(in BroadPhaseLayer inLHS, in BroadPhaseLayer inRHS)
	{
		return inLHS.mValue == inRHS.mValue;
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator !=(in BroadPhaseLayer inLHS, in BroadPhaseLayer inRHS)
	{
		return inLHS.mValue != inRHS.mValue;
	}

	public override bool Equals(object obj)
	{
		return obj is BroadPhaseLayer other && this == other;
	}

	public override int GetHashCode()
	{
		throw new NotSupportedException();
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator <(in BroadPhaseLayer inLHS, in BroadPhaseLayer inRHS)
	{
		return inLHS.mValue < inRHS.mValue;
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator >(in BroadPhaseLayer inLHS, in BroadPhaseLayer inRHS)
	{
		return inLHS.mValue > inRHS.mValue;
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static explicit operator uint8(in BroadPhaseLayer inLHS)
	{
		return inLHS.mValue;
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly uint8 GetValue()
	{
		return mValue;
	}

	private uint8 mValue;
}

public static partial class JPH
{
	/// <summary>
	/// Constant value used to indicate an invalid broad phase layer
	/// </summary>
	public static readonly BroadPhaseLayer cBroadPhaseLayerInvalid = new BroadPhaseLayer(0xff);
}

/// <summary>
/// Interface that the application should implement to allow mapping object layers to broadphase layers
/// </summary>
public abstract class BroadPhaseLayerInterface
{
	// Destructor: virtual ~BroadPhaseLayerInterface() = default; is deleted.

	/// <summary>
	/// Return the number of broadphase layers there are
	/// </summary>
	public abstract uint GetNumBroadPhaseLayers();

	/// <summary>
	/// Convert an object layer to the corresponding broadphase layer
	/// </summary>
	public abstract BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer inLayer);

#if JPH_PROFILE_ENABLED
	/// <summary>
	/// Get the user readable name of a broadphase layer (debugging purposes)
	/// </summary>
	public abstract string GetBroadPhaseLayerName(BroadPhaseLayer inLayer);
#endif // JPH_EXTERNAL_PROFILE || JPH_PROFILE_ENABLED
}

/// <summary>
/// Class to test if an object can collide with a broadphase layer. Used while finding collision pairs.
/// </summary>
public class ObjectVsBroadPhaseLayerFilter
{
	// Destructor: virtual ~ObjectVsBroadPhaseLayerFilter() = default; is deleted.

	/// <summary>
	/// Returns true if an object layer should collide with a broadphase layer
	/// </summary>
	public virtual bool ShouldCollide(ObjectLayer inLayer1, BroadPhaseLayer inLayer2)
	{
		return true;
	}
}

/// <summary>
/// Filter class for broadphase layers
/// </summary>
public class BroadPhaseLayerFilter
{
	// Destructor: virtual ~BroadPhaseLayerFilter() = default; is deleted.

	/// <summary>
	/// Function to filter out broadphase layers when doing collision query test (return true to allow testing against objects with this layer)
	/// </summary>
	public virtual bool ShouldCollide(BroadPhaseLayer inLayer)
	{
		return true;
	}
}

/// <summary>
/// Default filter class that uses the pair filter in combination with a specified layer to filter layers
/// </summary>
public class DefaultBroadPhaseLayerFilter : BroadPhaseLayerFilter
{
	/// <summary>
	/// Constructor
	/// </summary>
	public DefaultBroadPhaseLayerFilter(ObjectVsBroadPhaseLayerFilter inObjectVsBroadPhaseLayerFilter, ObjectLayer inLayer)
	{
		mObjectVsBroadPhaseLayerFilter = inObjectVsBroadPhaseLayerFilter;
		mLayer = inLayer;
	}

	// See BroadPhaseLayerFilter::ShouldCollide
	public override bool ShouldCollide(BroadPhaseLayer inLayer)
	{
		return mObjectVsBroadPhaseLayerFilter.ShouldCollide(mLayer, inLayer);
	}

	private ObjectVsBroadPhaseLayerFilter mObjectVsBroadPhaseLayerFilter;
	private ObjectLayer mLayer;
}

/// <summary>
/// Allows objects from a specific broad phase layer only
/// </summary>
public class SpecifiedBroadPhaseLayerFilter : BroadPhaseLayerFilter
{
	/// <summary>
	/// Constructor
	/// </summary>
	public SpecifiedBroadPhaseLayerFilter(BroadPhaseLayer inLayer)
	{
		mLayer = inLayer;
	}

	// See BroadPhaseLayerFilter::ShouldCollide
	public override bool ShouldCollide(BroadPhaseLayer inLayer)
	{
		return mLayer == inLayer;
	}

	private BroadPhaseLayer mLayer;
}
