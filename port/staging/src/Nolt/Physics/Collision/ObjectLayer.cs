// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Layer that objects can be in, determines which other objects it can collide with
	/// </summary>
	// using ObjectLayer = uint16;

	/// <summary>
	/// Constant value used to indicate an invalid object layer
	/// </summary>
	public const ObjectLayer cObjectLayerInvalid = (ObjectLayer)~(ObjectLayer)0U;
}

/// <summary>
/// Filter class for object layers
/// </summary>
public class ObjectLayerFilter
{
	// Destructor

	/// <summary>
	/// Function to filter out object layers when doing collision query test (return true to allow testing against objects with this layer)
	/// </summary>
	public virtual bool ShouldCollide(ObjectLayer inLayer)
	{
		return true;
	}

}

/// <summary>
/// Filter class to test if two objects can collide based on their object layer. Used while finding collision pairs.
/// </summary>
public class ObjectLayerPairFilter
{
	// Destructor

	/// <summary>
	/// Returns true if two layers can collide
	/// </summary>
	public virtual bool ShouldCollide(ObjectLayer inLayer1, ObjectLayer inLayer2)
	{
		return true;
	}
}

/// <summary>
/// Default filter class that uses the pair filter in combination with a specified layer to filter layers
/// </summary>
public class DefaultObjectLayerFilter : ObjectLayerFilter
{
	/// <summary>
	/// Constructor
	/// </summary>
	public DefaultObjectLayerFilter(ObjectLayerPairFilter inObjectLayerPairFilter, ObjectLayer inLayer)
	{
		mObjectLayerPairFilter = inObjectLayerPairFilter;
		mLayer = inLayer;
	}

	/// <summary>
	/// Copy constructor
	/// </summary>
	// PORT-TODO(other): C# forbids a user-defined conversion from a type to itself, so the implicit conversion this non-explicit copy constructor implies is not emitted
	public DefaultObjectLayerFilter(DefaultObjectLayerFilter inRHS)
	{
		mObjectLayerPairFilter = inRHS.mObjectLayerPairFilter;
		mLayer = inRHS.mLayer;
	}

	// See ObjectLayerFilter::ShouldCollide
	public override bool ShouldCollide(ObjectLayer inLayer)
	{
		return mObjectLayerPairFilter.ShouldCollide(mLayer, inLayer);
	}

	private ObjectLayerPairFilter mObjectLayerPairFilter;
	private ObjectLayer mLayer;
}

/// <summary>
/// Allows objects from a specific layer only
/// </summary>
public class SpecifiedObjectLayerFilter : ObjectLayerFilter
{
	/// <summary>
	/// Constructor
	/// </summary>
	public SpecifiedObjectLayerFilter(ObjectLayer inLayer)
	{
		mLayer = inLayer;
	}

	// See ObjectLayerFilter::ShouldCollide
	public override bool ShouldCollide(ObjectLayer inLayer)
	{
		return mLayer == inLayer;
	}

	private ObjectLayer mLayer;
}
