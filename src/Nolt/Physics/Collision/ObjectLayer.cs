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
	public const ObjectLayer cObjectLayerInvalid = unchecked((ObjectLayer)~(ObjectLayer)0U);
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
	public virtual bool ShouldCollide(ObjectLayer layer) => true;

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
	public virtual bool ShouldCollide(ObjectLayer layer1, ObjectLayer layer2) => true;
}

/// <summary>
/// Default filter class that uses the pair filter in combination with a specified layer to filter layers
/// </summary>
public class DefaultObjectLayerFilter : ObjectLayerFilter
{
	/// <summary>
	/// Constructor
	/// </summary>
	public DefaultObjectLayerFilter(ObjectLayerPairFilter objectLayerPairFilter, ObjectLayer layer)
	{
		_objectLayerPairFilter = objectLayerPairFilter;
		_layer = layer;
	}

	/// <summary>
	/// Copy constructor
	/// </summary>
	public DefaultObjectLayerFilter(DefaultObjectLayerFilter rhs)
	{
		_objectLayerPairFilter = rhs._objectLayerPairFilter;
		_layer = rhs._layer;
	}

	// See ObjectLayerFilter::ShouldCollide
	public override bool ShouldCollide(ObjectLayer layer) => _objectLayerPairFilter.ShouldCollide(_layer, layer);

	private readonly ObjectLayerPairFilter _objectLayerPairFilter;
	private readonly ObjectLayer _layer;
}

/// <summary>
/// Allows objects from a specific layer only
/// </summary>
public class SpecifiedObjectLayerFilter : ObjectLayerFilter
{
	/// <summary>
	/// Constructor
	/// </summary>
	public SpecifiedObjectLayerFilter(ObjectLayer layer)
	{
		_layer = layer;
	}

	// See ObjectLayerFilter::ShouldCollide
	public override bool ShouldCollide(ObjectLayer layer) => _layer == layer;

	private readonly ObjectLayer _layer;
}
