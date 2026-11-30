// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// This function will sort values from high to low and only keep the ones that are less than maxValue
	/// </summary>
	/// <param name="inValues">Values to be sorted</param>
	/// <param name="maxValue">Values need to be less than this to keep them</param>
	/// <param name="identifiers">4 identifiers that will be sorted in the same way as the values</param>
	/// <param name="outValues">The values are stored here from high to low</param>
	/// <returns>The number of values that were kept</returns>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static int SortReverseAndStore(Vec4 inValues, float maxValue, ref UVec4 identifiers, Span<float> outValues)
	{
		// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
		Vec4 values = inValues;
		Vec4.Sort4Reverse(ref values, ref identifiers);

		// Count how many results are less than the max value
		UVec4 closer = Vec4.Less(values, Vec4.Replicate(maxValue));
		int numResults = closer.CountTrues();

		// Shift the values so that only the ones that are less than max are kept
		values = values.ReinterpretAsInt().ShiftComponents4Minus(numResults).ReinterpretAsFloat();
		identifiers = identifiers.ShiftComponents4Minus(numResults);

		// Store the values
		values.StoreFloat4(out Unsafe.As<float, Float4>(ref outValues[0]));

		return numResults;
	}

	/// <summary>
	/// Shift the elements so that the identifiers that correspond with the trues in value come first
	/// </summary>
	/// <param name="value">Values to test for true or false</param>
	/// <param name="identifiers">the identifiers that are shifted, on return they are shifted</param>
	/// <returns>The number of trues</returns>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static int CountAndSortTrues(UVec4 value, ref UVec4 identifiers)
	{
		// Sort the hits
		identifiers = UVec4.Sort4True(value, identifiers);

		// Return the amount of hits
		return value.CountTrues();
	}
}
