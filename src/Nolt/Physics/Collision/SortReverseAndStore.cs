// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// This function will sort values from high to low and only keep the ones that are less than inMaxValue
	/// @param inValues Values to be sorted
	/// @param inMaxValue Values need to be less than this to keep them
	/// @param ioIdentifiers 4 identifiers that will be sorted in the same way as the values
	/// @param outValues The values are stored here from high to low
	/// @return The number of values that were kept
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static int SortReverseAndStore(Vec4Arg inValues, float inMaxValue, ref UVec4 ioIdentifiers, Span<float> outValues)
	{
		// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
		Vec4 values = inValues;
		Vec4.sSort4Reverse(ref values, ref ioIdentifiers);

		// Count how many results are less than the max value
		UVec4 closer = Vec4.sLess(values, Vec4.sReplicate(inMaxValue));
		int num_results = closer.CountTrues();

		// Shift the values so that only the ones that are less than max are kept
		values = values.ReinterpretAsInt().ShiftComponents4Minus(num_results).ReinterpretAsFloat();
		ioIdentifiers = ioIdentifiers.ShiftComponents4Minus(num_results);

		// Store the values
		values.StoreFloat4(out Unsafe.As<float, Float4>(ref outValues[0]));

		return num_results;
	}

	/// <summary>
	/// Shift the elements so that the identifiers that correspond with the trues in inValue come first
	/// @param inValue Values to test for true or false
	/// @param ioIdentifiers the identifiers that are shifted, on return they are shifted
	/// @return The number of trues
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static int CountAndSortTrues(UVec4Arg inValue, ref UVec4 ioIdentifiers)
	{
		// Sort the hits
		ioIdentifiers = UVec4.sSort4True(inValue, ioIdentifiers);

		// Return the amount of hits
		return inValue.CountTrues();
	}
}
