// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

public static partial class TestFrameworkGlobals
{
	// Read file contents
	/// <summary>
	/// Read file contents into byte vector
	/// </summary>
	public static List<byte> ReadData(string inFileName)
	{
		List<byte> data = new List<byte>();
		using var asset_stream = new AssetStream(inFileName);
		Stream input = asset_stream.Get();
		input.Seek(0, SeekOrigin.End);
		// PORT-TODO(type): std::ifstream::pos_type has no type map entry; long is assumed from stream.Position
		long length = input.Position;
		input.Seek(0, SeekOrigin.Begin);
		data.Resize((int)(size_t)length);
		bool failed = false;
		failed |= input.ReadAtLeast(CollectionsMarshal.AsSpan(data), (int)length, throwOnEndOfStream: false) < (int)length;
		if (failed)
			FatalError(string.Create(CultureInfo.InvariantCulture, $"Unable to read file: {inFileName}"));
		return data;
	}
}
