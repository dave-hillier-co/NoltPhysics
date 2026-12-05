// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Port: written by hand (dispositions: TestFramework/Utils/AssetStream). The source finds the Assets folder per platform; this
// searches JOLT_ASSETS, then every Assets folder from the program upwards, as the C++ PerformanceTest does, then ./Assets.
// The open mode is dropped: Get() is a binary stream, and text is read through a StreamReader over it.

namespace Nolt;

/// <summary>An istream interface that reads data from a file in the Assets folder</summary>
public sealed class AssetStream : IDisposable
{
	/// <summary>Constructor</summary>
	public AssetStream(string inFileName)
	{
		string path = sFind(inFileName);
		if (path == null)
			FatalError($"Failed to open file {sGetAssetsBasePath() + inFileName}");
		mStream = File.OpenRead(path);
	}

	/// <summary>Get the path to the assets folder, with a trailing separator</summary>
	public static string sGetAssetsBasePath()
	{
		return sGetBasePaths()[0];
	}

	/// <summary>Check if a file exists in the Assets folder</summary>
	public static bool sExists(string inFileName)
	{
		return sFind(inFileName) != null;
	}

	// The asset folders, searched in order: JOLT_ASSETS, every Assets folder from the program's folder upwards (the build puts
	// the compiled shaders in one next to the program, the models are in Jolt's), then ./Assets
	private static string[] sGetBasePaths()
	{
		if (sBasePaths != null)
			return sBasePaths;

		var paths = new List<string>();
		string env = Environment.GetEnvironmentVariable("JOLT_ASSETS");
		if (!string.IsNullOrEmpty(env) && Directory.Exists(env))
			paths.Add(Path.TrimEndingDirectorySeparator(Path.GetFullPath(env)) + Path.DirectorySeparatorChar);
		for (DirectoryInfo dir = new(AppContext.BaseDirectory); dir != null; dir = dir.Parent)
		{
			string candidate = Path.Combine(dir.FullName, "Assets");
			if (Directory.Exists(candidate))
				paths.Add(candidate + Path.DirectorySeparatorChar);
		}
		paths.Add(Path.Combine(Directory.GetCurrentDirectory(), "Assets") + Path.DirectorySeparatorChar);
		return sBasePaths = paths.ToArray();
	}

	private static string sFind(string inFileName)
	{
		foreach (string path in sGetBasePaths())
			if (File.Exists(path + inFileName))
				return path + inFileName;
		return null;
	}

	/// <summary>Get the stream</summary>
	public Stream Get()
	{
		return mStream;
	}

	public void Dispose()
	{
		mStream.Dispose();
	}

	private static string[] sBasePaths;
	private readonly FileStream mStream;
}
