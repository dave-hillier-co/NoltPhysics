// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;

namespace Nolt;

// PORT-TODO(template): MutexType is called through lock() and unlock() and the brief gives no contract for it
/// <summary>
/// A mutex array protects a number of resources with a limited amount of mutexes.
/// It uses hashing to find the mutex of a particular object.
/// The idea is that if the amount of threads is much smaller than the amount of mutexes
/// that there is a relatively small chance that two different objects map to the same mutex.
/// </summary>
public class MutexArray<MutexType> : IDisposable
{
	// Constructor, constructs an empty mutex array that you need to initialize with Init()
	// MutexArray() = default;

	/// <summary>
	/// Memberwise copy constructor
	/// </summary>
	public MutexArray(MutexArray<MutexType> inRHS)
	{
		mMutexStorage = inRHS.mMutexStorage;
		mNumMutexes = inRHS.mNumMutexes;
	}

	/// <summary>
	/// Constructor, constructs an array with inNumMutexes entries
	/// </summary>
	public MutexArray(uint inNumMutexes) { Init(inNumMutexes); }

	/// <summary>
	/// Destructor
	/// </summary>
	// PORT-TODO(destructor): delete [] mMutexStorage has no direct C# form; the array is left to the garbage collector
	public void Dispose()
	{
	}

	/// <summary>
	/// Initialization
	/// @param inNumMutexes The amount of mutexes to allocate
	/// </summary>
	public void Init(uint inNumMutexes)
	{
		JPH.Assert(mMutexStorage == null);
		JPH.Assert(inNumMutexes > 0 && IsPowerOf2(inNumMutexes));

		mMutexStorage = new MutexStorage[inNumMutexes];
		mNumMutexes = inNumMutexes;
	}

	/// <summary>
	/// Get the number of mutexes that were allocated
	/// </summary>
	public uint GetNumMutexes()
	{
		return mNumMutexes;
	}

	/// <summary>
	/// Convert an object index to a mutex index
	/// </summary>
	public uint32 GetMutexIndex(uint32 inObjectIndex)
	{
		return Hash(inObjectIndex) & (mNumMutexes - 1);
	}

	/// <summary>
	/// Get the mutex belonging to a certain object by index
	/// </summary>
	public ref MutexType GetMutexByObjectIndex(uint32 inObjectIndex)
	{
		return ref mMutexStorage[GetMutexIndex(inObjectIndex)].mMutex;
	}

	/// <summary>
	/// Get a mutex by index in the array
	/// </summary>
	public ref MutexType GetMutexByIndex(uint32 inMutexIndex)
	{
		return ref mMutexStorage[inMutexIndex].mMutex;
	}

	/// <summary>
	/// Lock all mutexes
	/// </summary>
	public void LockAll()
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("LockAll");
#endif

		uint end = mNumMutexes;
		for (uint m = 0; m < end; ++m)
			mMutexStorage[m].mMutex.lock();
	}

	/// <summary>
	/// Unlock all mutexes
	/// </summary>
	public void UnlockAll()
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("UnlockAll");
#endif

		uint end = mNumMutexes;
		for (uint m = 0; m < end; ++m)
			mMutexStorage[m].mMutex.unlock();
	}

	/// <summary>
	/// Align the mutex to a cache line to ensure there is no false sharing (this is platform dependent, we do this to be safe)
	/// </summary>
	private struct MutexStorage
	{
		public MutexType mMutex;
	}

	private MutexStorage[] mMutexStorage = null;
	private uint mNumMutexes = 0;
}
