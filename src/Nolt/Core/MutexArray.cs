// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;

namespace Nolt;

/// <summary>
/// A mutex array protects a number of resources with a limited amount of mutexes.
/// It uses hashing to find the mutex of a particular object.
/// The idea is that if the amount of threads is much smaller than the amount of mutexes
/// that there is a relatively small chance that two different objects map to the same mutex.
/// </summary>
public class MutexArray<MutexType> : IDisposable where MutexType : new()
{
	/// <summary>
	/// Constructor, constructs an empty mutex array that you need to initialize with Init()
	/// </summary>
	public MutexArray() { }

	/// <summary>
	/// Constructor, constructs an array with inNumMutexes entries
	/// </summary>
	public MutexArray(uint inNumMutexes) { Init(inNumMutexes); }

	/// <summary>
	/// Destructor
	/// </summary>
	public void Dispose()
	{
		mMutexStorage = null;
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
		for (uint i = 0; i < inNumMutexes; ++i)
			mMutexStorage[i].mMutex = new MutexType();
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
		// Hash<uint32> hasher;
		return (uint32)(Hash(inObjectIndex) & (mNumMutexes - 1));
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
			{
				object mutex = mMutexStorage![m].mMutex!;
				if (mutex is SharedMutex sharedMutex)
					sharedMutex.EnterWriteLock();
				else
					((System.Threading.Lock)mutex).Enter();
			}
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
			{
				object mutex = mMutexStorage![m].mMutex!;
				if (mutex is SharedMutex sharedMutex)
					sharedMutex.ExitWriteLock();
				else
					((System.Threading.Lock)mutex).Exit();
			}
	}

	/// <summary>
	/// Align the mutex to a cache line to ensure there is no false sharing (this is platform dependent, we do this to be safe)
	/// </summary>
	private struct MutexStorage
	{
		public MutexType mMutex;
	}

	private MutexStorage[]? mMutexStorage = null;
	private uint mNumMutexes = 0;
}
