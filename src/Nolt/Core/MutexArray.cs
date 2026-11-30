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
	public MutexArray(uint numMutexes) { Init(numMutexes); }

	/// <summary>
	/// Destructor
	/// </summary>
	public void Dispose() => mMutexStorage = null;

	/// <summary>
	/// Initialization
	/// @param inNumMutexes The amount of mutexes to allocate
	/// </summary>
	public void Init(uint numMutexes)
	{
		JPH.Assert(mMutexStorage == null);
		JPH.Assert(numMutexes > 0 && IsPowerOf2(numMutexes));

		mMutexStorage = new MutexStorage[numMutexes];
		for (uint i = 0; i < numMutexes; ++i)
			mMutexStorage[i].mMutex = new MutexType();
		mNumMutexes = numMutexes;
	}

	/// <summary>
	/// Get the number of mutexes that were allocated
	/// </summary>
	public uint GetNumMutexes() => mNumMutexes;

	/// <summary>
	/// Convert an object index to a mutex index
	/// </summary>
	public uint32 GetMutexIndex(uint32 objectIndex) =>
		// Hash<uint32> hasher;
		(uint32)(Hash(objectIndex) & (mNumMutexes - 1));

	/// <summary>
	/// Get the mutex belonging to a certain object by index
	/// </summary>
	public ref MutexType GetMutexByObjectIndex(uint32 objectIndex) => ref mMutexStorage[GetMutexIndex(objectIndex)].mMutex;

	/// <summary>
	/// Get a mutex by index in the array
	/// </summary>
	public ref MutexType GetMutexByIndex(uint32 mutexIndex) => ref mMutexStorage[mutexIndex].mMutex;

	/// <summary>
	/// Lock all mutexes
	/// </summary>
	public void LockAll()
	{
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
