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
	/// Constructor, constructs an array with numMutexes entries
	/// </summary>
	public MutexArray(uint numMutexes) { Init(numMutexes); }

	/// <summary>
	/// Destructor
	/// </summary>
	public void Dispose() => _mutexStorage = null;

	/// <summary>
	/// Initialization
	/// </summary>
	/// <param name="numMutexes">The amount of mutexes to allocate</param>
	public void Init(uint numMutexes)
	{
		JPH.Assert(_mutexStorage == null);
		JPH.Assert(numMutexes > 0 && IsPowerOf2(numMutexes));

		_mutexStorage = new MutexStorage[numMutexes];
		for (uint i = 0; i < numMutexes; ++i)
			_mutexStorage[i].Mutex = new MutexType();
		_numMutexes = numMutexes;
	}

	/// <summary>
	/// Get the number of mutexes that were allocated
	/// </summary>
	public uint NumMutexes => _numMutexes;

	/// <summary>
	/// Convert an object index to a mutex index
	/// </summary>
	public uint GetMutexIndex(uint objectIndex) =>
		// Hash<uint32> hasher;
		(uint)(Hash(objectIndex) & (_numMutexes - 1));

	/// <summary>
	/// Get the mutex belonging to a certain object by index
	/// </summary>
	public ref MutexType GetMutexByObjectIndex(uint objectIndex) => ref _mutexStorage[GetMutexIndex(objectIndex)].Mutex;

	/// <summary>
	/// Get a mutex by index in the array
	/// </summary>
	public ref MutexType GetMutexByIndex(uint mutexIndex) => ref _mutexStorage[mutexIndex].Mutex;

	/// <summary>
	/// Lock all mutexes
	/// </summary>
	public void LockAll()
	{
		uint end = _numMutexes;
		for (uint m = 0; m < end; ++m)
			{
				object mutex = _mutexStorage![m].Mutex!;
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
		uint end = _numMutexes;
		for (uint m = 0; m < end; ++m)
			{
				object mutex = _mutexStorage![m].Mutex!;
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
		public MutexType Mutex;
	}

	private MutexStorage[]? _mutexStorage = null;
	private uint _numMutexes = 0;
}
