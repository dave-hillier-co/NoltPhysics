// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Assigns bodies in large islands to multiple groups that can run in parallel
///
/// This basically implements what is described in: High-Performance Physical Simulations on Next-Generation Architecture with Many Cores by Chen et al.
/// See: http://web.eecs.umich.edu/~msmelyan/papers/physsim_onmanycore_itj.pdf section "PARALLELIZATION METHODOLOGY"
///
/// WARNING: This class is an internal part of PhysicsSystem, it has no functions that can be called by users of the library.
/// </summary>
public unsafe class LargeIslandSplitter : IDisposable
{
	// using SplitMask = uint32; (private alias inside a class: uint32 is written at every use)

	public const uint cNumSplits = 4 * 8;
	public const uint cNonParallelSplitIdx = cNumSplits - 1;
	public const uint cLargeIslandTreshold = 128; // If the number of constraints + contacts in an island is larger than this, we will try to split the island

	/// <summary>
	/// Status code for retrieving a batch
	/// </summary>
	public enum EStatus
	{
		WaitingForBatch, // Work is expected to be available later
		BatchRetrieved, // Work is being returned
		AllBatchesDone, // No further work is expected from this
	}

	/// <summary>
	/// Describes a split of constraints and contacts
	/// </summary>
	public struct Split
	{
		public readonly uint GetNumContacts() => mContactBufferEnd - mContactBufferBegin;
		public readonly uint GetNumConstraints() => mConstraintBufferEnd - mConstraintBufferBegin;
		public readonly uint GetNumItems() => GetNumContacts() + GetNumConstraints();

		public uint32 mContactBufferBegin; // Begin of the contact buffer (offset relative to mContactAndConstraintIndices)
		public uint32 mContactBufferEnd; // End of the contact buffer

		public uint32 mConstraintBufferBegin; // Begin of the constraint buffer (offset relative to mContactAndConstraintIndices)
		public uint32 mConstraintBufferEnd; // End of the constraint buffer
	}

	/// <summary>
	/// Structure that describes the resulting splits from the large island splitter
	/// </summary>
	public struct Splits
	{
		public readonly uint GetNumSplits() => mNumSplits;

		public readonly void GetConstraintsInSplit(uint splitIndex, out uint32 constraintsBegin, out uint32 constraintsEnd)
		{
			ref readonly Split split = ref mSplits[(int)splitIndex];
			constraintsBegin = split.mConstraintBufferBegin;
			constraintsEnd = split.mConstraintBufferEnd;
		}

		public readonly void GetContactsInSplit(uint splitIndex, out uint32 contactsBegin, out uint32 contactsEnd)
		{
			ref readonly Split split = ref mSplits[(int)splitIndex];
			contactsBegin = split.mContactBufferBegin;
			contactsEnd = split.mContactBufferEnd;
		}

		/// <summary>
		/// Reset current status so that no work can be picked up from this split
		/// </summary>
		public void ResetStatus() => Volatile.Write(ref mStatus, StatusItemMask);

		/// <summary>
		/// Make the first batch available to other threads
		/// </summary>
		public void StartFirstBatch()
		{
			uint splitIndex = mNumSplits > 0 ? 0 : cNonParallelSplitIdx;
			Volatile.Write(ref mStatus, (uint64)splitIndex << (int)StatusSplitShift);
		}

		/// <summary>
		/// Fetch the next batch to process
		/// </summary>
		public EStatus FetchNextBatch(out uint32 constraintsBegin, out uint32 constraintsEnd, out uint32 contactsBegin, out uint32 contactsEnd, out bool firstIteration)
		{
			constraintsBegin = default;
			constraintsEnd = default;
			contactsBegin = default;
			contactsEnd = default;
			firstIteration = default;

			{
				// First check if we can get a new batch (doing a read to avoid hammering an atomic with an atomic subtract)
				// Note this also avoids overflowing the status counter if we're done but there's still one thread processing items
				uint64 peekStatus = Volatile.Read(ref mStatus);

				// Check for special value that indicates that the splits are still being built
				// (note we do not check for this condition again below as we reset all splits before kicking off jobs that fetch batches of work)
				if (peekStatus == StatusItemMask)
					return EStatus.WaitingForBatch;

				// Next check if all items have been processed. Note that we do this after checking if the job can be started
				// as mNumIterations is not initialized until the split is started.
				if (sGetIteration(peekStatus) >= mNumIterations)
					return EStatus.AllBatchesDone;

				uint item = sGetItem(peekStatus);
				uint peekSplitIndex = sGetSplit(peekStatus);
				if (peekSplitIndex == cNonParallelSplitIdx)
				{
					// Non parallel split needs to be taken as a single batch, only the thread that takes element 0 will do it
					if (item != 0)
						return EStatus.WaitingForBatch;
				}
				else
				{
					// Parallel split is split into batches
					JPH.Assert(peekSplitIndex < mNumSplits);
					ref readonly Split peekSplit = ref mSplits[(int)peekSplitIndex];
					if (item >= peekSplit.GetNumItems())
						return EStatus.WaitingForBatch;
				}
			}

			// Then try to actually get the batch
			uint64 status = Interlocked.Add(ref mStatus, cBatchSize) - cBatchSize;
			int iteration = sGetIteration(status);
			if (iteration >= mNumIterations)
				return EStatus.AllBatchesDone;

			uint splitIndex = sGetSplit(status);
			JPH.Assert(splitIndex < mNumSplits || splitIndex == cNonParallelSplitIdx);
			ref readonly Split split = ref mSplits[(int)splitIndex];
			uint itemBegin = sGetItem(status);
			if (splitIndex == cNonParallelSplitIdx)
			{
				if (itemBegin == 0)
				{
					// Non-parallel split always goes as a single batch
					constraintsBegin = split.mConstraintBufferBegin;
					constraintsEnd = split.mConstraintBufferEnd;
					contactsBegin = split.mContactBufferBegin;
					contactsEnd = split.mContactBufferEnd;
					firstIteration = iteration == 0;
					return EStatus.BatchRetrieved;
				}
				else
				{
					// Otherwise we're done with this split
					return EStatus.WaitingForBatch;
				}
			}

			// Parallel split is split into batches
			uint numConstraints = split.GetNumConstraints();
			uint numContacts = split.GetNumContacts();
			uint numItems = numConstraints + numContacts;
			if (itemBegin >= numItems)
				return EStatus.WaitingForBatch;

			uint itemEnd = numItems < itemBegin + cBatchSize ? numItems : itemBegin + cBatchSize;
			if (itemEnd >= numConstraints)
			{
				if (itemBegin < numConstraints)
				{
					// Partially from constraints and partially from contacts
					constraintsBegin = split.mConstraintBufferBegin + itemBegin;
					constraintsEnd = split.mConstraintBufferEnd;
				}
				else
				{
					// Only contacts
					constraintsBegin = 0;
					constraintsEnd = 0;
				}

				contactsBegin = split.mContactBufferBegin + ((itemBegin < numConstraints ? numConstraints : itemBegin) - numConstraints);
				contactsEnd = split.mContactBufferBegin + (itemEnd - numConstraints);
			}
			else
			{
				// Only constraints
				constraintsBegin = split.mConstraintBufferBegin + itemBegin;
				constraintsEnd = split.mConstraintBufferBegin + itemEnd;

				contactsBegin = 0;
				contactsEnd = 0;
			}

			firstIteration = iteration == 0;
			return EStatus.BatchRetrieved;
		}

		/// <summary>
		/// Mark a batch as processed
		/// </summary>
		public void MarkBatchProcessed(uint numProcessed, out bool lastIteration, out bool finalBatch)
		{
			// We fetched this batch, nobody should change the split and or iteration until we mark the last batch as processed so we can safely get the current status
			uint64 status = Volatile.Read(ref mStatus);
			uint splitIndex = sGetSplit(status);
			JPH.Assert(splitIndex < mNumSplits || splitIndex == cNonParallelSplitIdx);
			ref readonly Split split = ref mSplits[(int)splitIndex];
			uint numItemsInSplit = split.GetNumItems();

			// Determine if this is the last iteration before possibly incrementing it
			int iteration = sGetIteration(status);
			lastIteration = iteration == mNumIterations - 1;

			// Add the number of items we processed to the total number of items processed
			// Note: This needs to happen after we read the status as other threads may update the status after we mark items as processed
			JPH.Assert(numProcessed > 0); // Logic will break if we mark a block of 0 items as processed
			uint totalItemsProcessed = (Interlocked.Add(ref mItemsProcessed, numProcessed) - numProcessed) + numProcessed;

			// Check if we're at the end of the split
			if (totalItemsProcessed >= numItemsInSplit)
			{
				JPH.Assert(totalItemsProcessed == numItemsInSplit); // Should not overflow, that means we're retiring more items than we should process

				// Set items processed back to 0 for the next split/iteration
				Volatile.Write(ref mItemsProcessed, 0);

				// Determine next split
				do
				{
					if (splitIndex == cNonParallelSplitIdx)
					{
						// At start of next iteration
						splitIndex = 0;
						++iteration;
					}
					else
					{
						// At start of next split
						++splitIndex;
					}

					// If we're beyond the end of splits, go to the non-parallel split
					if (splitIndex >= mNumSplits)
						splitIndex = cNonParallelSplitIdx;
				}
				while (iteration < mNumIterations
					&& mSplits[(int)splitIndex].GetNumItems() == 0); // We don't support processing empty splits, skip to the next split in this case

				Volatile.Write(ref mStatus, ((uint64)iteration << (int)StatusIterationShift) | ((uint64)splitIndex << (int)StatusSplitShift));
			}

			// Track if this is the final batch
			finalBatch = iteration >= mNumIterations;
		}

		public enum EIterationStatus : uint64
		{
			StatusIterationMask = 0xffff000000000000,
			StatusIterationShift = 48,
			StatusSplitMask = 0x0000ffff00000000,
			StatusSplitShift = 32,
			StatusItemMask = 0x00000000ffffffff,
		}

		public const uint64 StatusIterationMask = 0xffff000000000000;
		public const uint64 StatusIterationShift = 48;
		public const uint64 StatusSplitMask = 0x0000ffff00000000;
		public const uint64 StatusSplitShift = 32;
		public const uint64 StatusItemMask = 0x00000000ffffffff;

		public static int sGetIteration(uint64 status) => (int)((status & StatusIterationMask) >> (int)StatusIterationShift);

		public static uint sGetSplit(uint64 status) => (uint)((status & StatusSplitMask) >> (int)StatusSplitShift);

		public static uint sGetItem(uint64 status) => (uint)(status & StatusItemMask);

		[System.Runtime.CompilerServices.InlineArray((int)cNumSplits)]
		public struct mSplits_Array
		{
			private Split _element0;
		}
		public mSplits_Array mSplits; // Data per split
		public uint32 mIslandIndex; // Index of the island that was split
		public uint mNumSplits; // Number of splits that were created (excluding the non-parallel split)
		public int mNumIterations; // Number of iterations to do
		public int mNumVelocitySteps; // Number of velocity steps to do (cached for 2nd sub step)
		public int mNumPositionSteps; // Number of position steps to do
		public uint64 mStatus; // Status of the split, see EIterationStatus
		public uint mItemsProcessed; // Number of items that have been marked as processed
	}

	/// <summary>
	/// Default constructor (implicit in C++)
	/// </summary>
	public LargeIslandSplitter()
	{
	}

	/// <summary>
	/// Memberwise copy constructor
	/// </summary>
	public LargeIslandSplitter(LargeIslandSplitter rhs)
	{
		_numActiveBodies = rhs._numActiveBodies;
		_splitMasks = rhs._splitMasks;
		_contactAndConstraintsSplitIdx = rhs._contactAndConstraintsSplitIdx;
		_contactAndConstraintIndices = rhs._contactAndConstraintIndices;
		_contactAndConstraintsSize = rhs._contactAndConstraintsSize;
		_contactAndConstraintsNextFree = rhs._contactAndConstraintsNextFree;
		_numSplitIslands = rhs._numSplitIslands;
		_splitIslands = rhs._splitIslands;
		_nextSplitIsland = rhs._nextSplitIsland;
	}

	/// <summary>
	/// Destructor
	/// </summary>
	public void Dispose()
	{
		JPH.Assert(_splitMasks == null);
		JPH.Assert(_contactAndConstraintsSplitIdx == null);
		JPH.Assert(_contactAndConstraintIndices == null);
		JPH.Assert(_splitIslands == null);
	}

	/// <summary>
	/// Prepare the island splitter by allocating memory
	/// </summary>
	public void Prepare(IslandBuilder islandBuilder, uint32 numActiveBodies, TempAllocator tempAllocator)
	{
		// Count the total number of constraints and contacts that we will be putting in splits
		JPH.Assert(_numSplitIslands == 0);
		JPH.Assert(_contactAndConstraintsSize == 0);
		for (uint32 island = 0; island < islandBuilder.GetNumIslands(); ++island)
		{
			// Get the contacts in this island
			uint32* contactsStart, contactsEnd;
			islandBuilder.GetContactsInIsland(island, out contactsStart, out contactsEnd);
			uint numContactsInIsland = (uint)(contactsEnd - contactsStart);

			// Get the constraints in this island
			uint32* constraintsStart, constraintsEnd;
			islandBuilder.GetConstraintsInIsland(island, out constraintsStart, out constraintsEnd);
			uint numConstraintsInIsland = (uint)(constraintsEnd - constraintsStart);

			uint islandSize = numContactsInIsland + numConstraintsInIsland;
			if (islandSize >= cLargeIslandTreshold)
			{
				_numSplitIslands++;
				_contactAndConstraintsSize += islandSize;
			}
			else
				break; // If this island doesn't have enough constraints, the next islands won't either since they're sorted from big to small
		}

		if (_contactAndConstraintsSize > 0)
		{
			_numActiveBodies = numActiveBodies;

			// Allocate split mask buffer
			_splitMasks = (uint32*)tempAllocator.Allocate(_numActiveBodies * 4);

			// Allocate contact and constraint buffer
			uint contactAndConstraintIndicesSize = _contactAndConstraintsSize * 4;
			_contactAndConstraintsSplitIdx = (uint32*)tempAllocator.Allocate(contactAndConstraintIndicesSize);
			_contactAndConstraintIndices = (uint32*)tempAllocator.Allocate(contactAndConstraintIndicesSize);

			// Allocate island split buffer
			_splitIslands = (Splits*)tempAllocator.Allocate(_numSplitIslands * (uint)Unsafe.SizeOf<Splits>());

			// Prevent any of the splits from being picked up as work
			for (uint i = 0; i < _numSplitIslands; ++i)
				_splitIslands[i].ResetStatus();
		}
	}

	/// <summary>
	/// Assign two bodies to a split. Returns the split index.
	/// </summary>
	public uint AssignSplit(Body body1, Body body2)
	{
		uint32 idx1 = body1.GetIndexInActiveBodiesInternal();
		uint32 idx2 = body2.GetIndexInActiveBodiesInternal();

		// Test if either index is negative
		if (idx1 == Body.cInactiveIndex || !body1.IsDynamic())
		{
			// Body 1 is not active or a kinematic body, so we only need to set 1 body
			JPH.Assert(idx2 < _numActiveBodies);
			ref uint32 mask = ref _splitMasks[idx2];
			uint split = cNonParallelSplitIdx < CountTrailingZeros(~(uint32)mask) ? cNonParallelSplitIdx : CountTrailingZeros(~(uint32)mask);
			mask |= (uint32)(1U << (int)split);
			return split;
		}
		else if (idx2 == Body.cInactiveIndex || !body2.IsDynamic())
		{
			// Body 2 is not active or a kinematic body, so we only need to set 1 body
			JPH.Assert(idx1 < _numActiveBodies);
			ref uint32 mask = ref _splitMasks[idx1];
			uint split = cNonParallelSplitIdx < CountTrailingZeros(~(uint32)mask) ? cNonParallelSplitIdx : CountTrailingZeros(~(uint32)mask);
			mask |= (uint32)(1U << (int)split);
			return split;
		}
		else
		{
			// If both bodies are active, we need to set 2 bodies
			JPH.Assert(idx1 < _numActiveBodies);
			JPH.Assert(idx2 < _numActiveBodies);
			ref uint32 mask1 = ref _splitMasks[idx1];
			ref uint32 mask2 = ref _splitMasks[idx2];
			uint split = cNonParallelSplitIdx < CountTrailingZeros((~(uint32)mask1) & (~(uint32)mask2)) ? cNonParallelSplitIdx : CountTrailingZeros((~(uint32)mask1) & (~(uint32)mask2));
			uint32 mask = (uint32)(1U << (int)split);
			mask1 |= mask;
			mask2 |= mask;
			return split;
		}
	}

	/// <summary>
	/// Force a body to be in a non parallel split. Returns the split index.
	/// </summary>
	public uint AssignToNonParallelSplit(Body body)
	{
		uint32 idx = body.GetIndexInActiveBodiesInternal();
		if (idx != Body.cInactiveIndex)
		{
			JPH.Assert(idx < _numActiveBodies);
			_splitMasks[idx] |= 1U << (int)cNonParallelSplitIdx;
		}

		return cNonParallelSplitIdx;
	}

	/// <summary>
	/// Splits up an island, the created splits will be added to the list of batches and can be fetched with FetchNextBatch. Returns false if the island did not need splitting.
	/// </summary>
	public bool SplitIsland(uint32 islandIndex, IslandBuilder islandBuilder, BodyManager bodyManager, ContactConstraintManager contactManager, Span<Constraint> activeConstraints, ref CalculateSolverSteps stepsCalculator)
	{
		// Get the contacts in this island
		uint32* contactsStart, contactsEnd;
		islandBuilder.GetContactsInIsland(islandIndex, out contactsStart, out contactsEnd);
		uint numContactsInIsland = (uint)(contactsEnd - contactsStart);

		// Get the constraints in this island
		uint32* constraintsStart, constraintsEnd;
		islandBuilder.GetConstraintsInIsland(islandIndex, out constraintsStart, out constraintsEnd);
		uint numConstraintsInIsland = (uint)(constraintsEnd - constraintsStart);

		// Check if it exceeds the threshold
		uint islandSize = numContactsInIsland + numConstraintsInIsland;
		if (islandSize < cLargeIslandTreshold)
			return false;

		// Start measuring after the early out

		// Get bodies in this island
		BodyID* bodiesStart, bodiesEnd;
		islandBuilder.GetBodiesInIsland(islandIndex, out bodiesStart, out bodiesEnd);

		// Reset the split mask for all bodies in this island
		Span<Body> bodies = CollectionsMarshal.AsSpan(bodyManager.GetBodies());
		for (BodyID* b = bodiesStart; b < bodiesEnd; ++b)
			_splitMasks[bodies[(int)b->GetIndex()].GetIndexInActiveBodiesInternal()] = 0;

		// Count the number of contacts and constraints per split
		Span<uint> numContactsInSplit = stackalloc uint[(int)cNumSplits];
		Span<uint> numConstraintsInSplit = stackalloc uint[(int)cNumSplits];

		// Get space to store split indices
		uint offset = Interlocked.Add(ref _contactAndConstraintsNextFree, islandSize) - islandSize;
		uint32* contactSplitIdx = _contactAndConstraintsSplitIdx + offset;
		uint32* constraintSplitIdx = contactSplitIdx + numContactsInIsland;

		// Assign the contacts to a split
		uint32* curContactSplitIdx = contactSplitIdx;
		for (uint32* c = contactsStart; c < contactsEnd; ++c)
		{
			Body body1, body2;
			contactManager.GetAffectedBodies(*c, out body1, out body2);
			uint split = AssignSplit(body1, body2);
			numContactsInSplit[(int)split]++;
			*curContactSplitIdx++ = split;

			if (body1.IsDynamic())
				stepsCalculator.Invoke(body1.GetMotionPropertiesUnchecked());
			if (body2.IsDynamic())
				stepsCalculator.Invoke(body2.GetMotionPropertiesUnchecked());
		}

		// Assign the constraints to a split
		uint32* curConstraintSplitIdx = constraintSplitIdx;
		for (uint32* c = constraintsStart; c < constraintsEnd; ++c)
		{
			Constraint constraint = activeConstraints[(int)*c];
			uint split = constraint.BuildIslandSplits(this);
			numConstraintsInSplit[(int)split]++;
			*curConstraintSplitIdx++ = split;

			stepsCalculator.Invoke(constraint);
		}

		stepsCalculator.Finalize();

		// Start with 0 splits
		Span<uint> splitRemapTable = stackalloc uint[(int)cNumSplits];
		uint newSplitIdx = Interlocked.Add(ref _nextSplitIsland, 1) - 1;
		JPH.Assert(newSplitIdx < _numSplitIslands);
		ref Splits splits = ref _splitIslands[newSplitIdx];
		splits.mIslandIndex = islandIndex;
		splits.mNumSplits = 0;
		splits.mNumIterations = (int)(stepsCalculator.GetNumVelocitySteps() + 1); // Iteration 0 is used for warm starting
		splits.mNumVelocitySteps = (int)stepsCalculator.GetNumVelocitySteps();
		splits.mNumPositionSteps = (int)stepsCalculator.GetNumPositionSteps();
		Volatile.Write(ref splits.mItemsProcessed, 0);

		// Allocate space to store the sorted constraint and contact indices per split
		uint32** constraintBufferCur = stackalloc uint32*[(int)cNumSplits];
		uint32** contactBufferCur = stackalloc uint32*[(int)cNumSplits];
		for (uint s = 0; s < cNumSplits; ++s)
		{
			// If this split doesn't contain enough constraints and contacts, we will combine it with the non parallel split
			if (numConstraintsInSplit[(int)s] + numContactsInSplit[(int)s] < cSplitCombineTreshold
				&& s < cNonParallelSplitIdx) // The non-parallel split cannot merge into itself
			{
				// Remap it
				splitRemapTable[(int)s] = cNonParallelSplitIdx;

				// Add the counts to the non parallel split
				numContactsInSplit[(int)cNonParallelSplitIdx] += numContactsInSplit[(int)s];
				numConstraintsInSplit[(int)cNonParallelSplitIdx] += numConstraintsInSplit[(int)s];
			}
			else
			{
				// This split is valid, map it to the next empty slot
				uint targetSplit;
				if (s < cNonParallelSplitIdx)
					targetSplit = splits.mNumSplits++;
				else
					targetSplit = cNonParallelSplitIdx;
				ref Split split = ref splits.mSplits[(int)targetSplit];
				splitRemapTable[(int)s] = targetSplit;

				// Allocate space for contacts
				split.mContactBufferBegin = offset;
				split.mContactBufferEnd = split.mContactBufferBegin + numContactsInSplit[(int)s];

				// Allocate space for constraints
				split.mConstraintBufferBegin = split.mContactBufferEnd;
				split.mConstraintBufferEnd = split.mConstraintBufferBegin + numConstraintsInSplit[(int)s];

				// Store start for each split
				contactBufferCur[targetSplit] = _contactAndConstraintIndices + split.mContactBufferBegin;
				constraintBufferCur[targetSplit] = _contactAndConstraintIndices + split.mConstraintBufferBegin;

				// Update offset
				offset = split.mConstraintBufferEnd;
			}
		}

		// Split the contacts
		for (uint c = 0; c < numContactsInIsland; ++c)
		{
			uint split = splitRemapTable[(int)contactSplitIdx[c]];
			*contactBufferCur[split]++ = contactsStart[c];
		}

		// Split the constraints
		for (uint c = 0; c < numConstraintsInIsland; ++c)
		{
			uint split = splitRemapTable[(int)constraintSplitIdx[c]];
			*constraintBufferCur[split]++ = constraintsStart[c];
		}

#if JPH_ENABLE_ASSERTS
		for (uint s = 0; s < cNumSplits; ++s)
		{
			// If there are no more splits, process the non-parallel split
			if (s >= splits.mNumSplits)
				s = cNonParallelSplitIdx;

			// Check that we wrote all elements
			ref Split split = ref splits.mSplits[(int)s];
			JPH.Assert(contactBufferCur[s] == _contactAndConstraintIndices + split.mContactBufferEnd);
			JPH.Assert(constraintBufferCur[s] == _contactAndConstraintIndices + split.mConstraintBufferEnd);
		}

#if JPH_DEBUG
		// Validate that the splits are indeed not touching the same body
		for (uint s = 0; s < splits.mNumSplits; ++s)
		{
			List<bool> body_used = new List<bool>();
			body_used.Resize((int)mNumActiveBodies, false);

			// Validate contacts
			uint32 split_contacts_begin, split_contacts_end;
			splits.GetContactsInSplit(s, out split_contacts_begin, out split_contacts_end);
			for (uint32* c = mContactAndConstraintIndices + split_contacts_begin; c < mContactAndConstraintIndices + split_contacts_end; ++c)
			{
				Body body1, body2;
				inContactManager.GetAffectedBodies(*c, out body1, out body2);

				uint32 idx1 = body1.GetIndexInActiveBodiesInternal();
				if (idx1 != Body.cInactiveIndex && body1.IsDynamic())
				{
					JPH.Assert(!body_used[(int)idx1]);
					body_used[(int)idx1] = true;
				}

				uint32 idx2 = body2.GetIndexInActiveBodiesInternal();
				if (idx2 != Body.cInactiveIndex && body2.IsDynamic())
				{
					JPH.Assert(!body_used[(int)idx2]);
					body_used[(int)idx2] = true;
				}
			}
		}
#endif // JPH_DEBUG
#endif // JPH_ENABLE_ASSERTS

		// Allow other threads to pick up this split island now
		splits.StartFirstBatch();
		return true;
	}

	/// <summary>
	/// Fetch the next batch to process, returns a handle in outSplitIslandIndex that must be provided to MarkBatchProcessed when complete
	/// </summary>
	public EStatus FetchNextBatch(out uint splitIslandIndex, out uint32* constraintsBegin, out uint32* constraintsEnd, out uint32* contactsBegin, out uint32* contactsEnd, out bool firstIteration)
	{
		splitIslandIndex = default;
		constraintsBegin = default;
		constraintsEnd = default;
		contactsBegin = default;
		contactsEnd = default;
		firstIteration = default;

		// We can't be done when all islands haven't been submitted yet
		uint numSplitsCreated = Volatile.Read(ref _nextSplitIsland);
		bool allDone = numSplitsCreated == _numSplitIslands;

		// Loop over all split islands to find work
		uint32 constraints_begin, constraints_end, contacts_begin, contacts_end;
		for (Splits* s = _splitIslands; s < _splitIslands + numSplitsCreated; ++s)
			switch (s->FetchNextBatch(out constraints_begin, out constraints_end, out contacts_begin, out contacts_end, out firstIteration))
			{
			case EStatus.AllBatchesDone:
				break;

			case EStatus.WaitingForBatch:
				allDone = false;
				break;

			case EStatus.BatchRetrieved:
				splitIslandIndex = (uint)(s - _splitIslands);
				constraintsBegin = _contactAndConstraintIndices + constraints_begin;
				constraintsEnd = _contactAndConstraintIndices + constraints_end;
				contactsBegin = _contactAndConstraintIndices + contacts_begin;
				contactsEnd = _contactAndConstraintIndices + contacts_end;
				return EStatus.BatchRetrieved;
			}

		return allDone ? EStatus.AllBatchesDone : EStatus.WaitingForBatch;
	}

	/// <summary>
	/// Mark a batch as processed
	/// </summary>
	public void MarkBatchProcessed(uint splitIslandIndex, uint32* constraintsBegin, uint32* constraintsEnd, uint32* contactsBegin, uint32* contactsEnd, out bool lastIteration, out bool finalBatch)
	{
		uint numItemsProcessed = (uint)(constraintsEnd - constraintsBegin) + (uint)(contactsEnd - contactsBegin);

		JPH.Assert(splitIslandIndex < Volatile.Read(ref _nextSplitIsland));
		ref Splits splits = ref _splitIslands[splitIslandIndex];
		splits.MarkBatchProcessed(numItemsProcessed, out lastIteration, out finalBatch);
	}

	/// <summary>
	/// Get the island index of the island that was split for a particular split island index
	/// </summary>
	public uint32 GetIslandIndex(uint splitIslandIndex)
	{
		JPH.Assert(splitIslandIndex < _numSplitIslands);
		return _splitIslands[splitIslandIndex].mIslandIndex;
	}

	/// <summary>
	/// Prepare the island splitter for iterating over the split islands again for position solving. Marks all batches as startable.
	/// </summary>
	public void PrepareForSolvePositions()
	{
		for (Splits* s = _splitIslands, sEnd = _splitIslands + _numSplitIslands; s < sEnd; ++s)
		{
			// Set the number of iterations to the number of position steps
			s->mNumIterations = s->mNumPositionSteps;

			// We can start again from the first batch
			s->StartFirstBatch();
		}
	}

	/// <summary>
	/// Reset the island splitter
	/// </summary>
	public void Reset(TempAllocator tempAllocator)
	{
		// Everything should have been used
		JPH.Assert(Volatile.Read(ref _contactAndConstraintsNextFree) == _contactAndConstraintsSize);
		JPH.Assert(Volatile.Read(ref _nextSplitIsland) == _numSplitIslands);

		// Free split islands
		if (_numSplitIslands > 0)
		{
			tempAllocator.Free(_splitIslands, _numSplitIslands * (uint)Unsafe.SizeOf<Splits>());
			_splitIslands = null;

			_numSplitIslands = 0;
			Volatile.Write(ref _nextSplitIsland, 0);
		}

		// Free contact and constraint buffers
		if (_contactAndConstraintsSize > 0)
		{
			tempAllocator.Free(_contactAndConstraintIndices, _contactAndConstraintsSize * 4);
			_contactAndConstraintIndices = null;

			tempAllocator.Free(_contactAndConstraintsSplitIdx, _contactAndConstraintsSize * 4);
			_contactAndConstraintsSplitIdx = null;

			_contactAndConstraintsSize = 0;
			Volatile.Write(ref _contactAndConstraintsNextFree, 0);
		}

		// Free split masks
		if (_splitMasks != null)
		{
			tempAllocator.Free(_splitMasks, _numActiveBodies * 4);
			_splitMasks = null;

			_numActiveBodies = 0;
		}
	}

	private const uint cSplitCombineTreshold = 32; // If the number of constraints + contacts in a split is lower than this, we will merge this split into the 'non-parallel split'
	private const uint cBatchSize = 16; // Number of items to process in a constraint batch

	private uint32 _numActiveBodies = 0; // Cached number of active bodies

	private uint32* _splitMasks = null; // Bits that indicate for each body in the BodyManager::mActiveBodies list which split they already belong to

	private uint32* _contactAndConstraintsSplitIdx = null; // Buffer to store the split index per constraint or contact
	private uint32* _contactAndConstraintIndices = null; // Buffer to store the ordered constraint indices per split
	private uint _contactAndConstraintsSize = 0; // Total size of mContactAndConstraintsSplitIdx and mContactAndConstraintIndices
	private uint _contactAndConstraintsNextFree = 0; // Next element that is free in both buffers

	private uint _numSplitIslands = 0; // Total number of islands that required splitting
	private Splits* _splitIslands = null; // List of islands that required splitting
	private uint _nextSplitIsland = 0; // Next split island to pick from mSplitIslands
}
