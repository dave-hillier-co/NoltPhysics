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
		public readonly uint GetNumContacts() { return mContactBufferEnd - mContactBufferBegin; }
		public readonly uint GetNumConstraints() { return mConstraintBufferEnd - mConstraintBufferBegin; }
		public readonly uint GetNumItems() { return GetNumContacts() + GetNumConstraints(); }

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
		public readonly uint GetNumSplits()
		{
			return mNumSplits;
		}

		public readonly void GetConstraintsInSplit(uint inSplitIndex, out uint32 outConstraintsBegin, out uint32 outConstraintsEnd)
		{
			ref readonly Split split = ref mSplits[(int)inSplitIndex];
			outConstraintsBegin = split.mConstraintBufferBegin;
			outConstraintsEnd = split.mConstraintBufferEnd;
		}

		public readonly void GetContactsInSplit(uint inSplitIndex, out uint32 outContactsBegin, out uint32 outContactsEnd)
		{
			ref readonly Split split = ref mSplits[(int)inSplitIndex];
			outContactsBegin = split.mContactBufferBegin;
			outContactsEnd = split.mContactBufferEnd;
		}

		/// <summary>
		/// Reset current status so that no work can be picked up from this split
		/// </summary>
		public void ResetStatus()
		{
			Volatile.Write(ref mStatus, StatusItemMask);
		}

		/// <summary>
		/// Make the first batch available to other threads
		/// </summary>
		public void StartFirstBatch()
		{
			uint split_index = mNumSplits > 0 ? 0 : cNonParallelSplitIdx;
			Volatile.Write(ref mStatus, (uint64)split_index << (int)StatusSplitShift);
		}

		/// <summary>
		/// Fetch the next batch to process
		/// </summary>
		public EStatus FetchNextBatch(out uint32 outConstraintsBegin, out uint32 outConstraintsEnd, out uint32 outContactsBegin, out uint32 outContactsEnd, out bool outFirstIteration)
		{
			outConstraintsBegin = default;
			outConstraintsEnd = default;
			outContactsBegin = default;
			outContactsEnd = default;
			outFirstIteration = default;

			// PORT-TODO(other): the status, item, split_index and split locals of the first block share names with locals declared later in this function; C# rejects that, so one set needs renaming at the gate.
			{
				// First check if we can get a new batch (doing a read to avoid hammering an atomic with an atomic subtract)
				// Note this also avoids overflowing the status counter if we're done but there's still one thread processing items
				uint64 status = Volatile.Read(ref mStatus);

				// Check for special value that indicates that the splits are still being built
				// (note we do not check for this condition again below as we reset all splits before kicking off jobs that fetch batches of work)
				if (status == StatusItemMask)
					return EStatus.WaitingForBatch;

				// Next check if all items have been processed. Note that we do this after checking if the job can be started
				// as mNumIterations is not initialized until the split is started.
				if (sGetIteration(status) >= mNumIterations)
					return EStatus.AllBatchesDone;

				uint item = sGetItem(status);
				uint split_index = sGetSplit(status);
				if (split_index == cNonParallelSplitIdx)
				{
					// Non parallel split needs to be taken as a single batch, only the thread that takes element 0 will do it
					if (item != 0)
						return EStatus.WaitingForBatch;
				}
				else
				{
					// Parallel split is split into batches
					JPH.Assert(split_index < mNumSplits);
					ref readonly Split split = ref mSplits[(int)split_index];
					if (item >= split.GetNumItems())
						return EStatus.WaitingForBatch;
				}
			}

			// Then try to actually get the batch
			uint64 status = Interlocked.Add(ref mStatus, cBatchSize) - cBatchSize;
			int iteration = sGetIteration(status);
			if (iteration >= mNumIterations)
				return EStatus.AllBatchesDone;

			uint split_index = sGetSplit(status);
			JPH.Assert(split_index < mNumSplits || split_index == cNonParallelSplitIdx);
			ref readonly Split split = ref mSplits[(int)split_index];
			uint item_begin = sGetItem(status);
			if (split_index == cNonParallelSplitIdx)
			{
				if (item_begin == 0)
				{
					// Non-parallel split always goes as a single batch
					outConstraintsBegin = split.mConstraintBufferBegin;
					outConstraintsEnd = split.mConstraintBufferEnd;
					outContactsBegin = split.mContactBufferBegin;
					outContactsEnd = split.mContactBufferEnd;
					outFirstIteration = iteration == 0;
					return EStatus.BatchRetrieved;
				}
				else
				{
					// Otherwise we're done with this split
					return EStatus.WaitingForBatch;
				}
			}

			// Parallel split is split into batches
			uint num_constraints = split.GetNumConstraints();
			uint num_contacts = split.GetNumContacts();
			uint num_items = num_constraints + num_contacts;
			if (item_begin >= num_items)
				return EStatus.WaitingForBatch;

			uint item_end = num_items < item_begin + cBatchSize ? num_items : item_begin + cBatchSize;
			if (item_end >= num_constraints)
			{
				if (item_begin < num_constraints)
				{
					// Partially from constraints and partially from contacts
					outConstraintsBegin = split.mConstraintBufferBegin + item_begin;
					outConstraintsEnd = split.mConstraintBufferEnd;
				}
				else
				{
					// Only contacts
					outConstraintsBegin = 0;
					outConstraintsEnd = 0;
				}

				outContactsBegin = split.mContactBufferBegin + ((item_begin < num_constraints ? num_constraints : item_begin) - num_constraints);
				outContactsEnd = split.mContactBufferBegin + (item_end - num_constraints);
			}
			else
			{
				// Only constraints
				outConstraintsBegin = split.mConstraintBufferBegin + item_begin;
				outConstraintsEnd = split.mConstraintBufferBegin + item_end;

				outContactsBegin = 0;
				outContactsEnd = 0;
			}

			outFirstIteration = iteration == 0;
			return EStatus.BatchRetrieved;
		}

		/// <summary>
		/// Mark a batch as processed
		/// </summary>
		public void MarkBatchProcessed(uint inNumProcessed, out bool outLastIteration, out bool outFinalBatch)
		{
			// We fetched this batch, nobody should change the split and or iteration until we mark the last batch as processed so we can safely get the current status
			uint64 status = Volatile.Read(ref mStatus);
			uint split_index = sGetSplit(status);
			JPH.Assert(split_index < mNumSplits || split_index == cNonParallelSplitIdx);
			ref readonly Split split = ref mSplits[(int)split_index];
			uint num_items_in_split = split.GetNumItems();

			// Determine if this is the last iteration before possibly incrementing it
			int iteration = sGetIteration(status);
			outLastIteration = iteration == mNumIterations - 1;

			// Add the number of items we processed to the total number of items processed
			// Note: This needs to happen after we read the status as other threads may update the status after we mark items as processed
			JPH.Assert(inNumProcessed > 0); // Logic will break if we mark a block of 0 items as processed
			uint total_items_processed = (Interlocked.Add(ref mItemsProcessed, inNumProcessed) - inNumProcessed) + inNumProcessed;

			// Check if we're at the end of the split
			if (total_items_processed >= num_items_in_split)
			{
				JPH.Assert(total_items_processed == num_items_in_split); // Should not overflow, that means we're retiring more items than we should process

				// Set items processed back to 0 for the next split/iteration
				Volatile.Write(ref mItemsProcessed, 0);

				// Determine next split
				do
				{
					if (split_index == cNonParallelSplitIdx)
					{
						// At start of next iteration
						split_index = 0;
						++iteration;
					}
					else
					{
						// At start of next split
						++split_index;
					}

					// If we're beyond the end of splits, go to the non-parallel split
					if (split_index >= mNumSplits)
						split_index = cNonParallelSplitIdx;
				}
				while (iteration < mNumIterations
					&& mSplits[(int)split_index].GetNumItems() == 0); // We don't support processing empty splits, skip to the next split in this case

				Volatile.Write(ref mStatus, ((uint64)iteration << (int)StatusIterationShift) | ((uint64)split_index << (int)StatusSplitShift));
			}

			// Track if this is the final batch
			outFinalBatch = iteration >= mNumIterations;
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

		public static int sGetIteration(uint64 inStatus)
		{
			return (int)((inStatus & StatusIterationMask) >> (int)StatusIterationShift);
		}

		public static uint sGetSplit(uint64 inStatus)
		{
			return (uint)((inStatus & StatusSplitMask) >> (int)StatusSplitShift);
		}

		public static uint sGetItem(uint64 inStatus)
		{
			return (uint)(inStatus & StatusItemMask);
		}

		[System.Runtime.CompilerServices.InlineArray(cNumSplits)]
		public struct mSplits_Array
		{
			private Split mElement0;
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
	/// Memberwise copy constructor
	/// </summary>
	public LargeIslandSplitter(LargeIslandSplitter inRHS)
	{
		mNumActiveBodies = inRHS.mNumActiveBodies;
		mSplitMasks = inRHS.mSplitMasks;
		mContactAndConstraintsSplitIdx = inRHS.mContactAndConstraintsSplitIdx;
		mContactAndConstraintIndices = inRHS.mContactAndConstraintIndices;
		mContactAndConstraintsSize = inRHS.mContactAndConstraintsSize;
		mContactAndConstraintsNextFree = inRHS.mContactAndConstraintsNextFree;
		mNumSplitIslands = inRHS.mNumSplitIslands;
		mSplitIslands = inRHS.mSplitIslands;
		mNextSplitIsland = inRHS.mNextSplitIsland;
	}

	/// <summary>
	/// Destructor
	/// </summary>
	// PORT-TODO(destructor): the C++ destructor only asserts; Dispose is the IDisposable form and the owner must call it.
	public void Dispose()
	{
		JPH.Assert(mSplitMasks == null);
		JPH.Assert(mContactAndConstraintsSplitIdx == null);
		JPH.Assert(mContactAndConstraintIndices == null);
		JPH.Assert(mSplitIslands == null);
	}

	/// <summary>
	/// Prepare the island splitter by allocating memory
	/// </summary>
	public void Prepare(IslandBuilder inIslandBuilder, uint32 inNumActiveBodies, TempAllocator inTempAllocator)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("Prepare");
#endif

		// Count the total number of constraints and contacts that we will be putting in splits
		JPH.Assert(mNumSplitIslands == 0);
		JPH.Assert(mContactAndConstraintsSize == 0);
		for (uint32 island = 0; island < inIslandBuilder.GetNumIslands(); ++island)
		{
			// Get the contacts in this island
			uint32* contacts_start, contacts_end;
			inIslandBuilder.GetContactsInIsland(island, contacts_start, contacts_end);
			uint num_contacts_in_island = (uint)(contacts_end - contacts_start);

			// Get the constraints in this island
			uint32* constraints_start, constraints_end;
			inIslandBuilder.GetConstraintsInIsland(island, constraints_start, constraints_end);
			uint num_constraints_in_island = (uint)(constraints_end - constraints_start);

			uint island_size = num_contacts_in_island + num_constraints_in_island;
			if (island_size >= cLargeIslandTreshold)
			{
				mNumSplitIslands++;
				mContactAndConstraintsSize += island_size;
			}
			else
				break; // If this island doesn't have enough constraints, the next islands won't either since they're sorted from big to small
		}

		if (mContactAndConstraintsSize > 0)
		{
			mNumActiveBodies = inNumActiveBodies;

			// Allocate split mask buffer
			mSplitMasks = (uint32*)inTempAllocator.Allocate(mNumActiveBodies * 4);

			// Allocate contact and constraint buffer
			uint contact_and_constraint_indices_size = mContactAndConstraintsSize * 4;
			mContactAndConstraintsSplitIdx = (uint32*)inTempAllocator.Allocate(contact_and_constraint_indices_size);
			mContactAndConstraintIndices = (uint32*)inTempAllocator.Allocate(contact_and_constraint_indices_size);

			// Allocate island split buffer
			mSplitIslands = (Splits*)inTempAllocator.Allocate(mNumSplitIslands * (uint)Unsafe.SizeOf<Splits>());

			// Prevent any of the splits from being picked up as work
			for (uint i = 0; i < mNumSplitIslands; ++i)
				mSplitIslands[i].ResetStatus();
		}
	}

	/// <summary>
	/// Assign two bodies to a split. Returns the split index.
	/// </summary>
	public uint AssignSplit(Body inBody1, Body inBody2)
	{
		uint32 idx1 = inBody1.GetIndexInActiveBodiesInternal();
		uint32 idx2 = inBody2.GetIndexInActiveBodiesInternal();

		// Test if either index is negative
		if (idx1 == Body.cInactiveIndex || !inBody1.IsDynamic())
		{
			// Body 1 is not active or a kinematic body, so we only need to set 1 body
			JPH.Assert(idx2 < mNumActiveBodies);
			ref uint32 mask = ref mSplitMasks[idx2];
			uint split = cNonParallelSplitIdx < CountTrailingZeros(~(uint32)mask) ? cNonParallelSplitIdx : CountTrailingZeros(~(uint32)mask);
			mask |= (uint32)(1U << (int)split);
			return split;
		}
		else if (idx2 == Body.cInactiveIndex || !inBody2.IsDynamic())
		{
			// Body 2 is not active or a kinematic body, so we only need to set 1 body
			JPH.Assert(idx1 < mNumActiveBodies);
			ref uint32 mask = ref mSplitMasks[idx1];
			uint split = cNonParallelSplitIdx < CountTrailingZeros(~(uint32)mask) ? cNonParallelSplitIdx : CountTrailingZeros(~(uint32)mask);
			mask |= (uint32)(1U << (int)split);
			return split;
		}
		else
		{
			// If both bodies are active, we need to set 2 bodies
			JPH.Assert(idx1 < mNumActiveBodies);
			JPH.Assert(idx2 < mNumActiveBodies);
			ref uint32 mask1 = ref mSplitMasks[idx1];
			ref uint32 mask2 = ref mSplitMasks[idx2];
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
	public uint AssignToNonParallelSplit(Body inBody)
	{
		uint32 idx = inBody.GetIndexInActiveBodiesInternal();
		if (idx != Body.cInactiveIndex)
		{
			JPH.Assert(idx < mNumActiveBodies);
			mSplitMasks[idx] |= 1U << (int)cNonParallelSplitIdx;
		}

		return cNonParallelSplitIdx;
	}

	/// <summary>
	/// Splits up an island, the created splits will be added to the list of batches and can be fetched with FetchNextBatch. Returns false if the island did not need splitting.
	/// </summary>
	public bool SplitIsland(uint32 inIslandIndex, IslandBuilder inIslandBuilder, BodyManager inBodyManager, ContactConstraintManager inContactManager, Span<Constraint> inActiveConstraints, ref CalculateSolverSteps ioStepsCalculator)
	{
		// Get the contacts in this island
		uint32* contacts_start, contacts_end;
		inIslandBuilder.GetContactsInIsland(inIslandIndex, contacts_start, contacts_end);
		uint num_contacts_in_island = (uint)(contacts_end - contacts_start);

		// Get the constraints in this island
		uint32* constraints_start, constraints_end;
		inIslandBuilder.GetConstraintsInIsland(inIslandIndex, constraints_start, constraints_end);
		uint num_constraints_in_island = (uint)(constraints_end - constraints_start);

		// Check if it exceeds the threshold
		uint island_size = num_contacts_in_island + num_constraints_in_island;
		if (island_size < cLargeIslandTreshold)
			return false;

		// Start measuring after the early out
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("SplitIsland");
#endif

		// Get bodies in this island
		BodyID* bodies_start, bodies_end;
		inIslandBuilder.GetBodiesInIsland(inIslandIndex, bodies_start, bodies_end);

		// Reset the split mask for all bodies in this island
		Span<Body> bodies = CollectionsMarshal.AsSpan(inBodyManager.GetBodies());
		for (BodyID* b = bodies_start; b < bodies_end; ++b)
			mSplitMasks[bodies[(int)b->GetIndex()].GetIndexInActiveBodiesInternal()] = 0;

		// Count the number of contacts and constraints per split
		Span<uint> num_contacts_in_split = stackalloc uint[cNumSplits];
		Span<uint> num_constraints_in_split = stackalloc uint[cNumSplits];

		// Get space to store split indices
		uint offset = Interlocked.Add(ref mContactAndConstraintsNextFree, island_size) - island_size;
		uint32* contact_split_idx = mContactAndConstraintsSplitIdx + offset;
		uint32* constraint_split_idx = contact_split_idx + num_contacts_in_island;

		// Assign the contacts to a split
		uint32* cur_contact_split_idx = contact_split_idx;
		for (uint32* c = contacts_start; c < contacts_end; ++c)
		{
			Body body1, body2;
			inContactManager.GetAffectedBodies(*c, body1, body2);
			uint split = AssignSplit(body1, body2);
			num_contacts_in_split[(int)split]++;
			*cur_contact_split_idx++ = split;

			if (body1.IsDynamic())
				ioStepsCalculator.Invoke(body1.GetMotionPropertiesUnchecked());
			if (body2.IsDynamic())
				ioStepsCalculator.Invoke(body2.GetMotionPropertiesUnchecked());
		}

		// Assign the constraints to a split
		uint32* cur_constraint_split_idx = constraint_split_idx;
		for (uint32* c = constraints_start; c < constraints_end; ++c)
		{
			Constraint constraint = inActiveConstraints[(int)*c];
			uint split = constraint.BuildIslandSplits(this);
			num_constraints_in_split[(int)split]++;
			*cur_constraint_split_idx++ = split;

			ioStepsCalculator.Invoke(constraint);
		}

		ioStepsCalculator.Finalize();

		// Start with 0 splits
		Span<uint> split_remap_table = stackalloc uint[cNumSplits];
		uint new_split_idx = Interlocked.Add(ref mNextSplitIsland, 1) - 1;
		JPH.Assert(new_split_idx < mNumSplitIslands);
		ref Splits splits = ref mSplitIslands[new_split_idx];
		splits.mIslandIndex = inIslandIndex;
		splits.mNumSplits = 0;
		splits.mNumIterations = (int)(ioStepsCalculator.GetNumVelocitySteps() + 1); // Iteration 0 is used for warm starting
		splits.mNumVelocitySteps = (int)ioStepsCalculator.GetNumVelocitySteps();
		splits.mNumPositionSteps = (int)ioStepsCalculator.GetNumPositionSteps();
		Volatile.Write(ref splits.mItemsProcessed, 0);

		// Allocate space to store the sorted constraint and contact indices per split
		uint32** constraint_buffer_cur = stackalloc uint32*[cNumSplits];
		uint32** contact_buffer_cur = stackalloc uint32*[cNumSplits];
		for (uint s = 0; s < cNumSplits; ++s)
		{
			// If this split doesn't contain enough constraints and contacts, we will combine it with the non parallel split
			if (num_constraints_in_split[(int)s] + num_contacts_in_split[(int)s] < cSplitCombineTreshold
				&& s < cNonParallelSplitIdx) // The non-parallel split cannot merge into itself
			{
				// Remap it
				split_remap_table[(int)s] = cNonParallelSplitIdx;

				// Add the counts to the non parallel split
				num_contacts_in_split[(int)cNonParallelSplitIdx] += num_contacts_in_split[(int)s];
				num_constraints_in_split[(int)cNonParallelSplitIdx] += num_constraints_in_split[(int)s];
			}
			else
			{
				// This split is valid, map it to the next empty slot
				uint target_split;
				if (s < cNonParallelSplitIdx)
					target_split = splits.mNumSplits++;
				else
					target_split = cNonParallelSplitIdx;
				ref Split split = ref splits.mSplits[(int)target_split];
				split_remap_table[(int)s] = target_split;

				// Allocate space for contacts
				split.mContactBufferBegin = offset;
				split.mContactBufferEnd = split.mContactBufferBegin + num_contacts_in_split[(int)s];

				// Allocate space for constraints
				split.mConstraintBufferBegin = split.mContactBufferEnd;
				split.mConstraintBufferEnd = split.mConstraintBufferBegin + num_constraints_in_split[(int)s];

				// Store start for each split
				contact_buffer_cur[target_split] = mContactAndConstraintIndices + split.mContactBufferBegin;
				constraint_buffer_cur[target_split] = mContactAndConstraintIndices + split.mConstraintBufferBegin;

				// Update offset
				offset = split.mConstraintBufferEnd;
			}
		}

		// Split the contacts
		for (uint c = 0; c < num_contacts_in_island; ++c)
		{
			uint split = split_remap_table[(int)contact_split_idx[c]];
			*contact_buffer_cur[split]++ = contacts_start[c];
		}

		// Split the constraints
		for (uint c = 0; c < num_constraints_in_island; ++c)
		{
			uint split = split_remap_table[(int)constraint_split_idx[c]];
			*constraint_buffer_cur[split]++ = constraints_start[c];
		}

#if JPH_ENABLE_ASSERTS
		for (uint s = 0; s < cNumSplits; ++s)
		{
			// If there are no more splits, process the non-parallel split
			if (s >= splits.mNumSplits)
				s = cNonParallelSplitIdx;

			// Check that we wrote all elements
			ref Split split = ref splits.mSplits[(int)s];
			JPH.Assert(contact_buffer_cur[s] == mContactAndConstraintIndices + split.mContactBufferEnd);
			JPH.Assert(constraint_buffer_cur[s] == mContactAndConstraintIndices + split.mConstraintBufferEnd);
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
				inContactManager.GetAffectedBodies(*c, body1, body2);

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
	public EStatus FetchNextBatch(out uint outSplitIslandIndex, out uint32* outConstraintsBegin, out uint32* outConstraintsEnd, out uint32* outContactsBegin, out uint32* outContactsEnd, out bool outFirstIteration)
	{
		outSplitIslandIndex = default;
		outConstraintsBegin = default;
		outConstraintsEnd = default;
		outContactsBegin = default;
		outContactsEnd = default;
		outFirstIteration = default;

		// We can't be done when all islands haven't been submitted yet
		uint num_splits_created = Volatile.Read(ref mNextSplitIsland);
		bool all_done = num_splits_created == mNumSplitIslands;

		// Loop over all split islands to find work
		uint32 constraints_begin, constraints_end, contacts_begin, contacts_end;
		for (Splits* s = mSplitIslands; s < mSplitIslands + num_splits_created; ++s)
			switch (s->FetchNextBatch(out constraints_begin, out constraints_end, out contacts_begin, out contacts_end, out outFirstIteration))
			{
			case EStatus.AllBatchesDone:
				break;

			case EStatus.WaitingForBatch:
				all_done = false;
				break;

			case EStatus.BatchRetrieved:
				outSplitIslandIndex = (uint)(s - mSplitIslands);
				outConstraintsBegin = mContactAndConstraintIndices + constraints_begin;
				outConstraintsEnd = mContactAndConstraintIndices + constraints_end;
				outContactsBegin = mContactAndConstraintIndices + contacts_begin;
				outContactsEnd = mContactAndConstraintIndices + contacts_end;
				return EStatus.BatchRetrieved;
			}

		return all_done ? EStatus.AllBatchesDone : EStatus.WaitingForBatch;
	}

	/// <summary>
	/// Mark a batch as processed
	/// </summary>
	// PORT-TODO(type): the begin/end pointer pairs are kept as pointers; the span rule would collapse each pair into one span and change the signature, which the callers in other units must agree with.
	public void MarkBatchProcessed(uint inSplitIslandIndex, uint32* inConstraintsBegin, uint32* inConstraintsEnd, uint32* inContactsBegin, uint32* inContactsEnd, out bool outLastIteration, out bool outFinalBatch)
	{
		uint num_items_processed = (uint)(inConstraintsEnd - inConstraintsBegin) + (uint)(inContactsEnd - inContactsBegin);

		JPH.Assert(inSplitIslandIndex < Volatile.Read(ref mNextSplitIsland));
		ref Splits splits = ref mSplitIslands[inSplitIslandIndex];
		splits.MarkBatchProcessed(num_items_processed, out outLastIteration, out outFinalBatch);
	}

	/// <summary>
	/// Get the island index of the island that was split for a particular split island index
	/// </summary>
	public uint32 GetIslandIndex(uint inSplitIslandIndex)
	{
		JPH.Assert(inSplitIslandIndex < mNumSplitIslands);
		return mSplitIslands[inSplitIslandIndex].mIslandIndex;
	}

	/// <summary>
	/// Prepare the island splitter for iterating over the split islands again for position solving. Marks all batches as startable.
	/// </summary>
	public void PrepareForSolvePositions()
	{
		for (Splits* s = mSplitIslands, s_end = mSplitIslands + mNumSplitIslands; s < s_end; ++s)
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
	public void Reset(TempAllocator inTempAllocator)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("Reset");
#endif

		// Everything should have been used
		JPH.Assert(Volatile.Read(ref mContactAndConstraintsNextFree) == mContactAndConstraintsSize);
		JPH.Assert(Volatile.Read(ref mNextSplitIsland) == mNumSplitIslands);

		// Free split islands
		if (mNumSplitIslands > 0)
		{
			inTempAllocator.Free(mSplitIslands, mNumSplitIslands * (uint)Unsafe.SizeOf<Splits>());
			mSplitIslands = null;

			mNumSplitIslands = 0;
			Volatile.Write(ref mNextSplitIsland, 0);
		}

		// Free contact and constraint buffers
		if (mContactAndConstraintsSize > 0)
		{
			inTempAllocator.Free(mContactAndConstraintIndices, mContactAndConstraintsSize * 4);
			mContactAndConstraintIndices = null;

			inTempAllocator.Free(mContactAndConstraintsSplitIdx, mContactAndConstraintsSize * 4);
			mContactAndConstraintsSplitIdx = null;

			mContactAndConstraintsSize = 0;
			Volatile.Write(ref mContactAndConstraintsNextFree, 0);
		}

		// Free split masks
		if (mSplitMasks != null)
		{
			inTempAllocator.Free(mSplitMasks, mNumActiveBodies * 4);
			mSplitMasks = null;

			mNumActiveBodies = 0;
		}
	}

	private const uint cSplitCombineTreshold = 32; // If the number of constraints + contacts in a split is lower than this, we will merge this split into the 'non-parallel split'
	private const uint cBatchSize = 16; // Number of items to process in a constraint batch

	private uint32 mNumActiveBodies = 0; // Cached number of active bodies

	private uint32* mSplitMasks = null; // Bits that indicate for each body in the BodyManager::mActiveBodies list which split they already belong to

	private uint32* mContactAndConstraintsSplitIdx = null; // Buffer to store the split index per constraint or contact
	private uint32* mContactAndConstraintIndices = null; // Buffer to store the ordered constraint indices per split
	private uint mContactAndConstraintsSize = 0; // Total size of mContactAndConstraintsSplitIdx and mContactAndConstraintIndices
	private uint mContactAndConstraintsNextFree = 0; // Next element that is free in both buffers

	private uint mNumSplitIslands = 0; // Total number of islands that required splitting
	private Splits* mSplitIslands = null; // List of islands that required splitting
	private uint mNextSplitIsland = 0; // Next split island to pick from mSplitIslands
}
