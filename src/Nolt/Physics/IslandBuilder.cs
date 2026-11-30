// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

//#define JPH_VALIDATE_ISLAND_BUILDER

/// <summary>
/// Keeps track of connected bodies and builds islands for multithreaded velocity/position update
/// </summary>
public unsafe class IslandBuilder : IDisposable
{
	/// <summary>
	/// Destructor
	/// </summary>
	public void Dispose()
	{
		JPH.Assert(mConstraintLinks == null);
		JPH.Assert(mContactLinks == null);
		JPH.Assert(mBodyIslands == null);
		JPH.Assert(mBodyIslandEnds == null);
		JPH.Assert(mConstraintIslands == null);
		JPH.Assert(mConstraintIslandEnds == null);
		JPH.Assert(mContactIslands == null);
		JPH.Assert(mContactIslandEnds == null);
		JPH.Assert(mIslandsSorted == null);
	}

	/// <summary>
	/// Initialize the island builder with the maximum amount of bodies that could be active
	/// </summary>
	public void Init(uint32 maxActiveBodies)
	{
		mMaxActiveBodies = maxActiveBodies;

		// Link each body to itself, BuildBodyIslands() will restore this so that we don't need to do this each step
		JPH.Assert(mBodyLinks == null);
		mBodyLinks = new BodyLink[mMaxActiveBodies];
		for (uint32 i = 0; i < mMaxActiveBodies; ++i)
			Volatile.Write(ref mBodyLinks[i].mLinkedTo, i);
	}

	/// <summary>
	/// Prepare for simulation step by allocating space for the contact constraints
	/// </summary>
	public unsafe void PrepareContactConstraints(uint32 maxContacts, TempAllocator tempAllocator)
	{
		// Need to call Init first
		JPH.Assert(mBodyLinks != null);

		// Check that the builder has been reset
		JPH.Assert(mNumContacts == 0);
		JPH.Assert(mNumIslands == 0);

		// Create contact link buffer, not initialized so each contact needs to be explicitly set
		JPH.Assert(mContactLinks == null);
		mContactLinks = (uint32*)tempAllocator.Allocate(maxContacts * 4);
		mMaxContacts = maxContacts;

	}

	/// <summary>
	/// Prepare for simulation step by allocating space for the non-contact constraints
	/// </summary>
	public unsafe void PrepareNonContactConstraints(uint32 numConstraints, TempAllocator tempAllocator)
	{
		// Need to call Init first
		JPH.Assert(mBodyLinks != null);

		// Check that the builder has been reset
		JPH.Assert(mNumConstraints == 0);
		JPH.Assert(mNumIslands == 0);

		// Store number of constraints
		mNumConstraints = numConstraints;

		// Create constraint link buffer, not initialized so each constraint needs to be explicitly set
		JPH.Assert(mConstraintLinks == null);
		mConstraintLinks = (uint32*)tempAllocator.Allocate(numConstraints * 4);
	}

	/// <summary>
	/// Link two bodies by their index in the BodyManager::mActiveBodies list to form islands
	/// </summary>
	public void LinkBodies(uint32 first, uint32 second)
	{
		// Both need to be active, we don't want to create an island with static objects
		if (first >= mMaxActiveBodies || second >= mMaxActiveBodies)
			return;


		// Start the algorithm with the two bodies
		uint32 first_link_to = first;
		uint32 second_link_to = second;

		for (;;)
		{
			// Follow the chain until we get to the body with lowest index
			// If the swap compare below fails, we'll keep searching from the lowest index for the new lowest index
			first_link_to = GetLowestBodyIndex(first_link_to);
			second_link_to = GetLowestBodyIndex(second_link_to);

			// If the targets are the same, the bodies are already connected
			if (first_link_to != second_link_to)
			{
				// We always link the highest to the lowest
				if (first_link_to < second_link_to)
				{
					// Attempt to link the second to the first
					// Since we found this body to be at the end of the chain it must point to itself, and if it
					// doesn't it has been reparented and we need to retry the algorithm
					if (!PortAtomic.CompareExchange(ref mBodyLinks[second_link_to].mLinkedTo, ref second_link_to, first_link_to))
						continue;
				}
				else
				{
					// Attempt to link the first to the second
					// Since we found this body to be at the end of the chain it must point to itself, and if it
					// doesn't it has been reparented and we need to retry the algorithm
					if (!PortAtomic.CompareExchange(ref mBodyLinks[first_link_to].mLinkedTo, ref first_link_to, second_link_to))
						continue;
				}
			}

			// Linking succeeded!
			// Chains of bodies can become really long, resulting in an O(N) loop to find the lowest body index
			// to prevent this we attempt to update the link of the bodies that were passed in to directly point
			// to the lowest index that we found. If the value became lower than our lowest link, some other
			// thread must have relinked these bodies in the mean time so we won't update the value.
			uint32 lowest_link_to = second_link_to < first_link_to ? second_link_to : first_link_to;
			PortAtomic.Min(ref mBodyLinks[first].mLinkedTo, lowest_link_to);
			PortAtomic.Min(ref mBodyLinks[second].mLinkedTo, lowest_link_to);
			break;
		}
	}

	/// <summary>
	/// Link a constraint to a body by their index in the BodyManager::mActiveBodies
	/// </summary>
	public unsafe void LinkConstraint(uint32 constraintIndex, uint32 indexInActiveBodyList)
	{
		JPH.Assert(constraintIndex < mNumConstraints);
		JPH.Assert(indexInActiveBodyList != MotionProperties.cInactiveIndex); // Body should be active

		mConstraintLinks[constraintIndex] = indexInActiveBodyList;
	}

	/// <summary>
	/// Link a contact to a body by their index in the BodyManager::mActiveBodies
	/// </summary>
	public unsafe void LinkContact(uint32 contactIndex, uint32 indexInActiveBodyList)
	{
		JPH.Assert(contactIndex < mMaxContacts);
		JPH.Assert(indexInActiveBodyList != MotionProperties.cInactiveIndex); // Body should be active

		mContactLinks[contactIndex] = indexInActiveBodyList;
	}

	/// <summary>
	/// Finalize the islands after all bodies have been Link()-ed
	/// </summary>
	public unsafe void Finalize(ReadOnlySpan<BodyID> activeBodies, uint32 numContacts, TempAllocator tempAllocator)
	{
		mNumContacts = numContacts;

		BuildBodyIslands(activeBodies, tempAllocator);
		BuildConstraintIslands(new ReadOnlySpan<uint32>(mConstraintLinks, (int)mNumConstraints), ref mConstraintIslands, ref mConstraintIslandEnds, tempAllocator);
		BuildConstraintIslands(new ReadOnlySpan<uint32>(mContactLinks, (int)mNumContacts), ref mContactIslands, ref mContactIslandEnds, tempAllocator);
		SortIslands(tempAllocator);

		mNumPositionSteps = (uint8*)tempAllocator.Allocate(mNumIslands * 1);

	}

	/// <summary>
	/// Get the amount of islands formed
	/// </summary>
	public uint32 GetNumIslands() => mNumIslands;

	/// <summary>
	/// Get iterator for a particular island, return false if there are no constraints
	/// </summary>
	public unsafe void GetBodiesInIsland(uint32 islandIndex, out BodyID* bodiesBegin, out BodyID* bodiesEnd)
	{
		JPH.Assert(islandIndex < mNumIslands);
		uint32 sorted_index = mIslandsSorted != null ? mIslandsSorted[islandIndex] : islandIndex;
		bodiesBegin = sorted_index > 0 ? mBodyIslands + mBodyIslandEnds[sorted_index - 1] : mBodyIslands;
		bodiesEnd = mBodyIslands + mBodyIslandEnds[sorted_index];
	}

	public unsafe bool GetConstraintsInIsland(uint32 islandIndex, out uint32* constraintsBegin, out uint32* constraintsEnd)
	{
		JPH.Assert(islandIndex < mNumIslands);
		if (mNumConstraints == 0)
		{
			constraintsBegin = null;
			constraintsEnd = null;
			return false;
		}
		else
		{
			uint32 sorted_index = mIslandsSorted[islandIndex];
			constraintsBegin = sorted_index > 0 ? mConstraintIslands + mConstraintIslandEnds[sorted_index - 1] : mConstraintIslands;
			constraintsEnd = mConstraintIslands + mConstraintIslandEnds[sorted_index];
			return constraintsBegin != constraintsEnd;
		}
	}

	public unsafe bool GetContactsInIsland(uint32 islandIndex, out uint32* contactsBegin, out uint32* contactsEnd)
	{
		JPH.Assert(islandIndex < mNumIslands);
		if (mNumContacts == 0)
		{
			contactsBegin = null;
			contactsEnd = null;
			return false;
		}
		else
		{
			uint32 sorted_index = mIslandsSorted[islandIndex];
			contactsBegin = sorted_index > 0 ? mContactIslands + mContactIslandEnds[sorted_index - 1] : mContactIslands;
			contactsEnd = mContactIslands + mContactIslandEnds[sorted_index];
			return contactsBegin != contactsEnd;
		}
	}

	/// <summary>
	/// The number of position iterations for each island
	/// </summary>
	public unsafe void SetNumPositionSteps(uint32 islandIndex, uint numPositionSteps) { JPH.Assert(islandIndex < mNumIslands); JPH.Assert(numPositionSteps < 256); mNumPositionSteps[islandIndex] = (uint8)numPositionSteps; }

	public unsafe uint GetNumPositionSteps(uint32 islandIndex) { JPH.Assert(islandIndex < mNumIslands); return mNumPositionSteps[islandIndex]; }


	/// <summary>
	/// After you're done calling the three functions above, call this function to free associated data
	/// </summary>
	public unsafe void ResetIslands(TempAllocator tempAllocator)
	{

		tempAllocator.Free(mNumPositionSteps, mNumIslands * 1);
		mNumPositionSteps = null;

		if (mIslandsSorted != null)
		{
			tempAllocator.Free(mIslandsSorted, mNumIslands * 4);
			mIslandsSorted = null;
		}

		if (mContactIslands != null)
		{
			tempAllocator.Free(mContactIslandEnds, (mNumIslands + 1) * 4);
			mContactIslandEnds = null;
			tempAllocator.Free(mContactIslands, mNumContacts * 4);
			mContactIslands = null;
		}

		if (mConstraintIslands != null)
		{
			tempAllocator.Free(mConstraintIslandEnds, (mNumIslands + 1) * 4);
			mConstraintIslandEnds = null;
			tempAllocator.Free(mConstraintIslands, mNumConstraints * 4);
			mConstraintIslands = null;
		}

		tempAllocator.Free(mBodyIslandEnds, (mNumActiveBodies + 1) * 4);
		mBodyIslandEnds = null;
		tempAllocator.Free(mBodyIslands, mNumActiveBodies * (uint)Unsafe.SizeOf<BodyID>());
		mBodyIslands = null;

		tempAllocator.Free(mConstraintLinks, mNumConstraints * 4);
		mConstraintLinks = null;


		tempAllocator.Free(mContactLinks, mMaxContacts * 4);
		mContactLinks = null;

		mNumActiveBodies = 0;
		mNumConstraints = 0;
		mMaxContacts = 0;
		mNumContacts = 0;
		mNumIslands = 0;
	}

	/// <summary>
	/// Returns the index of the lowest body in the group
	/// </summary>
	private uint32 GetLowestBodyIndex(uint32 activeBodyIndex)
	{
		uint32 index = activeBodyIndex;
		for (;;)
		{
			uint32 link_to = Volatile.Read(ref mBodyLinks[index].mLinkedTo);
			if (link_to == index)
				break;
			index = link_to;
		}
		return index;
	}


	// Helper functions to build various islands
	private unsafe void BuildBodyIslands(ReadOnlySpan<BodyID> activeBodies, TempAllocator tempAllocator)
	{
		// Store the amount of active bodies
		mNumActiveBodies = (uint32)activeBodies.Length;

		// Create output arrays for body ID's, don't call constructors
		JPH.Assert(mBodyIslands == null);
		mBodyIslands = (BodyID*)tempAllocator.Allocate((uint32)activeBodies.Length * (uint)Unsafe.SizeOf<BodyID>());

		// Create output array for start index of each island. At this point we don't know how many islands there will be, but we know it cannot be more than inNumActiveBodies.
		// Note: We allocate 1 extra entry because we always increment the count of the next island.
		uint32* body_island_starts = (uint32*)tempAllocator.Allocate(((uint32)activeBodies.Length + 1) * 4);

		// First island always starts at 0
		body_island_starts[0] = 0;

		// Calculate island index for all bodies
		JPH.Assert(mNumIslands == 0);
		for (uint32 i = 0; i < (uint32)activeBodies.Length; ++i)
		{
			ref BodyLink link = ref mBodyLinks[i];
			uint32 s = Volatile.Read(ref link.mLinkedTo);
			if (s != i)
			{
				// Links to another body, take island index from other body (this must have been filled in already since we're looping from low to high)
				JPH.Assert(s < (uint32)i);
				uint32 island_index = mBodyLinks[s].mIslandIndex;
				link.mIslandIndex = island_index;

				// Increment the start of the next island
				body_island_starts[island_index + 1]++;
			}
			else
			{
				// Does not link to other body, this is the start of a new island
				link.mIslandIndex = mNumIslands;
				++mNumIslands;

				// Set the start of the next island to 1
				body_island_starts[mNumIslands] = 1;
			}
		}


		// Make the start array absolute (so far we only counted)
		for (uint32 island = 1; island < mNumIslands; ++island)
			body_island_starts[island] += body_island_starts[island - 1];

		// Convert the to a linear list grouped by island
		for (uint32 i = 0; i < (uint32)activeBodies.Length; ++i)
		{
			ref BodyLink link = ref mBodyLinks[i];

			// Copy the body to the correct location in the array and increment it
			ref uint32 start = ref body_island_starts[link.mIslandIndex];
			mBodyIslands[start] = activeBodies[(int)i];
			start++;

			// Reset linked to field for the next update
			Volatile.Write(ref link.mLinkedTo, i);
		}

		// We should now have a full array
		JPH.Assert(mNumIslands == 0 || body_island_starts[mNumIslands - 1] == (uint32)activeBodies.Length);

		// We've incremented all body indices so that they now point at the end instead of the starts
		JPH.Assert(mBodyIslandEnds == null);
		mBodyIslandEnds = body_island_starts;
	}

	private unsafe void BuildConstraintIslands(ReadOnlySpan<uint32> constraintToBody, ref uint32* outConstraints, ref uint32* constraintsEnd, TempAllocator tempAllocator)
	{
		// Check if there's anything to do
		if (constraintToBody.Length == 0)
			return;

		// Create output arrays for constraints
		// Note: For the end indices we allocate 1 extra entry so we don't have to do an if in the inner loop
		uint32* constraints = (uint32*)tempAllocator.Allocate((uint32)constraintToBody.Length * 4);
		uint32* constraint_ends = (uint32*)tempAllocator.Allocate((mNumIslands + 1) * 4);

		// Reset sizes
		for (uint32 island = 0; island <= mNumIslands; ++island)
			constraint_ends[island] = 0;

		// Loop over array and increment start relative position for the next island
		for (uint32 constraint = 0; constraint < (uint32)constraintToBody.Length; ++constraint)
		{
			uint32 body_idx = constraintToBody[(int)constraint];
			uint32 next_island_idx = mBodyLinks[body_idx].mIslandIndex + 1;
			JPH.Assert(next_island_idx <= mNumIslands);
			constraint_ends[next_island_idx]++;
		}

		// Make start positions absolute
		for (uint32 island = 1; island < mNumIslands; ++island)
			constraint_ends[island] += constraint_ends[island - 1];

		// Loop over array and collect constraints
		for (uint32 constraint = 0; constraint < (uint32)constraintToBody.Length; ++constraint)
		{
			uint32 body_idx = constraintToBody[(int)constraint];
			uint32 island_idx = mBodyLinks[body_idx].mIslandIndex;
			constraints[constraint_ends[island_idx]++] = constraint;
		}

		JPH.Assert(outConstraints == null);
		outConstraints = constraints;
		JPH.Assert(constraintsEnd == null);
		constraintsEnd = constraint_ends;
	}

	/// <summary>
	/// Sorts the islands so that the islands with most constraints go first
	/// </summary>
	private unsafe void SortIslands(TempAllocator tempAllocator)
	{
		if (mNumContacts > 0 || mNumConstraints > 0)
		{
			// Allocate mapping table
			JPH.Assert(mIslandsSorted == null);
			mIslandsSorted = (uint32*)tempAllocator.Allocate(mNumIslands * 4);

			// Initialize index
			for (uint32 island = 0; island < mNumIslands; ++island)
				mIslandsSorted[island] = island;

			// Determine the sum of contact constraints / constraints per island
			uint32* num_constraints = (uint32*)tempAllocator.Allocate(mNumIslands * 4);
			if (mNumContacts > 0 && mNumConstraints > 0)
			{
				num_constraints[0] = mConstraintIslandEnds[0] + mContactIslandEnds[0];
				for (uint32 island = 1; island < mNumIslands; ++island)
					num_constraints[island] = mConstraintIslandEnds[island] - mConstraintIslandEnds[island - 1]
											+ mContactIslandEnds[island] - mContactIslandEnds[island - 1];
			}
			else if (mNumContacts > 0)
			{
				num_constraints[0] = mContactIslandEnds[0];
				for (uint32 island = 1; island < mNumIslands; ++island)
					num_constraints[island] = mContactIslandEnds[island] - mContactIslandEnds[island - 1];
			}
			else
			{
				num_constraints[0] = mConstraintIslandEnds[0];
				for (uint32 island = 1; island < mNumIslands; ++island)
					num_constraints[island] = mConstraintIslandEnds[island] - mConstraintIslandEnds[island - 1];
			}

			// Sort so the biggest islands go first, this means that the jobs that take longest will be running
			// first which improves the chance that all jobs finish at the same time.
			QuickSort(new Span<uint32>(mIslandsSorted, (int)mNumIslands), 0, (int)mNumIslands, new IslandsSorted_Less(num_constraints));

			tempAllocator.Free(num_constraints, mNumIslands * 4);
		}
	}

	/// <summary>
	/// Intermediate data structure that for each body keeps track what the lowest index of the body is that it is connected to
	/// </summary>
	private struct BodyLink
	{
		/// <summary>
		/// An index in mBodyLinks pointing to another body in this island with a lower index than this body
		/// </summary>
		public uint32 mLinkedTo;

		/// <summary>
		/// The island index of this body (filled in during Finalize)
		/// </summary>
		public uint32 mIslandIndex;
	}

	// Intermediate data
	/// <summary>
	/// Maps bodies to the first body in the island
	/// </summary>
	private BodyLink[] mBodyLinks = null;

	/// <summary>
	/// Maps constraint index to body index (which maps to island index)
	/// </summary>
	private uint32* mConstraintLinks = null;

	/// <summary>
	/// Maps contact constraint index to body index (which maps to island index)
	/// </summary>
	private uint32* mContactLinks = null;

	// Final data
	/// <summary>
	/// Bodies ordered by island
	/// </summary>
	private BodyID* mBodyIslands = null;

	/// <summary>
	/// End index of each body island
	/// </summary>
	private uint32* mBodyIslandEnds = null;

	/// <summary>
	/// Constraints ordered by island
	/// </summary>
	private uint32* mConstraintIslands = null;

	/// <summary>
	/// End index of each constraint island
	/// </summary>
	private uint32* mConstraintIslandEnds = null;

	/// <summary>
	/// Contacts ordered by island
	/// </summary>
	private uint32* mContactIslands = null;

	/// <summary>
	/// End index of each contact island
	/// </summary>
	private uint32* mContactIslandEnds = null;

	/// <summary>
	/// A list of island indices in order of most constraints first
	/// </summary>
	private uint32* mIslandsSorted = null;

	/// <summary>
	/// Number of position steps for each island
	/// </summary>
	private uint8* mNumPositionSteps = null;


	// Counters
	/// <summary>
	/// Maximum size of the active bodies list (see BodyManager::mActiveBodies)
	/// </summary>
	private uint32 mMaxActiveBodies;

	/// <summary>
	/// Number of active bodies passed to
	/// </summary>
	private uint32 mNumActiveBodies = 0;

	/// <summary>
	/// Size of the constraint list (see ConstraintManager::mConstraints)
	/// </summary>
	private uint32 mNumConstraints = 0;

	/// <summary>
	/// Maximum amount of contacts supported
	/// </summary>
	private uint32 mMaxContacts = 0;

	/// <summary>
	/// Size of the contacts list (see ContactConstraintManager::mNumConstraints)
	/// </summary>
	private uint32 mNumContacts = 0;

	/// <summary>
	/// Final number of islands
	/// </summary>
	private uint32 mNumIslands = 0;


	// The lambda that sorts islands, biggest first, as a struct so that QuickSort is compiled for it (see ILess)
	private readonly unsafe struct IslandsSorted_Less : ILess<uint32>
	{
		private readonly uint32* mNumConstraints;
		public IslandsSorted_Less(uint32* numConstraints) { mNumConstraints = numConstraints; }

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(uint32 lhs, uint32 rhs) => mNumConstraints[lhs] > mNumConstraints[rhs];
	}
}
