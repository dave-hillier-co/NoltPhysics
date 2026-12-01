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
		JPH.Assert(_constraintLinks == null);
		JPH.Assert(_contactLinks == null);
		JPH.Assert(_bodyIslands == null);
		JPH.Assert(_bodyIslandEnds == null);
		JPH.Assert(_constraintIslands == null);
		JPH.Assert(_constraintIslandEnds == null);
		JPH.Assert(_contactIslands == null);
		JPH.Assert(_contactIslandEnds == null);
		JPH.Assert(_islandsSorted == null);
	}

	/// <summary>
	/// Initialize the island builder with the maximum amount of bodies that could be active
	/// </summary>
	public void Init(uint maxActiveBodies)
	{
		_maxActiveBodies = maxActiveBodies;

		// Link each body to itself, BuildBodyIslands() will restore this so that we don't need to do this each step
		JPH.Assert(_bodyLinks == null);
		_bodyLinks = new BodyLink[_maxActiveBodies];
		for (uint i = 0; i < _maxActiveBodies; ++i)
			_bodyLinks[i].LinkedTo = i; // Port: the source stores with memory_order_relaxed, a plain aligned store in .NET (Volatile.Write is a release store)
	}

	/// <summary>
	/// Prepare for simulation step by allocating space for the contact constraints
	/// </summary>
	public unsafe void PrepareContactConstraints(uint maxContacts, TempAllocator tempAllocator)
	{
		// Need to call Init first
		JPH.Assert(_bodyLinks != null);

		// Check that the builder has been reset
		JPH.Assert(_numContacts == 0);
		JPH.Assert(_numIslands == 0);

		// Create contact link buffer, not initialized so each contact needs to be explicitly set
		JPH.Assert(_contactLinks == null);
		_contactLinks = (uint*)tempAllocator.Allocate(maxContacts * 4);
		_maxContacts = maxContacts;

	}

	/// <summary>
	/// Prepare for simulation step by allocating space for the non-contact constraints
	/// </summary>
	public unsafe void PrepareNonContactConstraints(uint numConstraints, TempAllocator tempAllocator)
	{
		// Need to call Init first
		JPH.Assert(_bodyLinks != null);

		// Check that the builder has been reset
		JPH.Assert(_numConstraints == 0);
		JPH.Assert(_numIslands == 0);

		// Store number of constraints
		_numConstraints = numConstraints;

		// Create constraint link buffer, not initialized so each constraint needs to be explicitly set
		JPH.Assert(_constraintLinks == null);
		_constraintLinks = (uint*)tempAllocator.Allocate(numConstraints * 4);
	}

	/// <summary>
	/// Link two bodies by their index in the BodyManager::mActiveBodies list to form islands
	/// </summary>
	public void LinkBodies(uint first, uint second)
	{
		// Both need to be active, we don't want to create an island with static objects
		if (first >= _maxActiveBodies || second >= _maxActiveBodies)
			return;


		// Start the algorithm with the two bodies
		uint firstLinkTo = first;
		uint secondLinkTo = second;

		for (;;)
		{
			// Follow the chain until we get to the body with lowest index
			// If the swap compare below fails, we'll keep searching from the lowest index for the new lowest index
			firstLinkTo = GetLowestBodyIndex(firstLinkTo);
			secondLinkTo = GetLowestBodyIndex(secondLinkTo);

			// If the targets are the same, the bodies are already connected
			if (firstLinkTo != secondLinkTo)
			{
				// We always link the highest to the lowest
				if (firstLinkTo < secondLinkTo)
				{
					// Attempt to link the second to the first
					// Since we found this body to be at the end of the chain it must point to itself, and if it
					// doesn't it has been reparented and we need to retry the algorithm
					if (!PortAtomic.CompareExchange(ref _bodyLinks[secondLinkTo].LinkedTo, ref secondLinkTo, firstLinkTo))
						continue;
				}
				else
				{
					// Attempt to link the first to the second
					// Since we found this body to be at the end of the chain it must point to itself, and if it
					// doesn't it has been reparented and we need to retry the algorithm
					if (!PortAtomic.CompareExchange(ref _bodyLinks[firstLinkTo].LinkedTo, ref firstLinkTo, secondLinkTo))
						continue;
				}
			}

			// Linking succeeded!
			// Chains of bodies can become really long, resulting in an O(N) loop to find the lowest body index
			// to prevent this we attempt to update the link of the bodies that were passed in to directly point
			// to the lowest index that we found. If the value became lower than our lowest link, some other
			// thread must have relinked these bodies in the mean time so we won't update the value.
			uint lowestLinkTo = secondLinkTo < firstLinkTo ? secondLinkTo : firstLinkTo;
			PortAtomic.Min(ref _bodyLinks[first].LinkedTo, lowestLinkTo);
			PortAtomic.Min(ref _bodyLinks[second].LinkedTo, lowestLinkTo);
			break;
		}
	}

	/// <summary>
	/// Link a constraint to a body by their index in the BodyManager::mActiveBodies
	/// </summary>
	public unsafe void LinkConstraint(uint constraintIndex, uint indexInActiveBodyList)
	{
		JPH.Assert(constraintIndex < _numConstraints);
		JPH.Assert(indexInActiveBodyList != MotionProperties.InactiveIndex); // Body should be active

		_constraintLinks[constraintIndex] = indexInActiveBodyList;
	}

	/// <summary>
	/// Link a contact to a body by their index in the BodyManager::mActiveBodies
	/// </summary>
	public unsafe void LinkContact(uint contactIndex, uint indexInActiveBodyList)
	{
		JPH.Assert(contactIndex < _maxContacts);
		JPH.Assert(indexInActiveBodyList != MotionProperties.InactiveIndex); // Body should be active

		_contactLinks[contactIndex] = indexInActiveBodyList;
	}

	/// <summary>
	/// Finalize the islands after all bodies have been Link()-ed
	/// </summary>
	public unsafe void Finalize(ReadOnlySpan<BodyID> activeBodies, uint numContacts, TempAllocator tempAllocator)
	{
		_numContacts = numContacts;

		BuildBodyIslands(activeBodies, tempAllocator);
		BuildConstraintIslands(new ReadOnlySpan<uint>(_constraintLinks, (int)_numConstraints), ref _constraintIslands, ref _constraintIslandEnds, tempAllocator);
		BuildConstraintIslands(new ReadOnlySpan<uint>(_contactLinks, (int)_numContacts), ref _contactIslands, ref _contactIslandEnds, tempAllocator);
		SortIslands(tempAllocator);

		_numPositionSteps = (byte*)tempAllocator.Allocate(_numIslands * 1);

	}

	/// <summary>
	/// Get the amount of islands formed
	/// </summary>
	public uint NumIslands => _numIslands;

	/// <summary>
	/// Get iterator for a particular island, return false if there are no constraints
	/// </summary>
	public unsafe void GetBodiesInIsland(uint islandIndex, out BodyID* bodiesBegin, out BodyID* bodiesEnd)
	{
		JPH.Assert(islandIndex < _numIslands);
		uint sortedIndex = _islandsSorted != null ? _islandsSorted[islandIndex] : islandIndex;
		bodiesBegin = sortedIndex > 0 ? _bodyIslands + _bodyIslandEnds[sortedIndex - 1] : _bodyIslands;
		bodiesEnd = _bodyIslands + _bodyIslandEnds[sortedIndex];
	}

	public unsafe bool GetConstraintsInIsland(uint islandIndex, out uint* constraintsBegin, out uint* constraintsEnd)
	{
		JPH.Assert(islandIndex < _numIslands);
		if (_numConstraints == 0)
		{
			constraintsBegin = null;
			constraintsEnd = null;
			return false;
		}
		else
		{
			uint sortedIndex = _islandsSorted[islandIndex];
			constraintsBegin = sortedIndex > 0 ? _constraintIslands + _constraintIslandEnds[sortedIndex - 1] : _constraintIslands;
			constraintsEnd = _constraintIslands + _constraintIslandEnds[sortedIndex];
			return constraintsBegin != constraintsEnd;
		}
	}

	public unsafe bool GetContactsInIsland(uint islandIndex, out uint* contactsBegin, out uint* contactsEnd)
	{
		JPH.Assert(islandIndex < _numIslands);
		if (_numContacts == 0)
		{
			contactsBegin = null;
			contactsEnd = null;
			return false;
		}
		else
		{
			uint sortedIndex = _islandsSorted[islandIndex];
			contactsBegin = sortedIndex > 0 ? _contactIslands + _contactIslandEnds[sortedIndex - 1] : _contactIslands;
			contactsEnd = _contactIslands + _contactIslandEnds[sortedIndex];
			return contactsBegin != contactsEnd;
		}
	}

	/// <summary>
	/// The number of position iterations for each island
	/// </summary>
	public unsafe void SetNumPositionSteps(uint islandIndex, uint numPositionSteps) { JPH.Assert(islandIndex < _numIslands); JPH.Assert(numPositionSteps < 256); _numPositionSteps[islandIndex] = (byte)numPositionSteps; }

	public unsafe uint GetNumPositionSteps(uint islandIndex) { JPH.Assert(islandIndex < _numIslands); return _numPositionSteps[islandIndex]; }


	/// <summary>
	/// After you're done calling the three functions above, call this function to free associated data
	/// </summary>
	public unsafe void ResetIslands(TempAllocator tempAllocator)
	{

		tempAllocator.Free(_numPositionSteps, _numIslands * 1);
		_numPositionSteps = null;

		if (_islandsSorted != null)
		{
			tempAllocator.Free(_islandsSorted, _numIslands * 4);
			_islandsSorted = null;
		}

		if (_contactIslands != null)
		{
			tempAllocator.Free(_contactIslandEnds, (_numIslands + 1) * 4);
			_contactIslandEnds = null;
			tempAllocator.Free(_contactIslands, _numContacts * 4);
			_contactIslands = null;
		}

		if (_constraintIslands != null)
		{
			tempAllocator.Free(_constraintIslandEnds, (_numIslands + 1) * 4);
			_constraintIslandEnds = null;
			tempAllocator.Free(_constraintIslands, _numConstraints * 4);
			_constraintIslands = null;
		}

		tempAllocator.Free(_bodyIslandEnds, (_numActiveBodies + 1) * 4);
		_bodyIslandEnds = null;
		tempAllocator.Free(_bodyIslands, _numActiveBodies * (uint)Unsafe.SizeOf<BodyID>());
		_bodyIslands = null;

		tempAllocator.Free(_constraintLinks, _numConstraints * 4);
		_constraintLinks = null;


		tempAllocator.Free(_contactLinks, _maxContacts * 4);
		_contactLinks = null;

		_numActiveBodies = 0;
		_numConstraints = 0;
		_maxContacts = 0;
		_numContacts = 0;
		_numIslands = 0;
	}

	/// <summary>
	/// Returns the index of the lowest body in the group
	/// </summary>
	private uint GetLowestBodyIndex(uint activeBodyIndex)
	{
		uint index = activeBodyIndex;
		for (;;)
		{
			uint linkTo = _bodyLinks[index].LinkedTo; // Port: memory_order_relaxed in the source, a plain aligned load (Volatile.Read is an acquire load)
			if (linkTo == index)
				break;
			index = linkTo;
		}
		return index;
	}


	// Helper functions to build various islands
	private unsafe void BuildBodyIslands(ReadOnlySpan<BodyID> activeBodies, TempAllocator tempAllocator)
	{
		// Store the amount of active bodies
		_numActiveBodies = (uint)activeBodies.Length;

		// Create output arrays for body ID's, don't call constructors
		JPH.Assert(_bodyIslands == null);
		_bodyIslands = (BodyID*)tempAllocator.Allocate((uint)activeBodies.Length * (uint)Unsafe.SizeOf<BodyID>());

		// Create output array for start index of each island. At this point we don't know how many islands there will be, but we know it cannot be more than inNumActiveBodies.
		// Note: We allocate 1 extra entry because we always increment the count of the next island.
		uint* bodyIslandStarts = (uint*)tempAllocator.Allocate(((uint)activeBodies.Length + 1) * 4);

		// First island always starts at 0
		bodyIslandStarts[0] = 0;

		// Calculate island index for all bodies
		JPH.Assert(_numIslands == 0);
		for (uint i = 0; i < (uint)activeBodies.Length; ++i)
		{
			ref BodyLink link = ref _bodyLinks[i];
			uint s = link.LinkedTo; // Port: memory_order_relaxed, see GetLowestBodyIndex
			if (s != i)
			{
				// Links to another body, take island index from other body (this must have been filled in already since we're looping from low to high)
				JPH.Assert(s < (uint)i);
				uint islandIndex = _bodyLinks[s].IslandIndex;
				link.IslandIndex = islandIndex;

				// Increment the start of the next island
				bodyIslandStarts[islandIndex + 1]++;
			}
			else
			{
				// Does not link to other body, this is the start of a new island
				link.IslandIndex = _numIslands;
				++_numIslands;

				// Set the start of the next island to 1
				bodyIslandStarts[_numIslands] = 1;
			}
		}


		// Make the start array absolute (so far we only counted)
		for (uint island = 1; island < _numIslands; ++island)
			bodyIslandStarts[island] += bodyIslandStarts[island - 1];

		// Convert the to a linear list grouped by island
		for (uint i = 0; i < (uint)activeBodies.Length; ++i)
		{
			ref BodyLink link = ref _bodyLinks[i];

			// Copy the body to the correct location in the array and increment it
			ref uint start = ref bodyIslandStarts[link.IslandIndex];
			_bodyIslands[start] = activeBodies[(int)i];
			start++;

			// Reset linked to field for the next update
			link.LinkedTo = i; // Port: memory_order_relaxed, see LinkBodies
		}

		// We should now have a full array
		JPH.Assert(_numIslands == 0 || bodyIslandStarts[_numIslands - 1] == (uint)activeBodies.Length);

		// We've incremented all body indices so that they now point at the end instead of the starts
		JPH.Assert(_bodyIslandEnds == null);
		_bodyIslandEnds = bodyIslandStarts;
	}

	private unsafe void BuildConstraintIslands(ReadOnlySpan<uint> constraintToBody, ref uint* outConstraints, ref uint* constraintsEnd, TempAllocator tempAllocator)
	{
		// Check if there's anything to do
		if (constraintToBody.Length == 0)
			return;

		// Create output arrays for constraints
		// Note: For the end indices we allocate 1 extra entry so we don't have to do an if in the inner loop
		uint* constraints = (uint*)tempAllocator.Allocate((uint)constraintToBody.Length * 4);
		uint* constraintEnds = (uint*)tempAllocator.Allocate((_numIslands + 1) * 4);

		// Reset sizes
		for (uint island = 0; island <= _numIslands; ++island)
			constraintEnds[island] = 0;

		// Loop over array and increment start relative position for the next island
		for (uint constraint = 0; constraint < (uint)constraintToBody.Length; ++constraint)
		{
			uint bodyIdx = constraintToBody[(int)constraint];
			uint nextIslandIdx = _bodyLinks[bodyIdx].IslandIndex + 1;
			JPH.Assert(nextIslandIdx <= _numIslands);
			constraintEnds[nextIslandIdx]++;
		}

		// Make start positions absolute
		for (uint island = 1; island < _numIslands; ++island)
			constraintEnds[island] += constraintEnds[island - 1];

		// Loop over array and collect constraints
		for (uint constraint = 0; constraint < (uint)constraintToBody.Length; ++constraint)
		{
			uint bodyIdx = constraintToBody[(int)constraint];
			uint islandIdx = _bodyLinks[bodyIdx].IslandIndex;
			constraints[constraintEnds[islandIdx]++] = constraint;
		}

		JPH.Assert(outConstraints == null);
		outConstraints = constraints;
		JPH.Assert(constraintsEnd == null);
		constraintsEnd = constraintEnds;
	}

	/// <summary>
	/// Sorts the islands so that the islands with most constraints go first
	/// </summary>
	private unsafe void SortIslands(TempAllocator tempAllocator)
	{
		if (_numContacts > 0 || _numConstraints > 0)
		{
			// Allocate mapping table
			JPH.Assert(_islandsSorted == null);
			_islandsSorted = (uint*)tempAllocator.Allocate(_numIslands * 4);

			// Initialize index
			for (uint island = 0; island < _numIslands; ++island)
				_islandsSorted[island] = island;

			// Determine the sum of contact constraints / constraints per island
			uint* numConstraints = (uint*)tempAllocator.Allocate(_numIslands * 4);
			if (_numContacts > 0 && _numConstraints > 0)
			{
				numConstraints[0] = _constraintIslandEnds[0] + _contactIslandEnds[0];
				for (uint island = 1; island < _numIslands; ++island)
					numConstraints[island] = _constraintIslandEnds[island] - _constraintIslandEnds[island - 1]
											+ _contactIslandEnds[island] - _contactIslandEnds[island - 1];
			}
			else if (_numContacts > 0)
			{
				numConstraints[0] = _contactIslandEnds[0];
				for (uint island = 1; island < _numIslands; ++island)
					numConstraints[island] = _contactIslandEnds[island] - _contactIslandEnds[island - 1];
			}
			else
			{
				numConstraints[0] = _constraintIslandEnds[0];
				for (uint island = 1; island < _numIslands; ++island)
					numConstraints[island] = _constraintIslandEnds[island] - _constraintIslandEnds[island - 1];
			}

			// Sort so the biggest islands go first, this means that the jobs that take longest will be running
			// first which improves the chance that all jobs finish at the same time.
			QuickSort(new Span<uint>(_islandsSorted, (int)_numIslands), 0, (int)_numIslands, new IslandsSorted_Less(numConstraints));

			tempAllocator.Free(numConstraints, _numIslands * 4);
		}
	}

	/// <summary>
	/// Intermediate data structure that for each body keeps track what the lowest index of the body is that it is connected to
	/// </summary>
	private struct BodyLink
	{
		/// <summary>
		/// An index in _bodyLinks pointing to another body in this island with a lower index than this body
		/// </summary>
		public uint LinkedTo;

		/// <summary>
		/// The island index of this body (filled in during Finalize)
		/// </summary>
		public uint IslandIndex;
	}

	// Intermediate data
	/// <summary>
	/// Maps bodies to the first body in the island
	/// </summary>
	private BodyLink[] _bodyLinks = null;

	/// <summary>
	/// Maps constraint index to body index (which maps to island index)
	/// </summary>
	private uint* _constraintLinks = null;

	/// <summary>
	/// Maps contact constraint index to body index (which maps to island index)
	/// </summary>
	private uint* _contactLinks = null;

	// Final data
	/// <summary>
	/// Bodies ordered by island
	/// </summary>
	private BodyID* _bodyIslands = null;

	/// <summary>
	/// End index of each body island
	/// </summary>
	private uint* _bodyIslandEnds = null;

	/// <summary>
	/// Constraints ordered by island
	/// </summary>
	private uint* _constraintIslands = null;

	/// <summary>
	/// End index of each constraint island
	/// </summary>
	private uint* _constraintIslandEnds = null;

	/// <summary>
	/// Contacts ordered by island
	/// </summary>
	private uint* _contactIslands = null;

	/// <summary>
	/// End index of each contact island
	/// </summary>
	private uint* _contactIslandEnds = null;

	/// <summary>
	/// A list of island indices in order of most constraints first
	/// </summary>
	private uint* _islandsSorted = null;

	/// <summary>
	/// Number of position steps for each island
	/// </summary>
	private byte* _numPositionSteps = null;


	// Counters
	/// <summary>
	/// Maximum size of the active bodies list (see BodyManager::mActiveBodies)
	/// </summary>
	private uint _maxActiveBodies;

	/// <summary>
	/// Number of active bodies passed to
	/// </summary>
	private uint _numActiveBodies = 0;

	/// <summary>
	/// Size of the constraint list (see ConstraintManager::mConstraints)
	/// </summary>
	private uint _numConstraints = 0;

	/// <summary>
	/// Maximum amount of contacts supported
	/// </summary>
	private uint _maxContacts = 0;

	/// <summary>
	/// Size of the contacts list (see ContactConstraintManager::mNumConstraints)
	/// </summary>
	private uint _numContacts = 0;

	/// <summary>
	/// Final number of islands
	/// </summary>
	private uint _numIslands = 0;


	// The lambda that sorts islands, biggest first, as a struct so that QuickSort is compiled for it (see ILess)
	private readonly unsafe struct IslandsSorted_Less : ILess<uint>
	{
		private readonly uint* _numConstraints;
		public IslandsSorted_Less(uint* numConstraints) { _numConstraints = numConstraints; }

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(uint lhs, uint rhs) => _numConstraints[lhs] > _numConstraints[rhs];
	}
}
