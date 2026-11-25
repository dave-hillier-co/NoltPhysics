// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Contact listener that just logs the calls made to it for later validation
public class LoggingContactListener : ContactListener
{
	// Contact callback type
	public enum EType
	{
		Validate,
		Add,
		Persist,
		Remove
	}

	// Entry written when a contact callback happens
	public struct LogEntry
	{
		public EType mType;
		public BodyID mBody1;
		public BodyID mBody2;
		public ContactManifold mManifold;
	}

	public override ValidateResult OnContactValidate(Body inBody1, Body inBody2, RVec3Arg inBaseOffset, in CollideShapeResult inCollisionResult)
	{
		// Check ordering contract between body 1 and body 2
		bool contract = inBody1.GetMotionType() >= inBody2.GetMotionType()
			|| (inBody1.GetMotionType() == inBody2.GetMotionType() && inBody1.GetID() < inBody2.GetID());
		CHECK(contract);

		using var @lock = mLogMutex.EnterScope();
		// PORT-TODO(other): brace-initialised struct with no constructor, written as an object initialiser
		mLog.Add(new LogEntry { mType = EType.Validate, mBody1 = inBody1.GetID(), mBody2 = inBody2.GetID(), mManifold = new ContactManifold() });
		return ValidateResult.AcceptContact;
	}

	public override void OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		// Check contract that body 1 < body 2
		CHECK(inBody1.GetID() < inBody2.GetID());

		using var @lock = mLogMutex.EnterScope();
		SubShapeIDPair key = new SubShapeIDPair(inBody1.GetID(), inManifold.mSubShapeID1, inBody2.GetID(), inManifold.mSubShapeID2);
		CHECK(mExistingContacts.Add(key)); // Validate that contact does not exist yet
		// PORT-TODO(other): brace-initialised struct with no constructor, written as an object initialiser
		mLog.Add(new LogEntry { mType = EType.Add, mBody1 = inBody1.GetID(), mBody2 = inBody2.GetID(), mManifold = inManifold });
	}

	public override void OnContactPersisted(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		// Check contract that body 1 < body 2
		CHECK(inBody1.GetID() < inBody2.GetID());

		using var @lock = mLogMutex.EnterScope();
		SubShapeIDPair key = new SubShapeIDPair(inBody1.GetID(), inManifold.mSubShapeID1, inBody2.GetID(), inManifold.mSubShapeID2);
		CHECK(mExistingContacts.Contains(key)); // Validate that OnContactAdded was called
		// PORT-TODO(other): brace-initialised struct with no constructor, written as an object initialiser
		mLog.Add(new LogEntry { mType = EType.Persist, mBody1 = inBody1.GetID(), mBody2 = inBody2.GetID(), mManifold = inManifold });
	}

	public override void OnContactRemoved(in SubShapeIDPair inSubShapePair)
	{
		// Check contract that body 1 < body 2
		CHECK(inSubShapePair.GetBody1ID() < inSubShapePair.GetBody2ID());

		using var @lock = mLogMutex.EnterScope();
		CHECK((mExistingContacts.Remove(inSubShapePair) ? 1 : 0) == 1); // Validate that OnContactAdded was called
		ContactManifold manifold = new ContactManifold();
		manifold.mSubShapeID1 = inSubShapePair.GetSubShapeID1();
		manifold.mSubShapeID2 = inSubShapePair.GetSubShapeID2();
		// PORT-TODO(other): brace-initialised struct with no constructor, written as an object initialiser
		mLog.Add(new LogEntry { mType = EType.Remove, mBody1 = inSubShapePair.GetBody1ID(), mBody2 = inSubShapePair.GetBody2ID(), mManifold = manifold });
	}

	public void Clear()
	{
		mLog.Clear();
	}

	public size_t GetEntryCount()
	{
		return (size_t)mLog.Count;
	}

	public ref readonly LogEntry GetEntry(size_t inIdx)
	{
		return ref CollectionsMarshal.AsSpan(mLog)[(int)inIdx];
	}

	// Find first event with a particular type and involving two particular bodies
	public int Find(EType inType, in BodyID inBody1, in BodyID inBody2)
	{
		for (size_t i = 0; i < (size_t)mLog.Count; ++i)
		{
			ref readonly LogEntry e = ref CollectionsMarshal.AsSpan(mLog)[(int)i];
			if (e.mType == inType && ((e.mBody1 == inBody1 && e.mBody2 == inBody2) || (e.mBody1 == inBody2 && e.mBody2 == inBody1)))
				return (int)i;
		}

		return -1;
	}

	// Check if event with a particular type and involving two particular bodies exists
	public bool Contains(EType inType, in BodyID inBody1, in BodyID inBody2)
	{
		return Find(inType, inBody1, inBody2) >= 0;
	}

	// Find first event with a particular type and involving two particular bodies and sub shape IDs
	public int Find(EType inType, in BodyID inBody1, in SubShapeID inSubShapeID1, in BodyID inBody2, in SubShapeID inSubShapeID2)
	{
		for (size_t i = 0; i < (size_t)mLog.Count; ++i)
		{
			ref readonly LogEntry e = ref CollectionsMarshal.AsSpan(mLog)[(int)i];
			if (e.mType == inType
				&& ((e.mBody1 == inBody1 && e.mManifold.mSubShapeID1 == inSubShapeID1 && e.mBody2 == inBody2 && e.mManifold.mSubShapeID2 == inSubShapeID2)
					|| (e.mBody1 == inBody2 && e.mManifold.mSubShapeID1 == inSubShapeID2 && e.mBody2 == inBody1 && e.mManifold.mSubShapeID2 == inSubShapeID1)))
				return (int)i;
		}

		return -1;
	}

	// Check if event with a particular type and involving two particular bodies and sub shape IDs exists
	public bool Contains(EType inType, in BodyID inBody1, in SubShapeID inSubShapeID1, in BodyID inBody2, in SubShapeID inSubShapeID2)
	{
		return Find(inType, inBody1, inSubShapeID1, inBody2, inSubShapeID2) >= 0;
	}

	private Lock mLogMutex = new Lock(); // Callbacks are made from a thread, make sure we don't corrupt the log
	private List<LogEntry> mLog = new List<LogEntry>();
	private HashSet<SubShapeIDPair> mExistingContacts = new HashSet<SubShapeIDPair>(); // For validation purposes: the contacts that are currently active
}
