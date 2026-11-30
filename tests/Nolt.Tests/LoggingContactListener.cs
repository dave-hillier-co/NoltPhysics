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
		public LogEntry() { }

		public EType mType;
		public BodyID mBody1 = new();
		public BodyID mBody2 = new();
		public ContactManifold mManifold;
	}

	public override ValidateResult OnContactValidate(Body body1, Body body2, RVec3Arg baseOffset, in CollideShapeResult collisionResult)
	{
		// Check ordering contract between body 1 and body 2
		bool contract = body1.GetMotionType() >= body2.GetMotionType()
			|| (body1.GetMotionType() == body2.GetMotionType() && body1.GetID() < body2.GetID());
		CHECK(contract);

		using var @lock = mLogMutex.EnterScope();
		mLog.Add(new LogEntry { mType = EType.Validate, mBody1 = body1.GetID(), mBody2 = body2.GetID(), mManifold = new ContactManifold() });
		return ValidateResult.AcceptContact;
	}

	public override void OnContactAdded(Body body1, Body body2, in ContactManifold manifold, ref ContactSettings settings)
	{
		// Check contract that body 1 < body 2
		CHECK(body1.GetID() < body2.GetID());

		using var @lock = mLogMutex.EnterScope();
		SubShapeIDPair key = new(body1.GetID(), manifold.mSubShapeID1, body2.GetID(), manifold.mSubShapeID2);
		CHECK(mExistingContacts.Add(key)); // Validate that contact does not exist yet
		mLog.Add(new LogEntry { mType = EType.Add, mBody1 = body1.GetID(), mBody2 = body2.GetID(), mManifold = manifold });
	}

	public override void OnContactPersisted(Body body1, Body body2, in ContactManifold manifold, ref ContactSettings settings)
	{
		// Check contract that body 1 < body 2
		CHECK(body1.GetID() < body2.GetID());

		using var @lock = mLogMutex.EnterScope();
		SubShapeIDPair key = new(body1.GetID(), manifold.mSubShapeID1, body2.GetID(), manifold.mSubShapeID2);
		CHECK(mExistingContacts.Contains(key)); // Validate that OnContactAdded was called
		mLog.Add(new LogEntry { mType = EType.Persist, mBody1 = body1.GetID(), mBody2 = body2.GetID(), mManifold = manifold });
	}

	public override void OnContactRemoved(in SubShapeIDPair subShapePair)
	{
		// Check contract that body 1 < body 2
		CHECK(subShapePair.GetBody1ID() < subShapePair.GetBody2ID());

		using var @lock = mLogMutex.EnterScope();
		CHECK((mExistingContacts.Remove(subShapePair) ? 1 : 0) == 1); // Validate that OnContactAdded was called
		ContactManifold manifold = new();
		manifold.mSubShapeID1 = subShapePair.GetSubShapeID1();
		manifold.mSubShapeID2 = subShapePair.GetSubShapeID2();
		mLog.Add(new LogEntry { mType = EType.Remove, mBody1 = subShapePair.GetBody1ID(), mBody2 = subShapePair.GetBody2ID(), mManifold = manifold });
	}

	public void Clear() => mLog.Clear();

	public size_t GetEntryCount() => (size_t)mLog.Count;

	public ref readonly LogEntry GetEntry(size_t idx) => ref CollectionsMarshal.AsSpan(mLog)[(int)idx];

	// Find first event with a particular type and involving two particular bodies
	public int Find(EType type, in BodyID body1, in BodyID body2)
	{
		for (size_t i = 0; i < (size_t)mLog.Count; ++i)
		{
			ref readonly LogEntry e = ref CollectionsMarshal.AsSpan(mLog)[(int)i];
			if (e.mType == type && ((e.mBody1 == body1 && e.mBody2 == body2) || (e.mBody1 == body2 && e.mBody2 == body1)))
				return (int)i;
		}

		return -1;
	}

	// Check if event with a particular type and involving two particular bodies exists
	public bool Contains(EType type, in BodyID body1, in BodyID body2) => Find(type, body1, body2) >= 0;

	// Find first event with a particular type and involving two particular bodies and sub shape IDs
	public int Find(EType type, in BodyID body1, in SubShapeID subShapeID1, in BodyID body2, in SubShapeID subShapeID2)
	{
		for (size_t i = 0; i < (size_t)mLog.Count; ++i)
		{
			ref readonly LogEntry e = ref CollectionsMarshal.AsSpan(mLog)[(int)i];
			if (e.mType == type
				&& ((e.mBody1 == body1 && e.mManifold.mSubShapeID1 == subShapeID1 && e.mBody2 == body2 && e.mManifold.mSubShapeID2 == subShapeID2)
					|| (e.mBody1 == body2 && e.mManifold.mSubShapeID1 == subShapeID2 && e.mBody2 == body1 && e.mManifold.mSubShapeID2 == subShapeID1)))
				return (int)i;
		}

		return -1;
	}

	// Check if event with a particular type and involving two particular bodies and sub shape IDs exists
	public bool Contains(EType type, in BodyID body1, in SubShapeID subShapeID1, in BodyID body2, in SubShapeID subShapeID2) => Find(type, body1, subShapeID1, body2, subShapeID2) >= 0;

	private readonly Lock mLogMutex = new(); // Callbacks are made from a thread, make sure we don't corrupt the log
	private readonly List<LogEntry> mLog = new();
	private readonly HashSet<SubShapeIDPair> mExistingContacts = new(); // For validation purposes: the contacts that are currently active
}
