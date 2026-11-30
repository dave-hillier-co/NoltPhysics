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

		public EType Type;
		public BodyID Body1 = new();
		public BodyID Body2 = new();
		public ContactManifold Manifold;
	}

	public override ValidateResult OnContactValidate(Body body1, Body body2, RVec3Arg baseOffset, in CollideShapeResult collisionResult)
	{
		// Check ordering contract between body 1 and body 2
		bool contract = body1.GetMotionType() >= body2.GetMotionType()
			|| (body1.GetMotionType() == body2.GetMotionType() && body1.GetID() < body2.GetID());
		CHECK(contract);

		using var @lock = _logMutex.EnterScope();
		_log.Add(new LogEntry { Type = EType.Validate, Body1 = body1.GetID(), Body2 = body2.GetID(), Manifold = new ContactManifold() });
		return ValidateResult.AcceptContact;
	}

	public override void OnContactAdded(Body body1, Body body2, in ContactManifold manifold, ref ContactSettings settings)
	{
		// Check contract that body 1 < body 2
		CHECK(body1.GetID() < body2.GetID());

		using var @lock = _logMutex.EnterScope();
		SubShapeIDPair key = new(body1.GetID(), manifold.SubShapeID1, body2.GetID(), manifold.SubShapeID2);
		CHECK(_existingContacts.Add(key)); // Validate that contact does not exist yet
		_log.Add(new LogEntry { Type = EType.Add, Body1 = body1.GetID(), Body2 = body2.GetID(), Manifold = manifold });
	}

	public override void OnContactPersisted(Body body1, Body body2, in ContactManifold manifold, ref ContactSettings settings)
	{
		// Check contract that body 1 < body 2
		CHECK(body1.GetID() < body2.GetID());

		using var @lock = _logMutex.EnterScope();
		SubShapeIDPair key = new(body1.GetID(), manifold.SubShapeID1, body2.GetID(), manifold.SubShapeID2);
		CHECK(_existingContacts.Contains(key)); // Validate that OnContactAdded was called
		_log.Add(new LogEntry { Type = EType.Persist, Body1 = body1.GetID(), Body2 = body2.GetID(), Manifold = manifold });
	}

	public override void OnContactRemoved(in SubShapeIDPair subShapePair)
	{
		// Check contract that body 1 < body 2
		CHECK(subShapePair.GetBody1ID() < subShapePair.GetBody2ID());

		using var @lock = _logMutex.EnterScope();
		CHECK((_existingContacts.Remove(subShapePair) ? 1 : 0) == 1); // Validate that OnContactAdded was called
		ContactManifold manifold = new();
		manifold.SubShapeID1 = subShapePair.GetSubShapeID1();
		manifold.SubShapeID2 = subShapePair.GetSubShapeID2();
		_log.Add(new LogEntry { Type = EType.Remove, Body1 = subShapePair.GetBody1ID(), Body2 = subShapePair.GetBody2ID(), Manifold = manifold });
	}

	public void Clear() => _log.Clear();

	public nuint GetEntryCount() => (nuint)_log.Count;

	public ref readonly LogEntry GetEntry(nuint idx) => ref CollectionsMarshal.AsSpan(_log)[(int)idx];

	// Find first event with a particular type and involving two particular bodies
	public int Find(EType type, in BodyID body1, in BodyID body2)
	{
		for (nuint i = 0; i < (nuint)_log.Count; ++i)
		{
			ref readonly LogEntry e = ref CollectionsMarshal.AsSpan(_log)[(int)i];
			if (e.Type == type && ((e.Body1 == body1 && e.Body2 == body2) || (e.Body1 == body2 && e.Body2 == body1)))
				return (int)i;
		}

		return -1;
	}

	// Check if event with a particular type and involving two particular bodies exists
	public bool Contains(EType type, in BodyID body1, in BodyID body2) => Find(type, body1, body2) >= 0;

	// Find first event with a particular type and involving two particular bodies and sub shape IDs
	public int Find(EType type, in BodyID body1, in SubShapeID subShapeID1, in BodyID body2, in SubShapeID subShapeID2)
	{
		for (nuint i = 0; i < (nuint)_log.Count; ++i)
		{
			ref readonly LogEntry e = ref CollectionsMarshal.AsSpan(_log)[(int)i];
			if (e.Type == type
				&& ((e.Body1 == body1 && e.Manifold.SubShapeID1 == subShapeID1 && e.Body2 == body2 && e.Manifold.SubShapeID2 == subShapeID2)
					|| (e.Body1 == body2 && e.Manifold.SubShapeID1 == subShapeID2 && e.Body2 == body1 && e.Manifold.SubShapeID2 == subShapeID1)))
				return (int)i;
		}

		return -1;
	}

	// Check if event with a particular type and involving two particular bodies and sub shape IDs exists
	public bool Contains(EType type, in BodyID body1, in SubShapeID subShapeID1, in BodyID body2, in SubShapeID subShapeID2) => Find(type, body1, subShapeID1, body2, subShapeID2) >= 0;

	private readonly Lock _logMutex = new(); // Callbacks are made from a thread, make sure we don't corrupt the log
	private readonly List<LogEntry> _log = new();
	private readonly HashSet<SubShapeIDPair> _existingContacts = new(); // For validation purposes: the contacts that are currently active
}
