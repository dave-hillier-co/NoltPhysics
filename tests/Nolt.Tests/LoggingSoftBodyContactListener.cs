// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Soft body contact listener that just logs the calls made to it for later validation
public class LoggingSoftBodyContactListener : SoftBodyContactListener
{
	// Contact callback type
	public enum EType
	{
		Validate,
		Add,
	}

	// Entry written when a contact callback happens
	public struct LogEntry
	{
		public LogEntry() { }

		public EType mType;
		/// <summary>
		/// The soft body involved in the contact
		/// </summary>
		public BodyID mSoftBodyID = new();
		/// <summary>
		/// The rigid body involved in the contact
		/// </summary>
		public BodyID mOtherBodyID = new();
	}

	// Value to return from the OnSoftBodyContactValidate callback
	public void SetValidateValueToReturn(SoftBodyValidateResult value) => mValidateValueToReturn = value;

	public override SoftBodyValidateResult OnSoftBodyContactValidate(Body softBody, Body otherBody, ref SoftBodyContactSettings settings)
	{
		using var @lock = mLogMutex.EnterScope();
		mLog.Add(new LogEntry { mType = EType.Validate, mSoftBodyID = softBody.GetID(), mOtherBodyID = otherBody.GetID() });
		return mValidateValueToReturn;
	}

	public override void OnSoftBodyContactAdded(Body softBody, in SoftBodyManifold manifold)
	{
		// Count the number of vertices in contact per body
		HashSet<BodyID> bodies_in_contact = new();
		foreach (SoftBodyVertex v in manifold.GetVertices())
			if (manifold.HasContact(v))
				bodies_in_contact.Add(manifold.GetContactBodyID(v));

		// Add the sensors that are in contact
		for (uint i = 0; i < manifold.GetNumSensorContacts(); ++i)
			bodies_in_contact.Add(manifold.GetSensorContactBodyID(i));

		using var @lock = mLogMutex.EnterScope();
		foreach (BodyID entry in bodies_in_contact)
			mLog.Add(new LogEntry { mType = EType.Add, mSoftBodyID = softBody.GetID(), mOtherBodyID = entry });
	}

	public void Clear() => mLog.Clear();

	public size_t GetEntryCount() => (size_t)mLog.Count;

	public ref readonly LogEntry GetEntry(size_t idx) => ref CollectionsMarshal.AsSpan(mLog)[(int)idx];

	// Find the first event of a given type involving the specified soft body and other body
	public int Find(EType type, in BodyID softBodyID, in BodyID otherBodyID)
	{
		for (size_t i = 0; i < (size_t)mLog.Count; ++i)
		{
			ref readonly LogEntry e = ref CollectionsMarshal.AsSpan(mLog)[(int)i];
			if (e.mType == type && e.mSoftBodyID == softBodyID && e.mOtherBodyID == otherBodyID)
				return (int)i;
		}
		return -1;
	}

	// Check if an event of a given type involving the specified soft body and other body exists
	public bool Contains(EType type, in BodyID softBodyID, in BodyID otherBodyID) => Find(type, softBodyID, otherBodyID) >= 0;

	private readonly Lock mLogMutex = new(); // Callbacks may be made from multiple threads, protect the log
	private readonly List<LogEntry> mLog = new();
	private SoftBodyValidateResult mValidateValueToReturn = SoftBodyValidateResult.AcceptContact;
}
