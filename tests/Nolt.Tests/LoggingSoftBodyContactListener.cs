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
	public void SetValidateValueToReturn(SoftBodyValidateResult inValue)
	{
		mValidateValueToReturn = inValue;
	}

	public override SoftBodyValidateResult OnSoftBodyContactValidate(Body inSoftBody, Body inOtherBody, ref SoftBodyContactSettings ioSettings)
	{
		using var @lock = mLogMutex.EnterScope();
		mLog.Add(new LogEntry { mType = EType.Validate, mSoftBodyID = inSoftBody.GetID(), mOtherBodyID = inOtherBody.GetID() });
		return mValidateValueToReturn;
	}

	public override void OnSoftBodyContactAdded(Body inSoftBody, in SoftBodyManifold inManifold)
	{
		// Count the number of vertices in contact per body
		HashSet<BodyID> bodies_in_contact = new();
		foreach (SoftBodyVertex v in inManifold.GetVertices())
			if (inManifold.HasContact(v))
				bodies_in_contact.Add(inManifold.GetContactBodyID(v));

		// Add the sensors that are in contact
		for (uint i = 0; i < inManifold.GetNumSensorContacts(); ++i)
			bodies_in_contact.Add(inManifold.GetSensorContactBodyID(i));

		using var @lock = mLogMutex.EnterScope();
		foreach (BodyID entry in bodies_in_contact)
			mLog.Add(new LogEntry { mType = EType.Add, mSoftBodyID = inSoftBody.GetID(), mOtherBodyID = entry });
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

	// Find the first event of a given type involving the specified soft body and other body
	public int Find(EType inType, in BodyID inSoftBodyID, in BodyID inOtherBodyID)
	{
		for (size_t i = 0; i < (size_t)mLog.Count; ++i)
		{
			ref readonly LogEntry e = ref CollectionsMarshal.AsSpan(mLog)[(int)i];
			if (e.mType == inType && e.mSoftBodyID == inSoftBodyID && e.mOtherBodyID == inOtherBodyID)
				return (int)i;
		}
		return -1;
	}

	// Check if an event of a given type involving the specified soft body and other body exists
	public bool Contains(EType inType, in BodyID inSoftBodyID, in BodyID inOtherBodyID)
	{
		return Find(inType, inSoftBodyID, inOtherBodyID) >= 0;
	}

	private readonly Lock mLogMutex = new(); // Callbacks may be made from multiple threads, protect the log
	private readonly List<LogEntry> mLog = new();
	private SoftBodyValidateResult mValidateValueToReturn = SoftBodyValidateResult.AcceptContact;
}
