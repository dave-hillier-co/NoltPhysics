// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Character contact listener that just logs the calls made to it for later validation
public class LoggingCharacterContactListener : CharacterContactListener
{
	public enum EType
	{
		ValidateBody,
		ValidateCharacter,
		AddBody,
		PersistBody,
		RemoveBody,
		AddCharacter,
		PersistCharacter,
		RemoveCharacter
	}

	// Entry written when a contact callback happens
	public struct LogEntry
	{
		public LogEntry() { }

		public EType mType;
		public CharacterVirtual mCharacter;
		public BodyID mBody2 = new BodyID();
		public CharacterID mCharacterID2 = new CharacterID();
		public SubShapeID mSubShapeID2;
	}

	public override bool OnContactValidate(CharacterVirtual inCharacter, in CharacterContact inContact)
	{
		mLog.Add(new LogEntry { mType = EType.ValidateBody, mCharacter = inCharacter, mBody2 = inContact.mBodyB, mCharacterID2 = new CharacterID(), mSubShapeID2 = inContact.mSubShapeIDB });
		return true;
	}

	public override bool OnCharacterContactValidate(CharacterVirtual inCharacter, in CharacterContact inContact)
	{
		mLog.Add(new LogEntry { mType = EType.ValidateCharacter, mCharacter = inCharacter, mBody2 = new BodyID(), mCharacterID2 = inContact.mCharacterB.GetID(), mSubShapeID2 = inContact.mSubShapeIDB });
		return true;
	}

	public override void OnContactAdded(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings)
	{
		mLog.Add(new LogEntry { mType = EType.AddBody, mCharacter = inCharacter, mBody2 = inContact.mBodyB, mCharacterID2 = new CharacterID(), mSubShapeID2 = inContact.mSubShapeIDB });
	}

	public override void OnContactPersisted(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings)
	{
		mLog.Add(new LogEntry { mType = EType.PersistBody, mCharacter = inCharacter, mBody2 = inContact.mBodyB, mCharacterID2 = new CharacterID(), mSubShapeID2 = inContact.mSubShapeIDB });
	}

	public override void OnContactRemoved(CharacterVirtual inCharacter, in BodyID inBodyID2, in SubShapeID inSubShapeID2)
	{
		mLog.Add(new LogEntry { mType = EType.RemoveBody, mCharacter = inCharacter, mBody2 = inBodyID2, mCharacterID2 = new CharacterID(), mSubShapeID2 = inSubShapeID2 });
	}

	public override void OnCharacterContactAdded(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings)
	{
		mLog.Add(new LogEntry { mType = EType.AddCharacter, mCharacter = inCharacter, mBody2 = new BodyID(), mCharacterID2 = inContact.mCharacterB.GetID(), mSubShapeID2 = inContact.mSubShapeIDB });
	}

	public override void OnCharacterContactPersisted(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings)
	{
		mLog.Add(new LogEntry { mType = EType.PersistCharacter, mCharacter = inCharacter, mBody2 = new BodyID(), mCharacterID2 = inContact.mCharacterB.GetID(), mSubShapeID2 = inContact.mSubShapeIDB });
	}

	public override void OnCharacterContactRemoved(CharacterVirtual inCharacter, in CharacterID inOtherCharacterID, in SubShapeID inSubShapeID2)
	{
		mLog.Add(new LogEntry { mType = EType.RemoveCharacter, mCharacter = inCharacter, mBody2 = new BodyID(), mCharacterID2 = inOtherCharacterID, mSubShapeID2 = inSubShapeID2 });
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

	// Find first event with a particular type and involving a particular character vs body
	public int Find(EType inType, CharacterVirtual inCharacter, in BodyID inBody2)
	{
		for (size_t i = 0; i < (size_t)mLog.Count; ++i)
		{
			ref readonly LogEntry e = ref CollectionsMarshal.AsSpan(mLog)[(int)i];
			if (e.mType == inType && e.mCharacter == inCharacter && e.mBody2 == inBody2 && e.mCharacterID2.IsInvalid())
				return (int)i;
		}

		return -1;
	}

	// Check if event with a particular type and involving a particular character vs body
	public bool Contains(EType inType, CharacterVirtual inCharacter, in BodyID inBody2)
	{
		return Find(inType, inCharacter, inBody2) >= 0;
	}

	// Find first event with a particular type and involving a particular character vs character
	public int Find(EType inType, CharacterVirtual inCharacter, in CharacterID inOtherCharacterID)
	{
		for (size_t i = 0; i < (size_t)mLog.Count; ++i)
		{
			ref readonly LogEntry e = ref CollectionsMarshal.AsSpan(mLog)[(int)i];
			if (e.mType == inType && e.mCharacter == inCharacter && e.mBody2.IsInvalid() && e.mCharacterID2 == inOtherCharacterID)
				return (int)i;
		}

		return -1;
	}

	// Check if event with a particular type and involving a particular character vs character
	public bool Contains(EType inType, CharacterVirtual inCharacter, in CharacterID inOtherCharacterID)
	{
		return Find(inType, inCharacter, inOtherCharacterID) >= 0;
	}

	// Find first event with a particular type and involving a particular character vs body and sub shape ID
	public int Find(EType inType, CharacterVirtual inCharacter, in BodyID inBody2, in SubShapeID inSubShapeID2)
	{
		for (size_t i = 0; i < (size_t)mLog.Count; ++i)
		{
			ref readonly LogEntry e = ref CollectionsMarshal.AsSpan(mLog)[(int)i];
			if (e.mType == inType && e.mCharacter == inCharacter && e.mBody2 == inBody2 && e.mCharacterID2.IsInvalid() && e.mSubShapeID2 == inSubShapeID2)
				return (int)i;
		}

		return -1;
	}

	// Check if a particular type and involving a particular character vs body and sub shape ID exists
	public bool Contains(EType inType, CharacterVirtual inCharacter, in BodyID inBody2, in SubShapeID inSubShapeID2)
	{
		return Find(inType, inCharacter, inBody2, inSubShapeID2) >= 0;
	}

	// Find first event with a particular type and involving a particular character vs character and sub shape ID
	public int Find(EType inType, CharacterVirtual inCharacter, in CharacterID inOtherCharacterID, in SubShapeID inSubShapeID2)
	{
		for (size_t i = 0; i < (size_t)mLog.Count; ++i)
		{
			ref readonly LogEntry e = ref CollectionsMarshal.AsSpan(mLog)[(int)i];
			if (e.mType == inType && e.mCharacter == inCharacter && e.mBody2.IsInvalid() && e.mCharacterID2 == inOtherCharacterID && e.mSubShapeID2 == inSubShapeID2)
				return (int)i;
		}

		return -1;
	}

	// Check if a particular type and involving a particular character vs character and sub shape ID exists
	public bool Contains(EType inType, CharacterVirtual inCharacter, in CharacterID inOtherCharacterID, in SubShapeID inSubShapeID2)
	{
		return Find(inType, inCharacter, inOtherCharacterID, inSubShapeID2) >= 0;
	}

	private List<LogEntry> mLog = new List<LogEntry>();
}
