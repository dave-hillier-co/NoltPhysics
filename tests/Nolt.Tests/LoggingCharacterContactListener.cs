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
		public BodyID mBody2 = new();
		public CharacterID mCharacterID2 = new();
		public SubShapeID mSubShapeID2;
	}

	public override bool OnContactValidate(CharacterVirtual character, in CharacterContact contact)
	{
		_log.Add(new LogEntry { mType = EType.ValidateBody, mCharacter = character, mBody2 = contact.mBodyB, mCharacterID2 = new CharacterID(), mSubShapeID2 = contact.mSubShapeIDB });
		return true;
	}

	public override bool OnCharacterContactValidate(CharacterVirtual character, in CharacterContact contact)
	{
		_log.Add(new LogEntry { mType = EType.ValidateCharacter, mCharacter = character, mBody2 = new BodyID(), mCharacterID2 = contact.mCharacterB.GetID(), mSubShapeID2 = contact.mSubShapeIDB });
		return true;
	}

	public override void OnContactAdded(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings) => _log.Add(new LogEntry { mType = EType.AddBody, mCharacter = character, mBody2 = contact.mBodyB, mCharacterID2 = new CharacterID(), mSubShapeID2 = contact.mSubShapeIDB });

	public override void OnContactPersisted(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings) => _log.Add(new LogEntry { mType = EType.PersistBody, mCharacter = character, mBody2 = contact.mBodyB, mCharacterID2 = new CharacterID(), mSubShapeID2 = contact.mSubShapeIDB });

	public override void OnContactRemoved(CharacterVirtual character, in BodyID bodyID2, in SubShapeID subShapeID2) => _log.Add(new LogEntry { mType = EType.RemoveBody, mCharacter = character, mBody2 = bodyID2, mCharacterID2 = new CharacterID(), mSubShapeID2 = subShapeID2 });

	public override void OnCharacterContactAdded(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings) => _log.Add(new LogEntry { mType = EType.AddCharacter, mCharacter = character, mBody2 = new BodyID(), mCharacterID2 = contact.mCharacterB.GetID(), mSubShapeID2 = contact.mSubShapeIDB });

	public override void OnCharacterContactPersisted(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings) => _log.Add(new LogEntry { mType = EType.PersistCharacter, mCharacter = character, mBody2 = new BodyID(), mCharacterID2 = contact.mCharacterB.GetID(), mSubShapeID2 = contact.mSubShapeIDB });

	public override void OnCharacterContactRemoved(CharacterVirtual character, in CharacterID otherCharacterID, in SubShapeID subShapeID2) => _log.Add(new LogEntry { mType = EType.RemoveCharacter, mCharacter = character, mBody2 = new BodyID(), mCharacterID2 = otherCharacterID, mSubShapeID2 = subShapeID2 });

	public void Clear() => _log.Clear();

	public size_t GetEntryCount() => (size_t)_log.Count;

	public ref readonly LogEntry GetEntry(size_t idx) => ref CollectionsMarshal.AsSpan(_log)[(int)idx];

	// Find first event with a particular type and involving a particular character vs body
	public int Find(EType type, CharacterVirtual character, in BodyID body2)
	{
		for (size_t i = 0; i < (size_t)_log.Count; ++i)
		{
			ref readonly LogEntry e = ref CollectionsMarshal.AsSpan(_log)[(int)i];
			if (e.mType == type && e.mCharacter == character && e.mBody2 == body2 && e.mCharacterID2.IsInvalid())
				return (int)i;
		}

		return -1;
	}

	// Check if event with a particular type and involving a particular character vs body
	public bool Contains(EType type, CharacterVirtual character, in BodyID body2) => Find(type, character, body2) >= 0;

	// Find first event with a particular type and involving a particular character vs character
	public int Find(EType type, CharacterVirtual character, in CharacterID otherCharacterID)
	{
		for (size_t i = 0; i < (size_t)_log.Count; ++i)
		{
			ref readonly LogEntry e = ref CollectionsMarshal.AsSpan(_log)[(int)i];
			if (e.mType == type && e.mCharacter == character && e.mBody2.IsInvalid() && e.mCharacterID2 == otherCharacterID)
				return (int)i;
		}

		return -1;
	}

	// Check if event with a particular type and involving a particular character vs character
	public bool Contains(EType type, CharacterVirtual character, in CharacterID otherCharacterID) => Find(type, character, otherCharacterID) >= 0;

	// Find first event with a particular type and involving a particular character vs body and sub shape ID
	public int Find(EType type, CharacterVirtual character, in BodyID body2, in SubShapeID subShapeID2)
	{
		for (size_t i = 0; i < (size_t)_log.Count; ++i)
		{
			ref readonly LogEntry e = ref CollectionsMarshal.AsSpan(_log)[(int)i];
			if (e.mType == type && e.mCharacter == character && e.mBody2 == body2 && e.mCharacterID2.IsInvalid() && e.mSubShapeID2 == subShapeID2)
				return (int)i;
		}

		return -1;
	}

	// Check if a particular type and involving a particular character vs body and sub shape ID exists
	public bool Contains(EType type, CharacterVirtual character, in BodyID body2, in SubShapeID subShapeID2) => Find(type, character, body2, subShapeID2) >= 0;

	// Find first event with a particular type and involving a particular character vs character and sub shape ID
	public int Find(EType type, CharacterVirtual character, in CharacterID otherCharacterID, in SubShapeID subShapeID2)
	{
		for (size_t i = 0; i < (size_t)_log.Count; ++i)
		{
			ref readonly LogEntry e = ref CollectionsMarshal.AsSpan(_log)[(int)i];
			if (e.mType == type && e.mCharacter == character && e.mBody2.IsInvalid() && e.mCharacterID2 == otherCharacterID && e.mSubShapeID2 == subShapeID2)
				return (int)i;
		}

		return -1;
	}

	// Check if a particular type and involving a particular character vs character and sub shape ID exists
	public bool Contains(EType type, CharacterVirtual character, in CharacterID otherCharacterID, in SubShapeID subShapeID2) => Find(type, character, otherCharacterID, subShapeID2) >= 0;

	private readonly List<LogEntry> _log = new();
}
