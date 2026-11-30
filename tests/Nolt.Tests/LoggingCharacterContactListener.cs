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

		public EType Type;
		public CharacterVirtual Character;
		public BodyID Body2 = new();
		public CharacterID CharacterID2 = new();
		public SubShapeID SubShapeID2;
	}

	public override bool OnContactValidate(CharacterVirtual character, in CharacterContact contact)
	{
		_log.Add(new LogEntry { Type = EType.ValidateBody, Character = character, Body2 = contact.BodyB, CharacterID2 = new CharacterID(), SubShapeID2 = contact.SubShapeIDB });
		return true;
	}

	public override bool OnCharacterContactValidate(CharacterVirtual character, in CharacterContact contact)
	{
		_log.Add(new LogEntry { Type = EType.ValidateCharacter, Character = character, Body2 = new BodyID(), CharacterID2 = contact.CharacterB.GetID(), SubShapeID2 = contact.SubShapeIDB });
		return true;
	}

	public override void OnContactAdded(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings) => _log.Add(new LogEntry { Type = EType.AddBody, Character = character, Body2 = contact.BodyB, CharacterID2 = new CharacterID(), SubShapeID2 = contact.SubShapeIDB });

	public override void OnContactPersisted(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings) => _log.Add(new LogEntry { Type = EType.PersistBody, Character = character, Body2 = contact.BodyB, CharacterID2 = new CharacterID(), SubShapeID2 = contact.SubShapeIDB });

	public override void OnContactRemoved(CharacterVirtual character, in BodyID bodyID2, in SubShapeID subShapeID2) => _log.Add(new LogEntry { Type = EType.RemoveBody, Character = character, Body2 = bodyID2, CharacterID2 = new CharacterID(), SubShapeID2 = subShapeID2 });

	public override void OnCharacterContactAdded(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings) => _log.Add(new LogEntry { Type = EType.AddCharacter, Character = character, Body2 = new BodyID(), CharacterID2 = contact.CharacterB.GetID(), SubShapeID2 = contact.SubShapeIDB });

	public override void OnCharacterContactPersisted(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings) => _log.Add(new LogEntry { Type = EType.PersistCharacter, Character = character, Body2 = new BodyID(), CharacterID2 = contact.CharacterB.GetID(), SubShapeID2 = contact.SubShapeIDB });

	public override void OnCharacterContactRemoved(CharacterVirtual character, in CharacterID otherCharacterID, in SubShapeID subShapeID2) => _log.Add(new LogEntry { Type = EType.RemoveCharacter, Character = character, Body2 = new BodyID(), CharacterID2 = otherCharacterID, SubShapeID2 = subShapeID2 });

	public void Clear() => _log.Clear();

	public nuint GetEntryCount() => (nuint)_log.Count;

	public ref readonly LogEntry GetEntry(nuint idx) => ref CollectionsMarshal.AsSpan(_log)[(int)idx];

	// Find first event with a particular type and involving a particular character vs body
	public int Find(EType type, CharacterVirtual character, in BodyID body2)
	{
		for (nuint i = 0; i < (nuint)_log.Count; ++i)
		{
			ref readonly LogEntry e = ref CollectionsMarshal.AsSpan(_log)[(int)i];
			if (e.Type == type && e.Character == character && e.Body2 == body2 && e.CharacterID2.IsInvalid())
				return (int)i;
		}

		return -1;
	}

	// Check if event with a particular type and involving a particular character vs body
	public bool Contains(EType type, CharacterVirtual character, in BodyID body2) => Find(type, character, body2) >= 0;

	// Find first event with a particular type and involving a particular character vs character
	public int Find(EType type, CharacterVirtual character, in CharacterID otherCharacterID)
	{
		for (nuint i = 0; i < (nuint)_log.Count; ++i)
		{
			ref readonly LogEntry e = ref CollectionsMarshal.AsSpan(_log)[(int)i];
			if (e.Type == type && e.Character == character && e.Body2.IsInvalid() && e.CharacterID2 == otherCharacterID)
				return (int)i;
		}

		return -1;
	}

	// Check if event with a particular type and involving a particular character vs character
	public bool Contains(EType type, CharacterVirtual character, in CharacterID otherCharacterID) => Find(type, character, otherCharacterID) >= 0;

	// Find first event with a particular type and involving a particular character vs body and sub shape ID
	public int Find(EType type, CharacterVirtual character, in BodyID body2, in SubShapeID subShapeID2)
	{
		for (nuint i = 0; i < (nuint)_log.Count; ++i)
		{
			ref readonly LogEntry e = ref CollectionsMarshal.AsSpan(_log)[(int)i];
			if (e.Type == type && e.Character == character && e.Body2 == body2 && e.CharacterID2.IsInvalid() && e.SubShapeID2 == subShapeID2)
				return (int)i;
		}

		return -1;
	}

	// Check if a particular type and involving a particular character vs body and sub shape ID exists
	public bool Contains(EType type, CharacterVirtual character, in BodyID body2, in SubShapeID subShapeID2) => Find(type, character, body2, subShapeID2) >= 0;

	// Find first event with a particular type and involving a particular character vs character and sub shape ID
	public int Find(EType type, CharacterVirtual character, in CharacterID otherCharacterID, in SubShapeID subShapeID2)
	{
		for (nuint i = 0; i < (nuint)_log.Count; ++i)
		{
			ref readonly LogEntry e = ref CollectionsMarshal.AsSpan(_log)[(int)i];
			if (e.Type == type && e.Character == character && e.Body2.IsInvalid() && e.CharacterID2 == otherCharacterID && e.SubShapeID2 == subShapeID2)
				return (int)i;
		}

		return -1;
	}

	// Check if a particular type and involving a particular character vs character and sub shape ID exists
	public bool Contains(EType type, CharacterVirtual character, in CharacterID otherCharacterID, in SubShapeID subShapeID2) => Find(type, character, otherCharacterID, subShapeID2) >= 0;

	private readonly List<LogEntry> _log = new();
}
