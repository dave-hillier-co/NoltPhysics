// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Activation listener that just logs the activations/deactivations
/// </summary>
public class LoggingBodyActivationListener : BodyActivationListener
{
	// Activation callback type
	public enum EType
	{
		Activated,
		Deactivated,
	}

	// Entry written when an activation callback happens
	public struct LogEntry
	{
		public LogEntry() { }

		public EType mType;
		public BodyID mBodyID = new();
	}

	public override void OnBodyActivated(in BodyID bodyID, uint64 bodyUserData)
	{
		using var @lock = _logMutex.EnterScope();
		_log.Add(new LogEntry { mType = EType.Activated, mBodyID = bodyID });
	}

	public override void OnBodyDeactivated(in BodyID bodyID, uint64 bodyUserData)
	{
		using var @lock = _logMutex.EnterScope();
		_log.Add(new LogEntry { mType = EType.Deactivated, mBodyID = bodyID });
	}

	public void Clear() => _log.Clear();

	public size_t GetEntryCount() => (size_t)_log.Count;

	// Check if we have logged an event with a particular type and involving a particular body
	public bool Contains(EType type, in BodyID bodyID)
	{
		foreach (LogEntry e in _log)
			if (e.mType == type && e.mBodyID == bodyID)
				return true;

		return false;
	}

	private readonly Lock _logMutex = new(); // Callbacks are made from a thread, make sure we don't corrupt the log
	private readonly List<LogEntry> _log = new();
}
