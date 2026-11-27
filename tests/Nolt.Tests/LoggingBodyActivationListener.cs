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
		public BodyID mBodyID = new BodyID();
	}

	public override void OnBodyActivated(in BodyID inBodyID, uint64 inBodyUserData)
	{
		using var @lock = mLogMutex.EnterScope();
		mLog.Add(new LogEntry { mType = EType.Activated, mBodyID = inBodyID });
	}

	public override void OnBodyDeactivated(in BodyID inBodyID, uint64 inBodyUserData)
	{
		using var @lock = mLogMutex.EnterScope();
		mLog.Add(new LogEntry { mType = EType.Deactivated, mBodyID = inBodyID });
	}

	public void Clear()
	{
		mLog.Clear();
	}

	public size_t GetEntryCount()
	{
		return (size_t)mLog.Count;
	}

	// Check if we have logged an event with a particular type and involving a particular body
	public bool Contains(EType inType, in BodyID inBodyID)
	{
		foreach (LogEntry e in mLog)
			if (e.mType == inType && e.mBodyID == inBodyID)
				return true;

		return false;
	}

	private Lock mLogMutex = new Lock(); // Callbacks are made from a thread, make sure we don't corrupt the log
	private List<LogEntry> mLog = new List<LogEntry>();
}
