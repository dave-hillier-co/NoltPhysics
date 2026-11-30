// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// GCC complains about the 'Constraints' value conflicting with the 'Constraints' typedef

/// <summary>
/// A bit field that determines which aspects of the simulation to save
/// </summary>
public enum EStateRecorderState : uint8
{
	/// <summary>
	/// Save nothing
	/// </summary>
	None = 0,

	/// <summary>
	/// Save global physics system state (delta time, gravity, etc.)
	/// </summary>
	Global = 1,

	/// <summary>
	/// Save the state of bodies
	/// </summary>
	Bodies = 2,

	/// <summary>
	/// Save the state of contacts
	/// </summary>
	Contacts = 4,

	/// <summary>
	/// Save the state of constraints
	/// </summary>
	Constraints = 8,

	/// <summary>
	/// Save all state
	/// </summary>
	All = Global | Bodies | Contacts | Constraints
}

// Bitwise OR operator for EStateRecorderState
// constexpr EStateRecorderState operator | (EStateRecorderState inLHS, EStateRecorderState inRHS)
// {
// 	return EStateRecorderState(uint8(inLHS) | uint8(inRHS));
// }

// Bitwise AND operator for EStateRecorderState
// constexpr EStateRecorderState operator & (EStateRecorderState inLHS, EStateRecorderState inRHS)
// {
// 	return EStateRecorderState(uint8(inLHS) & uint8(inRHS));
// }

// Bitwise XOR operator for EStateRecorderState
// constexpr EStateRecorderState operator ^ (EStateRecorderState inLHS, EStateRecorderState inRHS)
// {
// 	return EStateRecorderState(uint8(inLHS) ^ uint8(inRHS));
// }

// Bitwise NOT operator for EStateRecorderState
// constexpr EStateRecorderState operator ~ (EStateRecorderState inAllowedDOFs)
// {
// 	return EStateRecorderState(~uint8(inAllowedDOFs));
// }

// Bitwise OR assignment operator for EStateRecorderState
// constexpr EStateRecorderState & operator |= (EStateRecorderState &ioLHS, EStateRecorderState inRHS)
// {
// 	ioLHS = ioLHS | inRHS;
// 	return ioLHS;
// }

// Bitwise AND assignment operator for EStateRecorderState
// constexpr EStateRecorderState & operator &= (EStateRecorderState &ioLHS, EStateRecorderState inRHS)
// {
// 	ioLHS = ioLHS & inRHS;
// 	return ioLHS;
// }

// Bitwise XOR assignment operator for EStateRecorderState
// constexpr EStateRecorderState & operator ^= (EStateRecorderState &ioLHS, EStateRecorderState inRHS)
// {
// 	ioLHS = ioLHS ^ inRHS;
// 	return ioLHS;
// }

/// <summary>
/// User callbacks that allow determining which parts of the simulation should be saved by a StateRecorder
/// </summary>
public class StateRecorderFilter
{
	// Destructor
	// virtual ~StateRecorderFilter() = default;

	// @name Functions called during SaveState
	// @{

	/// <summary>
	/// If the state of a specific body should be saved
	/// </summary>
	public virtual bool ShouldSaveBody(Body body) => true;

	/// <summary>
	/// If the state of a specific constraint should be saved
	/// </summary>
	public virtual bool ShouldSaveConstraint(Constraint constraint) => true;

	/// <summary>
	/// If the state of a specific contact should be saved
	/// </summary>
	public virtual bool ShouldSaveContact(in BodyID body1, in BodyID body2) => true;

	// @}
	// @name Functions called during RestoreState
	// @{

	/// <summary>
	/// If the state of a specific contact should be restored
	/// </summary>
	public virtual bool ShouldRestoreContact(in BodyID body1, in BodyID body2) => true;

	// @}
}

/// <summary>
/// Class that records the state of a physics system. Can be used to check if the simulation is deterministic by putting the recorder in validation mode.
/// Can be used to restore the state to an earlier point in time. Note that only the state that is modified by the simulation is saved, configuration settings
/// like body friction or restitution, motion quality etc. are not saved and need to be saved by the user if desired.
/// </summary>
public abstract class StateRecorder : StreamIn
{
	/// <summary>
	/// Constructor
	/// </summary>
	public StateRecorder() { }

	// StateRecorder(const StateRecorder &inRHS) : mIsValidating(inRHS.mIsValidating) { }
	public StateRecorder(StateRecorder rhs)
	{
		_isValidating = rhs._isValidating;
	}

	/// <summary>
	/// Sets the stream in validation mode. In this case the physics system ensures that before it calls ReadBytes that it will
	/// ensure that those bytes contain the current state. This makes it possible to step and save the state, restore to the previous
	/// step and step again and when the recorded state is not the same it can restore the expected state and any byte that changes
	/// due to a ReadBytes function can be caught to find out which part of the simulation is not deterministic.
	/// Note that validation only works when saving the full state of the simulation (EStateRecorderState::All, StateRecorderFilter == nullptr).
	/// </summary>
	public void SetValidating(bool validating) => _isValidating = validating;

	public bool IsValidating() => _isValidating;

	/// <summary>
	/// This allows splitting the state in multiple parts. While restoring, only the last part should have this flag set to true.
	/// Note that you should ensure that the different parts contain information for disjoint sets of bodies, constraints and contacts.
	/// E.g. if you restore the same contact twice, you get undefined behavior. In order to create disjoint sets you can use the StateRecorderFilter.
	/// Note that validation is not compatible with restoring a simulation state in multiple parts.
	/// </summary>
	public void SetIsLastPart(bool isLastPart) => _isLastPart = isLastPart;

	public bool IsLastPart() => _isLastPart;

	// Members of StreamOut: C# allows one base class, so they are repeated here
	// ReadBytes, IsEOF and IsFailed come from StreamIn; IsFailed is shared with StreamOut

	/// <summary>
	/// Write a string of bytes to the binary stream
	/// </summary>
	public abstract void WriteBytes(ReadOnlySpan<byte> data);

	/// <summary>
	/// Write a primitive (e.g. float, int, etc.) to the binary stream
	/// </summary>
	public void Write<T>(in T t) where T : unmanaged => WriteBytes(MemoryMarshal.AsBytes(new ReadOnlySpan<T>(in t)));

	/// <summary>
	/// Write a vector of primitives to the binary stream
	/// </summary>
	public void Write<T>(List<T> t) where T : unmanaged
	{
		uint32 len = (uint32)t.Count;
		Write(len);
		if (!IsFailed())
		{
			if (typeof(T) == typeof(Vec3) || typeof(T) == typeof(DVec3) || typeof(T) == typeof(DMat44))
			{
				// These types have unused components that we don't want to write
				for (size_t i = 0; i < len; ++i)
				{
					if (typeof(T) == typeof(Vec3))
						Write((Vec3)(object)t[(int)i]);
					else if (typeof(T) == typeof(DVec3))
						Write((DVec3)(object)t[(int)i]);
					else
						Write((DMat44)(object)t[(int)i]);
				}
			}
			else
			{
				// Write all elements at once
				WriteBytes(MemoryMarshal.AsBytes(CollectionsMarshal.AsSpan(t)));
			}
		}
	}

	/// <summary>
	/// Write a string to the binary stream (writes the number of characters and then the characters)
	/// </summary>
	public void Write(string inString)
	{
		uint32 len = (uint32)inString.Length;
		Write(len);
		if (!IsFailed())
			WriteBytes(System.Text.Encoding.Latin1.GetBytes(inString));
	}

	/// <summary>
	/// Write a vector of primitives to the binary stream using a custom write function
	/// </summary>
	public void Write<T>(List<T> t, StreamWriteElement<T> writeElement)
	{
		uint32 len = (uint32)t.Count;
		Write(len);
		if (!IsFailed())
			for (size_t i = 0; i < len; ++i)
				writeElement(t[(int)i], this);
	}

	/// <summary>
	/// Write a Vec3 (don't write W)
	/// </summary>
	public void Write(in Vec3 vec) => WriteBytes(MemoryMarshal.AsBytes(new ReadOnlySpan<Vec3>(in vec)).Slice(0, 3 * sizeof(float)));

	/// <summary>
	/// Write a DVec3 (don't write W)
	/// </summary>
	public void Write(in DVec3 vec) => WriteBytes(MemoryMarshal.AsBytes(new ReadOnlySpan<DVec3>(in vec)).Slice(0, 3 * sizeof(double)));

	/// <summary>
	/// Write a DMat44 (don't write W component of translation)
	/// </summary>
	public void Write(in DMat44 vec)
	{
		Write(vec.GetColumn4(0));
		Write(vec.GetColumn4(1));
		Write(vec.GetColumn4(2));

		Write(vec.GetTranslation());
	}

	/// <summary>
	/// The recorder as a StreamOut, for functions that take one
	/// </summary>
	public static implicit operator StreamOut(StateRecorder recorder) => recorder._streamOut ??= new StreamOutAdapter(recorder);

	// Exposes the recorder as a StreamOut by forwarding the abstract members of StreamOut to it
	private sealed class StreamOutAdapter : StreamOut
	{
		public StreamOutAdapter(StateRecorder recorder) { _recorder = recorder; }

		public override void WriteBytes(ReadOnlySpan<byte> data) => _recorder.WriteBytes(data);

		public override bool IsFailed() => _recorder.IsFailed();

		private readonly StateRecorder _recorder;
	}

	private StreamOut? _streamOut;

	private bool _isValidating = false;
	private bool _isLastPart = true;
}
