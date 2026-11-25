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
	public virtual bool ShouldSaveBody(Body inBody) { return true; }

	/// <summary>
	/// If the state of a specific constraint should be saved
	/// </summary>
	public virtual bool ShouldSaveConstraint(Constraint inConstraint) { return true; }

	/// <summary>
	/// If the state of a specific contact should be saved
	/// </summary>
	public virtual bool ShouldSaveContact(in BodyID inBody1, in BodyID inBody2) { return true; }

	// @}
	// @name Functions called during RestoreState
	// @{

	/// <summary>
	/// If the state of a specific contact should be restored
	/// </summary>
	public virtual bool ShouldRestoreContact(in BodyID inBody1, in BodyID inBody2) { return true; }

	// @}
}

/// <summary>
/// Class that records the state of a physics system. Can be used to check if the simulation is deterministic by putting the recorder in validation mode.
/// Can be used to restore the state to an earlier point in time. Note that only the state that is modified by the simulation is saved, configuration settings
/// like body friction or restitution, motion quality etc. are not saved and need to be saved by the user if desired.
/// </summary>
// PORT-TODO(other): C++ derives from StreamIn and StreamOut; C# allows one base class, so no base list is written here
public class StateRecorder
{
	/// <summary>
	/// Constructor
	/// </summary>
	public StateRecorder() { }

	// StateRecorder(const StateRecorder &inRHS) : mIsValidating(inRHS.mIsValidating) { }
	public StateRecorder(StateRecorder inRHS)
	{
		mIsValidating = inRHS.mIsValidating;
	}

	/// <summary>
	/// Sets the stream in validation mode. In this case the physics system ensures that before it calls ReadBytes that it will
	/// ensure that those bytes contain the current state. This makes it possible to step and save the state, restore to the previous
	/// step and step again and when the recorded state is not the same it can restore the expected state and any byte that changes
	/// due to a ReadBytes function can be caught to find out which part of the simulation is not deterministic.
	/// Note that validation only works when saving the full state of the simulation (EStateRecorderState::All, StateRecorderFilter == nullptr).
	/// </summary>
	public void SetValidating(bool inValidating) { mIsValidating = inValidating; }

	public bool IsValidating() { return mIsValidating; }

	/// <summary>
	/// This allows splitting the state in multiple parts. While restoring, only the last part should have this flag set to true.
	/// Note that you should ensure that the different parts contain information for disjoint sets of bodies, constraints and contacts.
	/// E.g. if you restore the same contact twice, you get undefined behavior. In order to create disjoint sets you can use the StateRecorderFilter.
	/// Note that validation is not compatible with restoring a simulation state in multiple parts.
	/// </summary>
	public void SetIsLastPart(bool inIsLastPart) { mIsLastPart = inIsLastPart; }

	public bool IsLastPart() { return mIsLastPart; }

	private bool mIsValidating = false;
	private bool mIsLastPart = true;
}
