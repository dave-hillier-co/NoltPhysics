// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Enum to identify constraint type
/// </summary>
public enum ConstraintType
{
	Constraint,
	TwoBodyConstraint,
}

/// <summary>
/// Enum to identify constraint sub type
/// </summary>
public enum ConstraintSubType
{
	Fixed,
	Point,
	Hinge,
	Slider,
	Distance,
	Cone,
	SwingTwist,
	SixDOF,
	Path,
	Vehicle,
	RackAndPinion,
	Gear,
	Pulley,

	/// <summary>
	/// User defined constraint types start here
	/// </summary>
	User1,
	User2,
	User3,
	User4
}

/// <summary>
/// Certain constraints support setting them up in local or world space. This governs what is used.
/// </summary>
public enum ConstraintSpace
{
	/// <summary>
	/// All constraint properties are specified in local space to center of mass of the bodies that are being constrained (so e.g. 'constraint position 1' will be local to body 1 COM, 'constraint position 2' will be local to body 2 COM). Note that this means you need to subtract Shape::GetCenterOfMass() from positions!
	/// </summary>
	LocalToBodyCOM,
	/// <summary>
	/// All constraint properties are specified in world space
	/// </summary>
	WorldSpace,
}

/// <summary>
/// Class used to store the configuration of a constraint. Allows run-time creation of constraints.
/// </summary>
public class ConstraintSettings : SerializableObject
{
	// using ConstraintResult = Result<Ref<ConstraintSettings>>;

	/// <summary>
	/// Saves the contents of the constraint settings in binary form to inStream.
	/// </summary>
	public virtual void SaveBinaryState(StreamOut stream) => SaveBinaryStateConstraintSettings(stream);

	/// <summary>
	/// Non-virtual body of ConstraintSettings::SaveBinaryState, so derived classes can make the C++ qualified call that skips intermediate overrides
	/// </summary>
	protected void SaveBinaryStateConstraintSettings(StreamOut stream)
	{
		stream.Write(PortRTTI.GetHash(GetType()));
		stream.Write(Enabled);
		stream.Write(DrawConstraintSize);
		stream.Write(ConstraintPriority);
		stream.Write(NumVelocityStepsOverride);
		stream.Write(NumPositionStepsOverride);
	}

	/// <summary>
	/// Creates a constraint of the correct type and restores its contents from the binary stream inStream.
	/// </summary>
	public static Result<ConstraintSettings> RestoreFromBinaryState(StreamIn stream) => StreamUtils.RestoreObject<ConstraintSettings>(stream, (ConstraintSettings inObject, StreamIn restoreStream) => inObject.RestoreBinaryState(restoreStream));

	/// <summary>
	/// If this constraint is enabled initially. Use Constraint::SetEnabled to toggle after creation.
	/// </summary>
	[Serialize(0, "mEnabled")]
	public bool Enabled = true;

	/// <summary>
	/// Priority of the constraint when solving. Higher numbers are more likely to be solved correctly.
	/// Note that if you want a deterministic simulation and you cannot guarantee the order in which constraints are added/removed, you can make the priority for all constraints unique to get a deterministic ordering.
	/// </summary>
	[Serialize(2, "mConstraintPriority")]
	public uint ConstraintPriority = 0;

	/// <summary>
	/// Used only when the constraint is active. Override for the number of solver velocity iterations to run, 0 means use the default in PhysicsSettings::mNumVelocitySteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	[Serialize(3, "mNumVelocityStepsOverride")]
	public uint NumVelocityStepsOverride = 0;

	/// <summary>
	/// Used only when the constraint is active. Override for the number of solver position iterations to run, 0 means use the default in PhysicsSettings::mNumPositionSteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	[Serialize(4, "mNumPositionStepsOverride")]
	public uint NumPositionStepsOverride = 0;

	/// <summary>
	/// Size of constraint when drawing it through the debug renderer
	/// </summary>
	[Serialize(1, "mDrawConstraintSize")]
	public float DrawConstraintSize = 1.0f;

	/// <summary>
	/// User data value (can be used by application)
	/// </summary>
	[Serialize(5, "mUserData")]
	public ulong UserData = 0;

	/// <summary>
	/// Don't allow (copy) constructing this base class, but allow derived classes to (copy) construct themselves
	/// </summary>
	// ConstraintSettings() = default;
	// ConstraintSettings(const ConstraintSettings &) = default;
	// ConstraintSettings &		operator = (const ConstraintSettings &) = default;

	/// <summary>
	/// This function should not be called directly, it is used by sRestoreFromBinaryState.
	/// </summary>
	protected virtual void RestoreBinaryState(StreamIn stream) => RestoreBinaryStateConstraintSettings(stream);

	/// <summary>
	/// Non-virtual body of ConstraintSettings::RestoreBinaryState, so derived classes can make the C++ qualified call that skips intermediate overrides
	/// </summary>
	protected void RestoreBinaryStateConstraintSettings(StreamIn stream)
	{
		// Type hash read by sRestoreFromBinaryState
		stream.Read(ref Enabled);
		stream.Read(ref DrawConstraintSize);
		stream.Read(ref ConstraintPriority);
		stream.Read(ref NumVelocityStepsOverride);
		stream.Read(ref NumPositionStepsOverride);
	}
}

/// <summary>
/// Base class for all physics constraints. A constraint removes one or more degrees of freedom for a rigid body.
/// </summary>
public abstract class Constraint
{
	/// <summary>
	/// Constructor
	/// </summary>
	public Constraint(ConstraintSettings settings)
	{
#if JPH_DEBUG_RENDERER
		_drawConstraintSize = settings.DrawConstraintSize;
#endif // JPH_DEBUG_RENDERER
		_constraintPriority = settings.ConstraintPriority;
		_numVelocityStepsOverride = (byte)settings.NumVelocityStepsOverride;
		_numPositionStepsOverride = (byte)settings.NumPositionStepsOverride;
		_enabled = settings.Enabled;
		_userData = settings.UserData;

		JPH.Assert(settings.NumVelocityStepsOverride < 256);
		JPH.Assert(settings.NumPositionStepsOverride < 256);
	}

	// Virtual destructor

	/// <summary>
	/// Get the type of a constraint
	/// </summary>
	public new virtual ConstraintType GetType() => ConstraintType.Constraint;

	/// <summary>
	/// Get the sub type of a constraint
	/// </summary>
	public abstract ConstraintSubType GetSubType();

	/// <summary>
	/// Priority of the constraint when solving. Higher numbers have are more likely to be solved correctly.
	/// Note that if you want a deterministic simulation and you cannot guarantee the order in which constraints are added/removed, you can make the priority for all constraints unique to get a deterministic ordering.
	/// </summary>
	public uint GetConstraintPriority() => _constraintPriority;

	public void SetConstraintPriority(uint priority) => _constraintPriority = priority;

	/// <summary>
	/// Used only when the constraint is active. Override for the number of solver velocity iterations to run, 0 means use the default in PhysicsSettings::mNumVelocitySteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	public void SetNumVelocityStepsOverride(uint n)
	{
		JPH.Assert(n < 256);
		_numVelocityStepsOverride = (byte)n;
	}

	public uint GetNumVelocityStepsOverride() => _numVelocityStepsOverride;

	/// <summary>
	/// Used only when the constraint is active. Override for the number of solver position iterations to run, 0 means use the default in PhysicsSettings::mNumPositionSteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	public void SetNumPositionStepsOverride(uint n)
	{
		JPH.Assert(n < 256);
		_numPositionStepsOverride = (byte)n;
	}

	public uint GetNumPositionStepsOverride() => _numPositionStepsOverride;

	/// <summary>
	/// Enable / disable this constraint. This can e.g. be used to implement a breakable constraint by detecting that the constraint impulse
	/// (see e.g. PointConstraint::GetTotalLambdaPosition) went over a certain limit and then disabling the constraint.
	/// Note that although a disabled constraint will not affect the simulation in any way anymore, it does incur some processing overhead.
	/// Alternatively you can remove a constraint from the constraint manager (which may be more costly if you want to disable the constraint for a short while).
	/// </summary>
	public void SetEnabled(bool enabled) => _enabled = enabled;

	/// <summary>
	/// Test if a constraint is enabled.
	/// </summary>
	public bool GetEnabled() => _enabled;

	/// <summary>
	/// Access to the user data, can be used for anything by the application
	/// </summary>
	public ulong GetUserData() => _userData;

	public void SetUserData(ulong userData) => _userData = userData;

	/// <summary>
	/// Notify the constraint that the shape of a body has changed and that its center of mass has moved by inDeltaCOM.
	/// Bodies don't know which constraints are connected to them so the user is responsible for notifying the relevant constraints when a body changes.
	/// @param inBodyID ID of the body that has changed
	/// @param inDeltaCOM The delta of the center of mass of the body (shape-&gt;GetCenterOfMass() - shape_before_change-&gt;GetCenterOfMass())
	/// </summary>
	public abstract void NotifyShapeChanged(in BodyID bodyID, Vec3 deltaCOM);

	/// <summary>
	/// Notify the system that the configuration of the bodies and/or constraint has changed enough so that the warm start impulses should not be applied the next frame.
	/// You can use this function for example when repositioning a ragdoll through Ragdoll::SetPose in such a way that the orientation of the bodies completely changes so that
	/// the previous frame impulses are no longer a good approximation of what the impulses will be in the next frame. Calling this function when there are no big changes
	/// will result in the constraints being much 'softer' than usual so they are more easily violated (e.g. a long chain of bodies might sag a bit if you call this every frame).
	/// </summary>
	public abstract void ResetWarmStart();

	/// <summary>
	/// @name Solver interface
	/// </summary>
	/// <summary>
	/// @{
	/// </summary>
	public virtual bool IsActive() => _enabled;

	public abstract void SetupVelocityConstraint(float deltaTime);

	public abstract void WarmStartVelocityConstraint(float warmStartImpulseRatio);

	public abstract bool SolveVelocityConstraint(float deltaTime);

	public abstract bool SolvePositionConstraint(float deltaTime, float baumgarte);

	/// <summary>
	/// @}
	/// </summary>

	/// <summary>
	/// Link bodies that are connected by this constraint in the island builder
	/// </summary>
	public abstract void BuildIslands(uint constraintIndex, ref IslandBuilder builder, BodyManager bodyManager);

	/// <summary>
	/// Link bodies that are connected by this constraint in the same split. Returns the split index.
	/// </summary>
	public abstract uint BuildIslandSplits(LargeIslandSplitter splitter);

#if JPH_DEBUG_RENDERER
	// Drawing interface
	public abstract void DrawConstraint(DebugRenderer renderer);

	public virtual void DrawConstraintLimits(DebugRenderer renderer) { }

	public virtual void DrawConstraintReferenceFrame(DebugRenderer renderer) { }

	/// <summary>
	/// Size of constraint when drawing it through the debug renderer
	/// </summary>
	public float GetDrawConstraintSize()
	{
		return _drawConstraintSize;
	}

	public void SetDrawConstraintSize(float size)
	{
		_drawConstraintSize = size;
	}
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// Saving state for replay
	/// </summary>
	public virtual void SaveState(StateRecorder stream) => stream.Write(_enabled);

	/// <summary>
	/// Restoring state for replay
	/// </summary>
	public virtual void RestoreState(StateRecorder stream) => stream.Read(ref _enabled);

	/// <summary>
	/// Debug function to convert a constraint to its settings, note that this will not save to which bodies the constraint is connected to
	/// </summary>
	public abstract ConstraintSettings GetConstraintSettings();

	/// <summary>
	/// Helper function to copy settings back to constraint settings for this base class
	/// </summary>
	internal void ToConstraintSettings(ConstraintSettings settings)
	{
		settings.Enabled = _enabled;
		settings.ConstraintPriority = _constraintPriority;
		settings.NumVelocityStepsOverride = _numVelocityStepsOverride;
		settings.NumPositionStepsOverride = _numPositionStepsOverride;
		settings.UserData = _userData;
#if JPH_DEBUG_RENDERER
		settings.DrawConstraintSize = _drawConstraintSize;
#endif // JPH_DEBUG_RENDERER
	}

#if JPH_DEBUG_RENDERER
	/// <summary>
	/// Size of constraint when drawing it through the debug renderer
	/// </summary>
	internal float _drawConstraintSize;
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// Index that indicates this constraint is not in the constraint manager
	/// </summary>
	internal const uint InvalidConstraintIndex = 0xffffffff;

	/// <summary>
	/// Index in the mConstraints list of the ConstraintManager for easy finding
	/// </summary>
	internal uint _constraintIndex = InvalidConstraintIndex;

	/// <summary>
	/// Priority of the constraint when solving. Higher numbers have are more likely to be solved correctly.
	/// </summary>
	internal uint _constraintPriority = 0;

	/// <summary>
	/// Used only when the constraint is active. Override for the number of solver velocity iterations to run, 0 means use the default in PhysicsSettings::mNumVelocitySteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	internal byte _numVelocityStepsOverride = 0;

	/// <summary>
	/// Used only when the constraint is active. Override for the number of solver position iterations to run, 0 means use the default in PhysicsSettings::mNumPositionSteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	internal byte _numPositionStepsOverride = 0;

	/// <summary>
	/// If this constraint is currently enabled
	/// </summary>
	internal bool _enabled = true;

	/// <summary>
	/// User data value (can be used by application)
	/// </summary>
	internal ulong _userData;
}
