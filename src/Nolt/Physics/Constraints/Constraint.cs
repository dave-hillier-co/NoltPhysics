// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Enum to identify constraint type
/// </summary>
public enum EConstraintType
{
	Constraint,
	TwoBodyConstraint,
}

/// <summary>
/// Enum to identify constraint sub type
/// </summary>
public enum EConstraintSubType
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
public enum EConstraintSpace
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
	public virtual void SaveBinaryState(StreamOut inStream)
	{
		SaveBinaryStateConstraintSettings(inStream);
	}

	/// <summary>
	/// Non-virtual body of ConstraintSettings::SaveBinaryState, so derived classes can make the C++ qualified call that skips intermediate overrides
	/// </summary>
	protected void SaveBinaryStateConstraintSettings(StreamOut inStream)
	{
		inStream.Write(PortRTTI.GetHash(GetType()));
		inStream.Write(mEnabled);
		inStream.Write(mDrawConstraintSize);
		inStream.Write(mConstraintPriority);
		inStream.Write(mNumVelocityStepsOverride);
		inStream.Write(mNumPositionStepsOverride);
	}

	/// <summary>
	/// Creates a constraint of the correct type and restores its contents from the binary stream inStream.
	/// </summary>
	public static Result<ConstraintSettings> sRestoreFromBinaryState(StreamIn inStream)
	{
		return StreamUtils.RestoreObject<ConstraintSettings>(inStream, (ConstraintSettings inObject, StreamIn inRestoreStream) => inObject.RestoreBinaryState(inRestoreStream));
	}

	/// <summary>
	/// If this constraint is enabled initially. Use Constraint::SetEnabled to toggle after creation.
	/// </summary>
	[Serialize(0)]
	public bool mEnabled = true;

	/// <summary>
	/// Priority of the constraint when solving. Higher numbers are more likely to be solved correctly.
	/// Note that if you want a deterministic simulation and you cannot guarantee the order in which constraints are added/removed, you can make the priority for all constraints unique to get a deterministic ordering.
	/// </summary>
	[Serialize(2)]
	public uint32 mConstraintPriority = 0;

	/// <summary>
	/// Used only when the constraint is active. Override for the number of solver velocity iterations to run, 0 means use the default in PhysicsSettings::mNumVelocitySteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	[Serialize(3)]
	public uint mNumVelocityStepsOverride = 0;

	/// <summary>
	/// Used only when the constraint is active. Override for the number of solver position iterations to run, 0 means use the default in PhysicsSettings::mNumPositionSteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	[Serialize(4)]
	public uint mNumPositionStepsOverride = 0;

	/// <summary>
	/// Size of constraint when drawing it through the debug renderer
	/// </summary>
	[Serialize(1)]
	public float mDrawConstraintSize = 1.0f;

	/// <summary>
	/// User data value (can be used by application)
	/// </summary>
	[Serialize(5)]
	public uint64 mUserData = 0;

	/// <summary>
	/// Don't allow (copy) constructing this base class, but allow derived classes to (copy) construct themselves
	/// </summary>
	// ConstraintSettings() = default;
	// ConstraintSettings(const ConstraintSettings &) = default;
	// ConstraintSettings &		operator = (const ConstraintSettings &) = default;

	/// <summary>
	/// This function should not be called directly, it is used by sRestoreFromBinaryState.
	/// </summary>
	protected virtual void RestoreBinaryState(StreamIn inStream)
	{
		RestoreBinaryStateConstraintSettings(inStream);
	}

	/// <summary>
	/// Non-virtual body of ConstraintSettings::RestoreBinaryState, so derived classes can make the C++ qualified call that skips intermediate overrides
	/// </summary>
	protected void RestoreBinaryStateConstraintSettings(StreamIn inStream)
	{
		// Type hash read by sRestoreFromBinaryState
		inStream.Read(ref mEnabled);
		inStream.Read(ref mDrawConstraintSize);
		inStream.Read(ref mConstraintPriority);
		inStream.Read(ref mNumVelocityStepsOverride);
		inStream.Read(ref mNumPositionStepsOverride);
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
	public Constraint(ConstraintSettings inSettings)
	{
#if JPH_DEBUG_RENDERER
		mDrawConstraintSize = inSettings.mDrawConstraintSize;
#endif // JPH_DEBUG_RENDERER
		mConstraintPriority = inSettings.mConstraintPriority;
		mNumVelocityStepsOverride = (uint8)inSettings.mNumVelocityStepsOverride;
		mNumPositionStepsOverride = (uint8)inSettings.mNumPositionStepsOverride;
		mEnabled = inSettings.mEnabled;
		mUserData = inSettings.mUserData;

		JPH.Assert(inSettings.mNumVelocityStepsOverride < 256);
		JPH.Assert(inSettings.mNumPositionStepsOverride < 256);
	}

	// Virtual destructor

	/// <summary>
	/// Get the type of a constraint
	/// </summary>
	public new virtual EConstraintType GetType()
	{
		return EConstraintType.Constraint;
	}

	/// <summary>
	/// Get the sub type of a constraint
	/// </summary>
	public abstract EConstraintSubType GetSubType();

	/// <summary>
	/// Priority of the constraint when solving. Higher numbers have are more likely to be solved correctly.
	/// Note that if you want a deterministic simulation and you cannot guarantee the order in which constraints are added/removed, you can make the priority for all constraints unique to get a deterministic ordering.
	/// </summary>
	public uint32 GetConstraintPriority()
	{
		return mConstraintPriority;
	}

	public void SetConstraintPriority(uint32 inPriority)
	{
		mConstraintPriority = inPriority;
	}

	/// <summary>
	/// Used only when the constraint is active. Override for the number of solver velocity iterations to run, 0 means use the default in PhysicsSettings::mNumVelocitySteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	public void SetNumVelocityStepsOverride(uint inN)
	{
		JPH.Assert(inN < 256);
		mNumVelocityStepsOverride = (uint8)inN;
	}

	public uint GetNumVelocityStepsOverride()
	{
		return mNumVelocityStepsOverride;
	}

	/// <summary>
	/// Used only when the constraint is active. Override for the number of solver position iterations to run, 0 means use the default in PhysicsSettings::mNumPositionSteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	public void SetNumPositionStepsOverride(uint inN)
	{
		JPH.Assert(inN < 256);
		mNumPositionStepsOverride = (uint8)inN;
	}

	public uint GetNumPositionStepsOverride()
	{
		return mNumPositionStepsOverride;
	}

	/// <summary>
	/// Enable / disable this constraint. This can e.g. be used to implement a breakable constraint by detecting that the constraint impulse
	/// (see e.g. PointConstraint::GetTotalLambdaPosition) went over a certain limit and then disabling the constraint.
	/// Note that although a disabled constraint will not affect the simulation in any way anymore, it does incur some processing overhead.
	/// Alternatively you can remove a constraint from the constraint manager (which may be more costly if you want to disable the constraint for a short while).
	/// </summary>
	public void SetEnabled(bool inEnabled)
	{
		mEnabled = inEnabled;
	}

	/// <summary>
	/// Test if a constraint is enabled.
	/// </summary>
	public bool GetEnabled()
	{
		return mEnabled;
	}

	/// <summary>
	/// Access to the user data, can be used for anything by the application
	/// </summary>
	public uint64 GetUserData()
	{
		return mUserData;
	}

	public void SetUserData(uint64 inUserData)
	{
		mUserData = inUserData;
	}

	/// <summary>
	/// Notify the constraint that the shape of a body has changed and that its center of mass has moved by inDeltaCOM.
	/// Bodies don't know which constraints are connected to them so the user is responsible for notifying the relevant constraints when a body changes.
	/// @param inBodyID ID of the body that has changed
	/// @param inDeltaCOM The delta of the center of mass of the body (shape-&gt;GetCenterOfMass() - shape_before_change-&gt;GetCenterOfMass())
	/// </summary>
	public abstract void NotifyShapeChanged(in BodyID inBodyID, Vec3Arg inDeltaCOM);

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
	public virtual bool IsActive()
	{
		return mEnabled;
	}

	public abstract void SetupVelocityConstraint(float inDeltaTime);

	public abstract void WarmStartVelocityConstraint(float inWarmStartImpulseRatio);

	public abstract bool SolveVelocityConstraint(float inDeltaTime);

	public abstract bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte);

	/// <summary>
	/// @}
	/// </summary>

	/// <summary>
	/// Link bodies that are connected by this constraint in the island builder
	/// </summary>
	public abstract void BuildIslands(uint32 inConstraintIndex, ref IslandBuilder ioBuilder, BodyManager inBodyManager);

	/// <summary>
	/// Link bodies that are connected by this constraint in the same split. Returns the split index.
	/// </summary>
	public abstract uint BuildIslandSplits(LargeIslandSplitter ioSplitter);

#if JPH_DEBUG_RENDERER
	// Drawing interface
	public abstract void DrawConstraint(DebugRenderer inRenderer);

	public virtual void DrawConstraintLimits(DebugRenderer inRenderer) { }

	public virtual void DrawConstraintReferenceFrame(DebugRenderer inRenderer) { }

	/// <summary>
	/// Size of constraint when drawing it through the debug renderer
	/// </summary>
	public float GetDrawConstraintSize()
	{
		return mDrawConstraintSize;
	}

	public void SetDrawConstraintSize(float inSize)
	{
		mDrawConstraintSize = inSize;
	}
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// Saving state for replay
	/// </summary>
	public virtual void SaveState(StateRecorder inStream)
	{
		inStream.Write(mEnabled);
	}

	/// <summary>
	/// Restoring state for replay
	/// </summary>
	public virtual void RestoreState(StateRecorder inStream)
	{
		inStream.Read(ref mEnabled);
	}

	/// <summary>
	/// Debug function to convert a constraint to its settings, note that this will not save to which bodies the constraint is connected to
	/// </summary>
	public abstract ConstraintSettings GetConstraintSettings();

	/// <summary>
	/// Helper function to copy settings back to constraint settings for this base class
	/// </summary>
	internal void ToConstraintSettings(ConstraintSettings outSettings)
	{
		outSettings.mEnabled = mEnabled;
		outSettings.mConstraintPriority = mConstraintPriority;
		outSettings.mNumVelocityStepsOverride = mNumVelocityStepsOverride;
		outSettings.mNumPositionStepsOverride = mNumPositionStepsOverride;
		outSettings.mUserData = mUserData;
#if JPH_DEBUG_RENDERER
		outSettings.mDrawConstraintSize = mDrawConstraintSize;
#endif // JPH_DEBUG_RENDERER
	}

#if JPH_DEBUG_RENDERER
	/// <summary>
	/// Size of constraint when drawing it through the debug renderer
	/// </summary>
	internal float mDrawConstraintSize;
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// Index that indicates this constraint is not in the constraint manager
	/// </summary>
	internal const uint32 cInvalidConstraintIndex = 0xffffffff;

	/// <summary>
	/// Index in the mConstraints list of the ConstraintManager for easy finding
	/// </summary>
	internal uint32 mConstraintIndex = cInvalidConstraintIndex;

	/// <summary>
	/// Priority of the constraint when solving. Higher numbers have are more likely to be solved correctly.
	/// </summary>
	internal uint32 mConstraintPriority = 0;

	/// <summary>
	/// Used only when the constraint is active. Override for the number of solver velocity iterations to run, 0 means use the default in PhysicsSettings::mNumVelocitySteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	internal uint8 mNumVelocityStepsOverride = 0;

	/// <summary>
	/// Used only when the constraint is active. Override for the number of solver position iterations to run, 0 means use the default in PhysicsSettings::mNumPositionSteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	internal uint8 mNumPositionStepsOverride = 0;

	/// <summary>
	/// If this constraint is currently enabled
	/// </summary>
	internal bool mEnabled = true;

	/// <summary>
	/// User data value (can be used by application)
	/// </summary>
	internal uint64 mUserData;
}
