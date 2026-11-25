// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// class TwoBodyConstraint;

/// <summary>
/// Base class for settings for all constraints that involve 2 bodies
/// </summary>
public abstract class TwoBodyConstraintSettings : ConstraintSettings
{
	/// <summary>
	/// Create an instance of this constraint
	/// You can use Body::sFixedToWorld for inBody1 if you want to attach inBody2 to the world
	/// </summary>
	public abstract TwoBodyConstraint Create(Body inBody1, Body inBody2);
}

/// <summary>
/// Base class for all constraints that involve 2 bodies. Body1 is usually considered the parent, Body2 the child.
/// </summary>
public abstract class TwoBodyConstraint : Constraint
{
	/// <summary>
	/// Constructor
	/// </summary>
	public TwoBodyConstraint(Body inBody1, Body inBody2, TwoBodyConstraintSettings inSettings) : base(inSettings)
	{
		mBody1 = inBody1;
		mBody2 = inBody2;
	}

	/// <summary>
	/// Get the type of a constraint
	/// </summary>
	public override EConstraintType GetType()
	{
		return EConstraintType.TwoBodyConstraint;
	}

	/// <summary>
	/// Solver interface
	/// </summary>
	public override bool IsActive()
	{
		return base.IsActive() && (mBody1.IsActive() || mBody2.IsActive()) && (mBody2.IsDynamic() || mBody1.IsDynamic());
	}
#if JPH_DEBUG_RENDERER
	public override void DrawConstraintReferenceFrame(DebugRenderer inRenderer)
	{
		RMat44 transform1 = mBody1.GetCenterOfMassTransform() * GetConstraintToBody1Matrix();
		RMat44 transform2 = mBody2.GetCenterOfMassTransform() * GetConstraintToBody2Matrix();
		inRenderer.DrawCoordinateSystem(transform1, 1.1f * mDrawConstraintSize);
		inRenderer.DrawCoordinateSystem(transform2, mDrawConstraintSize);
	}
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// Access to the connected bodies
	/// </summary>
	public Body GetBody1()
	{
		return mBody1;
	}

	/// <summary>
	/// Access to the connected bodies
	/// </summary>
	public Body GetBody2()
	{
		return mBody2;
	}

	/// <summary>
	/// Calculates the transform that transforms from constraint space to body 1 space. The first column of the matrix is the primary constraint axis (e.g. the hinge axis / slider direction), second column the secondary etc.
	/// </summary>
	public abstract Mat44 GetConstraintToBody1Matrix();

	/// <summary>
	/// Calculates the transform that transforms from constraint space to body 2 space. The first column of the matrix is the primary constraint axis (e.g. the hinge axis / slider direction), second column the secondary etc.
	/// </summary>
	public abstract Mat44 GetConstraintToBody2Matrix();

	/// <summary>
	/// Link bodies that are connected by this constraint in the island builder
	/// </summary>
	public override void BuildIslands(uint32 inConstraintIndex, ref IslandBuilder ioBuilder, BodyManager inBodyManager)
	{
#if JPH_ENABLE_ASSERTS
		// Validates that a body that is sleeping has zero velocity.
		mBody1.ValidateMotion();
		mBody2.ValidateMotion();
#endif

		bool body1_dynamic = mBody1.IsDynamic();
		bool body2_dynamic = mBody2.IsDynamic();

		// Activate bodies
		Span<BodyID> body_ids = stackalloc BodyID[2];
		int num_bodies = 0;
		if (body1_dynamic && !mBody1.IsActive())
			body_ids[num_bodies++] = mBody1.GetID();
		if (body2_dynamic && !mBody2.IsActive())
			body_ids[num_bodies++] = mBody2.GetID();
		if (num_bodies > 0)
			inBodyManager.ActivateBodies(body_ids[..num_bodies]);

		// Link the two bodies only if both are dynamic. If one of them is static or kinematic they don't need to go into
		// the same simulation island as a constraint cannot affect the velocity of a kinematic body.
		if (body1_dynamic && body2_dynamic)
			ioBuilder.LinkBodies(mBody1.GetIndexInActiveBodiesInternal(), mBody2.GetIndexInActiveBodiesInternal());

		// Link the constraint to the first dynamic body
		if (body1_dynamic)
			ioBuilder.LinkConstraint(inConstraintIndex, mBody1.GetIndexInActiveBodiesInternal());
		else
		{
			JPH.Assert(body2_dynamic);
			ioBuilder.LinkConstraint(inConstraintIndex, mBody2.GetIndexInActiveBodiesInternal());
		}
	}

	/// <summary>
	/// Link bodies that are connected by this constraint in the same split. Returns the split index.
	/// </summary>
	public override uint BuildIslandSplits(ref LargeIslandSplitter ioSplitter)
	{
		return ioSplitter.AssignSplit(mBody1, mBody2);
	}

	/// <summary>
	/// The two bodies involved
	/// </summary>
	protected Body mBody1;
	protected Body mBody2;
}
