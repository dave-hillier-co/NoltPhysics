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
	public abstract TwoBodyConstraint Create(Body body1, Body body2);
}

/// <summary>
/// Base class for all constraints that involve 2 bodies. Body1 is usually considered the parent, Body2 the child.
/// </summary>
public abstract class TwoBodyConstraint : Constraint
{
	/// <summary>
	/// Constructor
	/// </summary>
	public TwoBodyConstraint(Body body1, Body body2, TwoBodyConstraintSettings settings) : base(settings)
	{
		Body1 = body1;
		Body2 = body2;
	}

	/// <summary>
	/// Get the type of a constraint
	/// </summary>
	public override ConstraintType GetType() => ConstraintType.TwoBodyConstraint;

	/// <summary>
	/// Solver interface
	/// </summary>
	public override bool IsActive() => base.IsActive() && (Body1.IsActive() || Body2.IsActive()) && (Body2.IsDynamic() || Body1.IsDynamic());
#if JPH_DEBUG_RENDERER
	public override void DrawConstraintReferenceFrame(DebugRenderer renderer)
	{
		RMat44 transform1 = Body1.GetCenterOfMassTransform() * GetConstraintToBody1Matrix();
		RMat44 transform2 = Body2.GetCenterOfMassTransform() * GetConstraintToBody2Matrix();
		renderer.DrawCoordinateSystem(transform1, 1.1f * _drawConstraintSize);
		renderer.DrawCoordinateSystem(transform2, _drawConstraintSize);
	}
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// Access to the connected bodies
	/// </summary>
	public Body GetBody1() => Body1;

	/// <summary>
	/// Access to the connected bodies
	/// </summary>
	public Body GetBody2() => Body2;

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
	public override void BuildIslands(uint constraintIndex, ref IslandBuilder builder, BodyManager bodyManager)
	{
#if JPH_ENABLE_ASSERTS
		// Validates that a body that is sleeping has zero velocity.
		Body1.ValidateMotion();
		Body2.ValidateMotion();
#endif

		bool body1Dynamic = Body1.IsDynamic();
		bool body2Dynamic = Body2.IsDynamic();

		// Activate bodies
		Span<BodyID> bodyIds = stackalloc BodyID[2];
		int numBodies = 0;
		if (body1Dynamic && !Body1.IsActive())
			bodyIds[numBodies++] = Body1.GetID();
		if (body2Dynamic && !Body2.IsActive())
			bodyIds[numBodies++] = Body2.GetID();
		if (numBodies > 0)
			bodyManager.ActivateBodies(bodyIds[..numBodies]);

		// Link the two bodies only if both are dynamic. If one of them is static or kinematic they don't need to go into
		// the same simulation island as a constraint cannot affect the velocity of a kinematic body.
		if (body1Dynamic && body2Dynamic)
			builder.LinkBodies(Body1.GetIndexInActiveBodiesInternal(), Body2.GetIndexInActiveBodiesInternal());

		// Link the constraint to the first dynamic body
		if (body1Dynamic)
			builder.LinkConstraint(constraintIndex, Body1.GetIndexInActiveBodiesInternal());
		else
		{
			JPH.Assert(body2Dynamic);
			builder.LinkConstraint(constraintIndex, Body2.GetIndexInActiveBodiesInternal());
		}
	}

	/// <summary>
	/// Link bodies that are connected by this constraint in the same split. Returns the split index.
	/// </summary>
	public override uint BuildIslandSplits(LargeIslandSplitter splitter) => splitter.AssignSplit(Body1, Body2);

	/// <summary>
	/// The two bodies involved
	/// </summary>
	protected Body Body1;
	protected Body Body2;
}
