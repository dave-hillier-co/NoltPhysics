// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// A structure that contains the estimated contact and friction impulses and the resulting body velocities
/// </summary>
public struct CollisionEstimationResult
{
	/// <summary>
	/// The estimated linear velocity of body 1 after collision
	/// </summary>
	public Vec3 mLinearVelocity1;

	/// <summary>
	/// The estimated angular velocity of body 1 after collision
	/// </summary>
	public Vec3 mAngularVelocity1;

	/// <summary>
	/// The estimated linear velocity of body 2 after collision
	/// </summary>
	public Vec3 mLinearVelocity2;

	/// <summary>
	/// The estimated angular velocity of body 2 after collision
	/// </summary>
	public Vec3 mAngularVelocity2;

	/// <summary>
	/// Point at which friction was applied (relative to mBaseOffset of the manifold)
	/// </summary>
	public Vec3 mFrictionPoint;

	/// <summary>
	/// Estimated linear friction impulse (kg m / s)
	/// </summary>
	public Vec3 mFrictionImpulse;

	/// <summary>
	/// Estimated angular friction impulse around the world space normal (kg m^2 / s)
	/// </summary>
	public float mAngularFrictionImpulse;

	/// <summary>
	/// Estimated contact impulses (kg m / s)
	/// </summary>
	public StaticArray<float, Storage_64<float>> mContactImpulse;
}

public static partial class JPH
{
	/// <summary>
	/// This function estimates the contact impulses and body velocity changes as a result of a collision.
	/// It can be used in the ContactListener::OnContactAdded to determine the strength of the collision to e.g. play a sound or trigger a particle system.
	/// This function is accurate when two bodies collide but will not be accurate when more than 2 bodies collide at the same time as it does not know about these other collisions.
	///
	/// @param inBody1 Colliding body 1
	/// @param inBody2 Colliding body 2
	/// @param inManifold The collision manifold
	/// @param outResult A structure that contains the estimated contact and friction impulses and the resulting body velocities
	/// @param inContactSettings The contact settings for this contact
	/// @param inMinVelocityForRestitution Minimal velocity required for restitution to be applied (see PhysicsSettings::mMinVelocityForRestitution)
	/// @param inNumIterations Number of iterations to use for the impulse estimation (see PhysicsSettings::mNumVelocitySteps, note you can probably use a lower number for a decent estimate). If you set the number of iterations to 1 then no friction will be calculated.
	/// </summary>
	public static void EstimateCollisionResponse(Body body1, Body body2, in ContactManifold manifold, ref CollisionEstimationResult result, in ContactSettings contactSettings, float minVelocityForRestitution = 1.0f, uint numIterations = 10)
	{
		uint num_points = manifold.mRelativeContactPointsOn1.size();
		JPH.Assert(num_points == manifold.mRelativeContactPointsOn2.size());

		// Calculate friction directions
		Vec3 tangent1 = manifold.mWorldSpaceNormal.GetNormalizedPerpendicular();
		Vec3 tangent2 = manifold.mWorldSpaceNormal.Cross(tangent1);

		// Get body velocities
		EMotionType motion_type1 = body1.GetMotionType();
		MotionProperties motion_properties1 = body1.GetMotionPropertiesUnchecked();
		if (motion_type1 != EMotionType.Static)
		{
			result.mLinearVelocity1 = motion_properties1.GetLinearVelocity();
			result.mAngularVelocity1 = motion_properties1.GetAngularVelocity();
		}
		else
			result.mLinearVelocity1 = result.mAngularVelocity1 = Vec3.sZero();

		EMotionType motion_type2 = body2.GetMotionType();
		MotionProperties motion_properties2 = body2.GetMotionPropertiesUnchecked();
		if (motion_type2 != EMotionType.Static)
		{
			result.mLinearVelocity2 = motion_properties2.GetLinearVelocity();
			result.mAngularVelocity2 = motion_properties2.GetAngularVelocity();
		}
		else
			result.mLinearVelocity2 = result.mAngularVelocity2 = Vec3.sZero();

		if (contactSettings.mIsSensor)
		{
			// Sensors don't have a collision response
			result.mFrictionPoint = Vec3.sZero();
			result.mFrictionImpulse = Vec3.sZero();
			result.mAngularFrictionImpulse = 0.0f;
			result.mContactImpulse.resize(num_points);
			for (uint c = 0; c < num_points; ++c)
				result.mContactImpulse[c] = 0.0f;
			return;
		}

		// Get inverse mass and inertia
		float inv_m1, inv_m2;
		Mat44 inv_i1, inv_i2;
		if (motion_type1 == EMotionType.Dynamic)
		{
			inv_m1 = contactSettings.mInvMassScale1 * motion_properties1.GetInverseMass();
			inv_i1 = contactSettings.mInvInertiaScale1 * body1.GetInverseInertia();
		}
		else
		{
			inv_m1 = 0.0f;
			inv_i1 = Mat44.sZero();
		}

		if (motion_type2 == EMotionType.Dynamic)
		{
			inv_m2 = contactSettings.mInvMassScale2 * motion_properties2.GetInverseMass();
			inv_i2 = contactSettings.mInvInertiaScale2 * body2.GetInverseInertia();
		}
		else
		{
			inv_m2 = 0.0f;
			inv_i2 = Mat44.sZero();
		}

		// Get center of masses relative to the base offset
		Vec3 com1 = (Vec3)(body1.GetCenterOfMassPosition() - manifold.mBaseOffset);
		Vec3 com2 = (Vec3)(body2.GetCenterOfMassPosition() - manifold.mBaseOffset);

		// Initialize the constraint properties
		Span<ContactConstraintPart> contact_constraints = stackalloc ContactConstraintPart[(int)StaticArray<Vec3, Storage_64<Vec3>>.Capacity];
		Vec3 friction_point1 = Vec3.sZero(), friction_point2 = Vec3.sZero();
		for (uint c = 0; c < num_points; ++c)
		{
			Vec3 p1 = manifold.mRelativeContactPointsOn1[c];
			Vec3 p2 = manifold.mRelativeContactPointsOn2[c];

			// Calculate friction lever arm points per body so that the friction lever arm is not perturbed
			// by the normal-direction separation of a speculative contact
			friction_point1 += p1;
			friction_point2 += p2;

			// Calculate contact point relative to com
			Vec3 r1 = p1 - com1;
			Vec3 r2 = p2 - com2;

			// Handle elastic collisions
			float bias = 0.0f;
			if (contactSettings.mCombinedRestitution > 0.0f)
			{
				// Calculate velocity of contact point
				Vec3 relative_velocity = result.mLinearVelocity2 + result.mAngularVelocity2.Cross(r2) - result.mLinearVelocity1 - result.mAngularVelocity1.Cross(r1);
				float normal_velocity = relative_velocity.Dot(manifold.mWorldSpaceNormal);

				// If it is big enough, apply restitution
				if (normal_velocity < -minVelocityForRestitution)
					bias = contactSettings.mCombinedRestitution * normal_velocity;
			}

			// Initialize contact constraint
			ref ContactConstraintPart constraint = ref contact_constraints[(int)c];
			constraint.SetTotalLambda(0.0f);
			constraint.CalculateConstraintProperties(inv_m1, inv_i1, r1, inv_m2, inv_i2, r2, manifold.mWorldSpaceNormal, EMotionType.Dynamic, EMotionType.Dynamic, bias);
		}

		// Calculate distance to friction center for each point
		float num_points_f = (float)num_points;
		friction_point1 /= num_points_f;
		friction_point2 /= num_points_f;
		Span<float> distance_to_friction_center = stackalloc float[(int)StaticArray<Vec3, Storage_64<Vec3>>.Capacity];
		for (uint c = 0; c < num_points; ++c)
		{
			Vec3 delta = manifold.mRelativeContactPointsOn1[c] - friction_point1;
			distance_to_friction_center[(int)c] = (delta - delta.Dot(manifold.mWorldSpaceNormal) * manifold.mWorldSpaceNormal).Length();
		}
		result.mFrictionPoint = 0.5f * (friction_point1 + friction_point2);

		// Initialize friction constraints
		ContactConstraintPart friction1 = new(), friction2 = new();
		AngularFrictionConstraintPart angular_friction = new();
		angular_friction.SetTotalLambda(0.0f);
		friction1.SetTotalLambda(0.0f);
		friction2.SetTotalLambda(0.0f);
		if (contactSettings.mCombinedFriction > 0.0f)
		{
			Vec3 r1 = friction_point1 - com1;
			Vec3 r2 = friction_point2 - com2;

			// Get surface velocity relative to tangents
			Vec3 ws_surface_velocity = contactSettings.mRelativeLinearSurfaceVelocity + contactSettings.mRelativeAngularSurfaceVelocity.Cross(r1);
			float surface_velocity1 = tangent1.Dot(ws_surface_velocity);
			float surface_velocity2 = tangent2.Dot(ws_surface_velocity);

			friction1.CalculateConstraintProperties(inv_m1, inv_i1, r1, inv_m2, inv_i2, r2, tangent1, EMotionType.Dynamic, EMotionType.Dynamic, surface_velocity1);
			friction2.CalculateConstraintProperties(inv_m1, inv_i1, r1, inv_m2, inv_i2, r2, tangent2, EMotionType.Dynamic, EMotionType.Dynamic, surface_velocity2);

			if (num_points > 1)
				angular_friction.CalculateConstraintProperties(inv_i1, inv_i2, manifold.mWorldSpaceNormal, EMotionType.Dynamic, EMotionType.Dynamic, contactSettings.mRelativeAngularSurfaceVelocity.Dot(manifold.mWorldSpaceNormal));
		}

		// If there's only 1 contact point, we only need 1 iteration
		int num_iterations = contactSettings.mCombinedFriction <= 0.0f && num_points == 1 ? 1 : (int)numIterations;

		// Solve iteratively
		for (int iteration = 0; iteration < num_iterations; ++iteration)
		{
			// Solve friction constraints first
			if (contactSettings.mCombinedFriction > 0.0f)
			{
				// Calculate max impulse that can be applied
				float max_linear_lambda = 0.0f, max_angular_lambda = 0.0f;
				for (uint c = 0; c < num_points; ++c)
				{
					float lambda = contact_constraints[(int)c].GetTotalLambda();
					max_linear_lambda += lambda;
					max_angular_lambda += distance_to_friction_center[(int)c] * lambda;
				}
				max_linear_lambda *= contactSettings.mCombinedFriction;
				max_angular_lambda *= contactSettings.mCombinedFriction;

				// Calculate impulse to stop motion in tangential direction
				float lambda1 = friction1.SolveVelocityConstraintGetTotalLambda(result.mLinearVelocity1, result.mAngularVelocity1, result.mLinearVelocity2, result.mAngularVelocity2, tangent1, EMotionType.Dynamic, EMotionType.Dynamic);
				float lambda2 = friction2.SolveVelocityConstraintGetTotalLambda(result.mLinearVelocity1, result.mAngularVelocity1, result.mLinearVelocity2, result.mAngularVelocity2, tangent2, EMotionType.Dynamic, EMotionType.Dynamic);

				// If the total lambda that we will apply is too large, scale it back
				float total_lambda_sq = Square(lambda1) + Square(lambda2);
				if (total_lambda_sq > Square(max_linear_lambda) + FLT_MIN) // ensure total_lambda_sq > FLT_MIN to avoid division by zero in MulRSqrtApproximate
				{
					float scale = MulRSqrtApproximate(max_linear_lambda, total_lambda_sq);
					lambda1 *= scale;
					lambda2 *= scale;
				}

				// Apply the friction impulse
				friction1.SolveVelocityConstraintApplyLambda(ref result.mLinearVelocity1, ref result.mAngularVelocity1, ref result.mLinearVelocity2, ref result.mAngularVelocity2, inv_m1, inv_m2, tangent1, lambda1, EMotionType.Dynamic, EMotionType.Dynamic);
				friction2.SolveVelocityConstraintApplyLambda(ref result.mLinearVelocity1, ref result.mAngularVelocity1, ref result.mLinearVelocity2, ref result.mAngularVelocity2, inv_m1, inv_m2, tangent2, lambda2, EMotionType.Dynamic, EMotionType.Dynamic);

				// Apply angular friction
				if (num_points > 1)
					angular_friction.SolveVelocityConstraint(ref result.mAngularVelocity1, ref result.mAngularVelocity2, manifold.mWorldSpaceNormal, -max_angular_lambda, max_angular_lambda, EMotionType.Dynamic, EMotionType.Dynamic);
			}

			// Solve contact constraints last
			for (uint c = 0; c < num_points; ++c)
				contact_constraints[(int)c].SolveVelocityConstraint(ref result.mLinearVelocity1, ref result.mAngularVelocity1, ref result.mLinearVelocity2, ref result.mAngularVelocity2, inv_m1, inv_m2, manifold.mWorldSpaceNormal, 0.0f, FLT_MAX, EMotionType.Dynamic, EMotionType.Dynamic);
		}

		// Store impulses
		result.mContactImpulse.resize(num_points);
		for (uint c = 0; c < num_points; ++c)
			result.mContactImpulse[c] = contact_constraints[(int)c].GetTotalLambda();
		result.mFrictionImpulse = friction1.GetTotalLambda() * tangent1 + friction2.GetTotalLambda() * tangent2;
		result.mAngularFrictionImpulse = angular_friction.GetTotalLambda();
	}
}
