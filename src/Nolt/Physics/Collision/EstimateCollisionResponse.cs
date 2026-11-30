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
	public Vec3 LinearVelocity1;

	/// <summary>
	/// The estimated angular velocity of body 1 after collision
	/// </summary>
	public Vec3 AngularVelocity1;

	/// <summary>
	/// The estimated linear velocity of body 2 after collision
	/// </summary>
	public Vec3 LinearVelocity2;

	/// <summary>
	/// The estimated angular velocity of body 2 after collision
	/// </summary>
	public Vec3 AngularVelocity2;

	/// <summary>
	/// Point at which friction was applied (relative to BaseOffset of the manifold)
	/// </summary>
	public Vec3 FrictionPoint;

	/// <summary>
	/// Estimated linear friction impulse (kg m / s)
	/// </summary>
	public Vec3 FrictionImpulse;

	/// <summary>
	/// Estimated angular friction impulse around the world space normal (kg m^2 / s)
	/// </summary>
	public float AngularFrictionImpulse;

	/// <summary>
	/// Estimated contact impulses (kg m / s)
	/// </summary>
	public StaticArray<float, Storage_64<float>> ContactImpulse;
}

public static partial class JPH
{
	/// <summary>
	/// This function estimates the contact impulses and body velocity changes as a result of a collision.
	/// It can be used in the ContactListener::OnContactAdded to determine the strength of the collision to e.g. play a sound or trigger a particle system.
	/// This function is accurate when two bodies collide but will not be accurate when more than 2 bodies collide at the same time as it does not know about these other collisions.
	///
	/// </summary>
	/// <param name="body1">Colliding body 1</param>
	/// <param name="body2">Colliding body 2</param>
	/// <param name="manifold">The collision manifold</param>
	/// <param name="result">A structure that contains the estimated contact and friction impulses and the resulting body velocities</param>
	/// <param name="contactSettings">The contact settings for this contact</param>
	/// <param name="minVelocityForRestitution">Minimal velocity required for restitution to be applied (see PhysicsSettings::mMinVelocityForRestitution)</param>
	/// <param name="numIterations">Number of iterations to use for the impulse estimation (see PhysicsSettings::mNumVelocitySteps, note you can probably use a lower number for a decent estimate). If you set the number of iterations to 1 then no friction will be calculated.</param>
	public static void EstimateCollisionResponse(Body body1, Body body2, in ContactManifold manifold, ref CollisionEstimationResult result, in ContactSettings contactSettings, float minVelocityForRestitution = 1.0f, uint numIterations = 10)
	{
		uint numPoints = manifold.RelativeContactPointsOn1.size();
		JPH.Assert(numPoints == manifold.RelativeContactPointsOn2.size());

		// Calculate friction directions
		Vec3 tangent1 = manifold.WorldSpaceNormal.GetNormalizedPerpendicular();
		Vec3 tangent2 = manifold.WorldSpaceNormal.Cross(tangent1);

		// Get body velocities
		MotionType motionType1 = body1.GetMotionType();
		MotionProperties motionProperties1 = body1.MotionPropertiesUnchecked;
		if (motionType1 != MotionType.Static)
		{
			result.LinearVelocity1 = motionProperties1.GetLinearVelocity();
			result.AngularVelocity1 = motionProperties1.GetAngularVelocity();
		}
		else
			result.LinearVelocity1 = result.AngularVelocity1 = Vec3.Zero();

		MotionType motionType2 = body2.GetMotionType();
		MotionProperties motionProperties2 = body2.MotionPropertiesUnchecked;
		if (motionType2 != MotionType.Static)
		{
			result.LinearVelocity2 = motionProperties2.GetLinearVelocity();
			result.AngularVelocity2 = motionProperties2.GetAngularVelocity();
		}
		else
			result.LinearVelocity2 = result.AngularVelocity2 = Vec3.Zero();

		if (contactSettings.IsSensor)
		{
			// Sensors don't have a collision response
			result.FrictionPoint = Vec3.Zero();
			result.FrictionImpulse = Vec3.Zero();
			result.AngularFrictionImpulse = 0.0f;
			result.ContactImpulse.resize(numPoints);
			for (uint c = 0; c < numPoints; ++c)
				result.ContactImpulse[c] = 0.0f;
			return;
		}

		// Get inverse mass and inertia
		float invM1, invM2;
		Mat44 invI1, invI2;
		if (motionType1 == MotionType.Dynamic)
		{
			invM1 = contactSettings.InvMassScale1 * motionProperties1.GetInverseMass();
			invI1 = contactSettings.InvInertiaScale1 * body1.GetInverseInertia();
		}
		else
		{
			invM1 = 0.0f;
			invI1 = Mat44.Zero();
		}

		if (motionType2 == MotionType.Dynamic)
		{
			invM2 = contactSettings.InvMassScale2 * motionProperties2.GetInverseMass();
			invI2 = contactSettings.InvInertiaScale2 * body2.GetInverseInertia();
		}
		else
		{
			invM2 = 0.0f;
			invI2 = Mat44.Zero();
		}

		// Get center of masses relative to the base offset
		Vec3 com1 = (Vec3)(body1.GetCenterOfMassPosition() - manifold.BaseOffset);
		Vec3 com2 = (Vec3)(body2.GetCenterOfMassPosition() - manifold.BaseOffset);

		// Initialize the constraint properties
		Span<ContactConstraintPart> contactConstraints = stackalloc ContactConstraintPart[(int)StaticArray<Vec3, Storage_64<Vec3>>.Capacity];
		Vec3 frictionPoint1 = Vec3.Zero(), frictionPoint2 = Vec3.Zero();
		for (uint c = 0; c < numPoints; ++c)
		{
			Vec3 p1 = manifold.RelativeContactPointsOn1[c];
			Vec3 p2 = manifold.RelativeContactPointsOn2[c];

			// Calculate friction lever arm points per body so that the friction lever arm is not perturbed
			// by the normal-direction separation of a speculative contact
			frictionPoint1 += p1;
			frictionPoint2 += p2;

			// Calculate contact point relative to com
			Vec3 r1 = p1 - com1;
			Vec3 r2 = p2 - com2;

			// Handle elastic collisions
			float bias = 0.0f;
			if (contactSettings.CombinedRestitution > 0.0f)
			{
				// Calculate velocity of contact point
				Vec3 relativeVelocity = result.LinearVelocity2 + result.AngularVelocity2.Cross(r2) - result.LinearVelocity1 - result.AngularVelocity1.Cross(r1);
				float normalVelocity = relativeVelocity.Dot(manifold.WorldSpaceNormal);

				// If it is big enough, apply restitution
				if (normalVelocity < -minVelocityForRestitution)
					bias = contactSettings.CombinedRestitution * normalVelocity;
			}

			// Initialize contact constraint
			ref ContactConstraintPart constraint = ref contactConstraints[(int)c];
			constraint.SetTotalLambda(0.0f);
			constraint.CalculateConstraintProperties(invM1, invI1, r1, invM2, invI2, r2, manifold.WorldSpaceNormal, MotionType.Dynamic, MotionType.Dynamic, bias);
		}

		// Calculate distance to friction center for each point
		float numPointsF = (float)numPoints;
		frictionPoint1 /= numPointsF;
		frictionPoint2 /= numPointsF;
		Span<float> distanceToFrictionCenter = stackalloc float[(int)StaticArray<Vec3, Storage_64<Vec3>>.Capacity];
		for (uint c = 0; c < numPoints; ++c)
		{
			Vec3 delta = manifold.RelativeContactPointsOn1[c] - frictionPoint1;
			distanceToFrictionCenter[(int)c] = (delta - delta.Dot(manifold.WorldSpaceNormal) * manifold.WorldSpaceNormal).Length();
		}
		result.FrictionPoint = 0.5f * (frictionPoint1 + frictionPoint2);

		// Initialize friction constraints
		ContactConstraintPart friction1 = new(), friction2 = new();
		AngularFrictionConstraintPart angularFriction = new();
		angularFriction.SetTotalLambda(0.0f);
		friction1.SetTotalLambda(0.0f);
		friction2.SetTotalLambda(0.0f);
		if (contactSettings.CombinedFriction > 0.0f)
		{
			Vec3 r1 = frictionPoint1 - com1;
			Vec3 r2 = frictionPoint2 - com2;

			// Get surface velocity relative to tangents
			Vec3 wsSurfaceVelocity = contactSettings.RelativeLinearSurfaceVelocity + contactSettings.RelativeAngularSurfaceVelocity.Cross(r1);
			float surfaceVelocity1 = tangent1.Dot(wsSurfaceVelocity);
			float surfaceVelocity2 = tangent2.Dot(wsSurfaceVelocity);

			friction1.CalculateConstraintProperties(invM1, invI1, r1, invM2, invI2, r2, tangent1, MotionType.Dynamic, MotionType.Dynamic, surfaceVelocity1);
			friction2.CalculateConstraintProperties(invM1, invI1, r1, invM2, invI2, r2, tangent2, MotionType.Dynamic, MotionType.Dynamic, surfaceVelocity2);

			if (numPoints > 1)
				angularFriction.CalculateConstraintProperties(invI1, invI2, manifold.WorldSpaceNormal, MotionType.Dynamic, MotionType.Dynamic, contactSettings.RelativeAngularSurfaceVelocity.Dot(manifold.WorldSpaceNormal));
		}

		// If there's only 1 contact point, we only need 1 iteration
		int num_iterations = contactSettings.CombinedFriction <= 0.0f && numPoints == 1 ? 1 : (int)numIterations;

		// Solve iteratively
		for (int iteration = 0; iteration < num_iterations; ++iteration)
		{
			// Solve friction constraints first
			if (contactSettings.CombinedFriction > 0.0f)
			{
				// Calculate max impulse that can be applied
				float maxLinearLambda = 0.0f, maxAngularLambda = 0.0f;
				for (uint c = 0; c < numPoints; ++c)
				{
					float lambda = contactConstraints[(int)c].TotalLambda;
					maxLinearLambda += lambda;
					maxAngularLambda += distanceToFrictionCenter[(int)c] * lambda;
				}
				maxLinearLambda *= contactSettings.CombinedFriction;
				maxAngularLambda *= contactSettings.CombinedFriction;

				// Calculate impulse to stop motion in tangential direction
				float lambda1 = friction1.SolveVelocityConstraintGetTotalLambda(result.LinearVelocity1, result.AngularVelocity1, result.LinearVelocity2, result.AngularVelocity2, tangent1, MotionType.Dynamic, MotionType.Dynamic);
				float lambda2 = friction2.SolveVelocityConstraintGetTotalLambda(result.LinearVelocity1, result.AngularVelocity1, result.LinearVelocity2, result.AngularVelocity2, tangent2, MotionType.Dynamic, MotionType.Dynamic);

				// If the total lambda that we will apply is too large, scale it back
				float totalLambdaSq = Square(lambda1) + Square(lambda2);
				if (totalLambdaSq > Square(maxLinearLambda) + FLT_MIN) // ensure total_lambda_sq > FLT_MIN to avoid division by zero in MulRSqrtApproximate
				{
					float scale = MulRSqrtApproximate(maxLinearLambda, totalLambdaSq);
					lambda1 *= scale;
					lambda2 *= scale;
				}

				// Apply the friction impulse
				friction1.SolveVelocityConstraintApplyLambda(ref result.LinearVelocity1, ref result.AngularVelocity1, ref result.LinearVelocity2, ref result.AngularVelocity2, invM1, invM2, tangent1, lambda1, MotionType.Dynamic, MotionType.Dynamic);
				friction2.SolveVelocityConstraintApplyLambda(ref result.LinearVelocity1, ref result.AngularVelocity1, ref result.LinearVelocity2, ref result.AngularVelocity2, invM1, invM2, tangent2, lambda2, MotionType.Dynamic, MotionType.Dynamic);

				// Apply angular friction
				if (numPoints > 1)
					angularFriction.SolveVelocityConstraint(ref result.AngularVelocity1, ref result.AngularVelocity2, manifold.WorldSpaceNormal, -maxAngularLambda, maxAngularLambda, MotionType.Dynamic, MotionType.Dynamic);
			}

			// Solve contact constraints last
			for (uint c = 0; c < numPoints; ++c)
				contactConstraints[(int)c].SolveVelocityConstraint(ref result.LinearVelocity1, ref result.AngularVelocity1, ref result.LinearVelocity2, ref result.AngularVelocity2, invM1, invM2, manifold.WorldSpaceNormal, 0.0f, FLT_MAX, MotionType.Dynamic, MotionType.Dynamic);
		}

		// Store impulses
		result.ContactImpulse.resize(numPoints);
		for (uint c = 0; c < numPoints; ++c)
			result.ContactImpulse[c] = contactConstraints[(int)c].TotalLambda;
		result.FrictionImpulse = friction1.TotalLambda * tangent1 + friction2.TotalLambda * tangent2;
		result.AngularFrictionImpulse = angularFriction.TotalLambda;
	}
}
