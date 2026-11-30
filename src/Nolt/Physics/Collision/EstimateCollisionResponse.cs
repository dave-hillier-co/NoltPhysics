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
		uint numPoints = manifold.mRelativeContactPointsOn1.size();
		JPH.Assert(numPoints == manifold.mRelativeContactPointsOn2.size());

		// Calculate friction directions
		Vec3 tangent1 = manifold.mWorldSpaceNormal.GetNormalizedPerpendicular();
		Vec3 tangent2 = manifold.mWorldSpaceNormal.Cross(tangent1);

		// Get body velocities
		EMotionType motionType1 = body1.GetMotionType();
		MotionProperties motionProperties1 = body1.GetMotionPropertiesUnchecked();
		if (motionType1 != EMotionType.Static)
		{
			result.mLinearVelocity1 = motionProperties1.GetLinearVelocity();
			result.mAngularVelocity1 = motionProperties1.GetAngularVelocity();
		}
		else
			result.mLinearVelocity1 = result.mAngularVelocity1 = Vec3.sZero();

		EMotionType motionType2 = body2.GetMotionType();
		MotionProperties motionProperties2 = body2.GetMotionPropertiesUnchecked();
		if (motionType2 != EMotionType.Static)
		{
			result.mLinearVelocity2 = motionProperties2.GetLinearVelocity();
			result.mAngularVelocity2 = motionProperties2.GetAngularVelocity();
		}
		else
			result.mLinearVelocity2 = result.mAngularVelocity2 = Vec3.sZero();

		if (contactSettings.mIsSensor)
		{
			// Sensors don't have a collision response
			result.mFrictionPoint = Vec3.sZero();
			result.mFrictionImpulse = Vec3.sZero();
			result.mAngularFrictionImpulse = 0.0f;
			result.mContactImpulse.resize(numPoints);
			for (uint c = 0; c < numPoints; ++c)
				result.mContactImpulse[c] = 0.0f;
			return;
		}

		// Get inverse mass and inertia
		float invM1, invM2;
		Mat44 invI1, invI2;
		if (motionType1 == EMotionType.Dynamic)
		{
			invM1 = contactSettings.mInvMassScale1 * motionProperties1.GetInverseMass();
			invI1 = contactSettings.mInvInertiaScale1 * body1.GetInverseInertia();
		}
		else
		{
			invM1 = 0.0f;
			invI1 = Mat44.sZero();
		}

		if (motionType2 == EMotionType.Dynamic)
		{
			invM2 = contactSettings.mInvMassScale2 * motionProperties2.GetInverseMass();
			invI2 = contactSettings.mInvInertiaScale2 * body2.GetInverseInertia();
		}
		else
		{
			invM2 = 0.0f;
			invI2 = Mat44.sZero();
		}

		// Get center of masses relative to the base offset
		Vec3 com1 = (Vec3)(body1.GetCenterOfMassPosition() - manifold.mBaseOffset);
		Vec3 com2 = (Vec3)(body2.GetCenterOfMassPosition() - manifold.mBaseOffset);

		// Initialize the constraint properties
		Span<ContactConstraintPart> contactConstraints = stackalloc ContactConstraintPart[(int)StaticArray<Vec3, Storage_64<Vec3>>.Capacity];
		Vec3 frictionPoint1 = Vec3.sZero(), frictionPoint2 = Vec3.sZero();
		for (uint c = 0; c < numPoints; ++c)
		{
			Vec3 p1 = manifold.mRelativeContactPointsOn1[c];
			Vec3 p2 = manifold.mRelativeContactPointsOn2[c];

			// Calculate friction lever arm points per body so that the friction lever arm is not perturbed
			// by the normal-direction separation of a speculative contact
			frictionPoint1 += p1;
			frictionPoint2 += p2;

			// Calculate contact point relative to com
			Vec3 r1 = p1 - com1;
			Vec3 r2 = p2 - com2;

			// Handle elastic collisions
			float bias = 0.0f;
			if (contactSettings.mCombinedRestitution > 0.0f)
			{
				// Calculate velocity of contact point
				Vec3 relativeVelocity = result.mLinearVelocity2 + result.mAngularVelocity2.Cross(r2) - result.mLinearVelocity1 - result.mAngularVelocity1.Cross(r1);
				float normalVelocity = relativeVelocity.Dot(manifold.mWorldSpaceNormal);

				// If it is big enough, apply restitution
				if (normalVelocity < -minVelocityForRestitution)
					bias = contactSettings.mCombinedRestitution * normalVelocity;
			}

			// Initialize contact constraint
			ref ContactConstraintPart constraint = ref contactConstraints[(int)c];
			constraint.SetTotalLambda(0.0f);
			constraint.CalculateConstraintProperties(invM1, invI1, r1, invM2, invI2, r2, manifold.mWorldSpaceNormal, EMotionType.Dynamic, EMotionType.Dynamic, bias);
		}

		// Calculate distance to friction center for each point
		float numPointsF = (float)numPoints;
		frictionPoint1 /= numPointsF;
		frictionPoint2 /= numPointsF;
		Span<float> distanceToFrictionCenter = stackalloc float[(int)StaticArray<Vec3, Storage_64<Vec3>>.Capacity];
		for (uint c = 0; c < numPoints; ++c)
		{
			Vec3 delta = manifold.mRelativeContactPointsOn1[c] - frictionPoint1;
			distanceToFrictionCenter[(int)c] = (delta - delta.Dot(manifold.mWorldSpaceNormal) * manifold.mWorldSpaceNormal).Length();
		}
		result.mFrictionPoint = 0.5f * (frictionPoint1 + frictionPoint2);

		// Initialize friction constraints
		ContactConstraintPart friction1 = new(), friction2 = new();
		AngularFrictionConstraintPart angularFriction = new();
		angularFriction.SetTotalLambda(0.0f);
		friction1.SetTotalLambda(0.0f);
		friction2.SetTotalLambda(0.0f);
		if (contactSettings.mCombinedFriction > 0.0f)
		{
			Vec3 r1 = frictionPoint1 - com1;
			Vec3 r2 = frictionPoint2 - com2;

			// Get surface velocity relative to tangents
			Vec3 wsSurfaceVelocity = contactSettings.mRelativeLinearSurfaceVelocity + contactSettings.mRelativeAngularSurfaceVelocity.Cross(r1);
			float surfaceVelocity1 = tangent1.Dot(wsSurfaceVelocity);
			float surfaceVelocity2 = tangent2.Dot(wsSurfaceVelocity);

			friction1.CalculateConstraintProperties(invM1, invI1, r1, invM2, invI2, r2, tangent1, EMotionType.Dynamic, EMotionType.Dynamic, surfaceVelocity1);
			friction2.CalculateConstraintProperties(invM1, invI1, r1, invM2, invI2, r2, tangent2, EMotionType.Dynamic, EMotionType.Dynamic, surfaceVelocity2);

			if (numPoints > 1)
				angularFriction.CalculateConstraintProperties(invI1, invI2, manifold.mWorldSpaceNormal, EMotionType.Dynamic, EMotionType.Dynamic, contactSettings.mRelativeAngularSurfaceVelocity.Dot(manifold.mWorldSpaceNormal));
		}

		// If there's only 1 contact point, we only need 1 iteration
		int num_iterations = contactSettings.mCombinedFriction <= 0.0f && numPoints == 1 ? 1 : (int)numIterations;

		// Solve iteratively
		for (int iteration = 0; iteration < num_iterations; ++iteration)
		{
			// Solve friction constraints first
			if (contactSettings.mCombinedFriction > 0.0f)
			{
				// Calculate max impulse that can be applied
				float maxLinearLambda = 0.0f, maxAngularLambda = 0.0f;
				for (uint c = 0; c < numPoints; ++c)
				{
					float lambda = contactConstraints[(int)c].GetTotalLambda();
					maxLinearLambda += lambda;
					maxAngularLambda += distanceToFrictionCenter[(int)c] * lambda;
				}
				maxLinearLambda *= contactSettings.mCombinedFriction;
				maxAngularLambda *= contactSettings.mCombinedFriction;

				// Calculate impulse to stop motion in tangential direction
				float lambda1 = friction1.SolveVelocityConstraintGetTotalLambda(result.mLinearVelocity1, result.mAngularVelocity1, result.mLinearVelocity2, result.mAngularVelocity2, tangent1, EMotionType.Dynamic, EMotionType.Dynamic);
				float lambda2 = friction2.SolveVelocityConstraintGetTotalLambda(result.mLinearVelocity1, result.mAngularVelocity1, result.mLinearVelocity2, result.mAngularVelocity2, tangent2, EMotionType.Dynamic, EMotionType.Dynamic);

				// If the total lambda that we will apply is too large, scale it back
				float totalLambdaSq = Square(lambda1) + Square(lambda2);
				if (totalLambdaSq > Square(maxLinearLambda) + FLT_MIN) // ensure total_lambda_sq > FLT_MIN to avoid division by zero in MulRSqrtApproximate
				{
					float scale = MulRSqrtApproximate(maxLinearLambda, totalLambdaSq);
					lambda1 *= scale;
					lambda2 *= scale;
				}

				// Apply the friction impulse
				friction1.SolveVelocityConstraintApplyLambda(ref result.mLinearVelocity1, ref result.mAngularVelocity1, ref result.mLinearVelocity2, ref result.mAngularVelocity2, invM1, invM2, tangent1, lambda1, EMotionType.Dynamic, EMotionType.Dynamic);
				friction2.SolveVelocityConstraintApplyLambda(ref result.mLinearVelocity1, ref result.mAngularVelocity1, ref result.mLinearVelocity2, ref result.mAngularVelocity2, invM1, invM2, tangent2, lambda2, EMotionType.Dynamic, EMotionType.Dynamic);

				// Apply angular friction
				if (numPoints > 1)
					angularFriction.SolveVelocityConstraint(ref result.mAngularVelocity1, ref result.mAngularVelocity2, manifold.mWorldSpaceNormal, -maxAngularLambda, maxAngularLambda, EMotionType.Dynamic, EMotionType.Dynamic);
			}

			// Solve contact constraints last
			for (uint c = 0; c < numPoints; ++c)
				contactConstraints[(int)c].SolveVelocityConstraint(ref result.mLinearVelocity1, ref result.mAngularVelocity1, ref result.mLinearVelocity2, ref result.mAngularVelocity2, invM1, invM2, manifold.mWorldSpaceNormal, 0.0f, FLT_MAX, EMotionType.Dynamic, EMotionType.Dynamic);
		}

		// Store impulses
		result.mContactImpulse.resize(numPoints);
		for (uint c = 0; c < numPoints; ++c)
			result.mContactImpulse[c] = contactConstraints[(int)c].GetTotalLambda();
		result.mFrictionImpulse = friction1.GetTotalLambda() * tangent1 + friction2.GetTotalLambda() * tangent2;
		result.mAngularFrictionImpulse = angularFriction.GetTotalLambda();
	}
}
