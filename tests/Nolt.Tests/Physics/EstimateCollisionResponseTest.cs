// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class EstimateCollisionResponseTests
{
	// Local class TestEstimateCollisionResponse::MyListener, hoisted to a private nested type
	private class TestEstimateCollisionResponse_MyListener : ContactListener
	{
		public override void OnContactAdded(Body body1, Body body2, in ContactManifold manifold, ref ContactSettings settings)
		{
			settings.RelativeLinearSurfaceVelocity = LinearSurfaceVelocity;
			settings.RelativeAngularSurfaceVelocity = AngularSurfaceVelocity;
			settings.InvMassScale1 = InvMassScale1;
			settings.InvInertiaScale1 = InvMassScale1;

			EstimateCollisionResponse(body1, body2, manifold, ref Result, settings);
		}

		public float InvMassScale1;
		public Vec3 LinearSurfaceVelocity;
		public Vec3 AngularSurfaceVelocity;
		public CollisionEstimationResult Result;
	}

	// Test CastShape ordering according to penetration depth
	[Fact]
	public void TestEstimateCollisionResponse()
	{
		PhysicsTestContext c = new();
		c.ZeroGravity();

		Vec3 box1HalfExtents = new(0.1f, 1, 2);
		Vec3 box2HalfExtents = new(0.2f, 3, 4);

		// Test different motion types, restitution, positions and angular velocities
		foreach (MotionType mt in new MotionType[] { MotionType.Static, MotionType.Kinematic, MotionType.Dynamic })
			foreach (float restitution in new float[] { 0.0f, 0.3f, 1.0f })
				foreach (float friction in new float[] { 0.0f, 0.3f, 1.0f })
					foreach (float y in new float[] { 0.0f, 0.5f, box2HalfExtents.GetY() })
						foreach (float z in new float[] { 0.0f, 0.5f, box2HalfExtents.GetZ() })
							foreach (float w in new float[] { 0.0f, -1.0f, 1.0f })
								foreach (float invM1 in new float[] { 1.0f, 2.0f })
									foreach (Vec3 linearSurfaceVelocity in new Vec3[] { Vec3.Zero(), new(2, 2.5f, 3) })
										foreach (Vec3 angularSurfaceVelocity in new Vec3[] { Vec3.Zero(), new(2.5f, 3, 3.5f) })
										{
											// Install a listener that predicts the collision response
											TestEstimateCollisionResponse_MyListener listener = new();
											listener.InvMassScale1 = invM1;
											listener.LinearSurfaceVelocity = linearSurfaceVelocity;
											listener.AngularSurfaceVelocity = angularSurfaceVelocity;
											c.GetSystem().SetContactListener(listener);

											RVec3 baseOffset = new(1, 2, 3);
											const Real Epsilon = (Real)0.0001;

											Body box1 = c.CreateBox(baseOffset, Quat.Identity(), MotionType.Dynamic, MotionQuality.Discrete, Layers.MOVING, box1HalfExtents);
											box1.SetFriction(friction);
											box1.SetRestitution(restitution);
											box1.SetLinearVelocity(new Vec3(1, 1, 0));
											box1.SetAngularVelocity(new Vec3(0, w, 0));

											Body box2 = c.CreateBox(baseOffset + new RVec3(box1HalfExtents.GetX() + box2HalfExtents.GetX() - Epsilon, y, z), Quat.Identity(), mt, MotionQuality.Discrete, mt == MotionType.Static ? Layers.NON_MOVING : Layers.MOVING, box2HalfExtents);
											box2.SetFriction(friction);
											box2.SetRestitution(restitution);
											if (mt != MotionType.Static)
												box2.SetLinearVelocity(new Vec3(-1, 0, 0));

											// Step the simulation
											c.SimulateSingleStep();

											// Check that the predicted velocities are correct
											CHECK_APPROX_EQUAL(listener.Result.LinearVelocity1, box1.GetLinearVelocity(), 2.0e-6f);
											CHECK_APPROX_EQUAL(listener.Result.AngularVelocity1, box1.GetAngularVelocity());
											CHECK_APPROX_EQUAL(listener.Result.LinearVelocity2, box2.GetLinearVelocity());
											CHECK_APPROX_EQUAL(listener.Result.AngularVelocity2, box2.GetAngularVelocity());

											// Remove the bodies in reverse order
											BodyInterface bi = c.GetBodyInterface();
											bi.RemoveBody(box2.GetID());
											bi.RemoveBody(box1.GetID());
											bi.DestroyBody(box2.GetID());
											bi.DestroyBody(box1.GetID());
										}
	}
}
