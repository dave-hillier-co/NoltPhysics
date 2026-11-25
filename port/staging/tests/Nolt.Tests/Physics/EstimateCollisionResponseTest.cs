// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class EstimateCollisionResponseTests
{
	// PORT-TODO(other): C++ 'virtual' and 'override' together; C# keeps only 'override'
	// Local class TestEstimateCollisionResponse::MyListener, hoisted to a private nested type
	private class TestEstimateCollisionResponse_MyListener : ContactListener
	{
		public override void OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
		{
			ioSettings.mRelativeLinearSurfaceVelocity = mLinearSurfaceVelocity;
			ioSettings.mRelativeAngularSurfaceVelocity = mAngularSurfaceVelocity;
			ioSettings.mInvMassScale1 = mInvMassScale1;
			ioSettings.mInvInertiaScale1 = mInvMassScale1;

			EstimateCollisionResponse(inBody1, inBody2, inManifold, mResult, ioSettings);
		}

		public float mInvMassScale1;
		public Vec3 mLinearSurfaceVelocity;
		public Vec3 mAngularSurfaceVelocity;
		public CollisionEstimationResult mResult;
	}

	// Test CastShape ordering according to penetration depth
	[Fact]
	public void TestEstimateCollisionResponse()
	{
		PhysicsTestContext c = new PhysicsTestContext();
		c.ZeroGravity();

		Vec3 cBox1HalfExtents = new Vec3(0.1f, 1, 2);
		Vec3 cBox2HalfExtents = new Vec3(0.2f, 3, 4);

		// Test different motion types, restitution, positions and angular velocities
		foreach (EMotionType mt in new EMotionType[] { EMotionType.Static, EMotionType.Kinematic, EMotionType.Dynamic })
			foreach (float restitution in new float[] { 0.0f, 0.3f, 1.0f })
				foreach (float friction in new float[] { 0.0f, 0.3f, 1.0f })
					foreach (float y in new float[] { 0.0f, 0.5f, cBox2HalfExtents.GetY() })
						foreach (float z in new float[] { 0.0f, 0.5f, cBox2HalfExtents.GetZ() })
							foreach (float w in new float[] { 0.0f, -1.0f, 1.0f })
								foreach (float inv_m1 in new float[] { 1.0f, 2.0f })
									foreach (Vec3 linear_surface_velocity in new Vec3[] { Vec3.sZero(), new Vec3(2, 2.5f, 3) })
										foreach (Vec3 angular_surface_velocity in new Vec3[] { Vec3.sZero(), new Vec3(2.5f, 3, 3.5f) })
										{
											// Install a listener that predicts the collision response
											TestEstimateCollisionResponse_MyListener listener = new TestEstimateCollisionResponse_MyListener();
											listener.mInvMassScale1 = inv_m1;
											listener.mLinearSurfaceVelocity = linear_surface_velocity;
											listener.mAngularSurfaceVelocity = angular_surface_velocity;
											c.GetSystem().SetContactListener(listener);

											RVec3 cBaseOffset = new RVec3(1, 2, 3);
											// PORT-TODO(type): source literal 0.0001_r (Real suffix) has no C# form; written as 0.0001f
											const Real cEpsilon = 0.0001f;

											Body box1 = c.CreateBox(cBaseOffset, Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, cBox1HalfExtents);
											box1.SetFriction(friction);
											box1.SetRestitution(restitution);
											box1.SetLinearVelocity(new Vec3(1, 1, 0));
											box1.SetAngularVelocity(new Vec3(0, w, 0));

											Body box2 = c.CreateBox(cBaseOffset + new RVec3(cBox1HalfExtents.GetX() + cBox2HalfExtents.GetX() - cEpsilon, y, z), Quat.sIdentity(), mt, EMotionQuality.Discrete, mt == EMotionType.Static ? Layers.NON_MOVING : Layers.MOVING, cBox2HalfExtents);
											box2.SetFriction(friction);
											box2.SetRestitution(restitution);
											if (mt != EMotionType.Static)
												box2.SetLinearVelocity(new Vec3(-1, 0, 0));

											// Step the simulation
											c.SimulateSingleStep();

											// Check that the predicted velocities are correct
											CHECK_APPROX_EQUAL(listener.mResult.mLinearVelocity1, box1.GetLinearVelocity(), 2.0e-6f);
											CHECK_APPROX_EQUAL(listener.mResult.mAngularVelocity1, box1.GetAngularVelocity());
											CHECK_APPROX_EQUAL(listener.mResult.mLinearVelocity2, box2.GetLinearVelocity());
											CHECK_APPROX_EQUAL(listener.mResult.mAngularVelocity2, box2.GetAngularVelocity());

											// Remove the bodies in reverse order
											BodyInterface bi = c.GetBodyInterface();
											bi.RemoveBody(box2.GetID());
											bi.RemoveBody(box1.GetID());
											bi.DestroyBody(box2.GetID());
											bi.DestroyBody(box1.GetID());
										}
	}
}
