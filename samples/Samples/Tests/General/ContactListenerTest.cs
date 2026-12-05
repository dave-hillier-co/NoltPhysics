// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

public class ContactListenerTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return	"Demonstrates how to listen for contact events.\n" +
				"Leftmost box ignores contacts with the 2nd box and overrides the restitution to 1 for non-persisted contacts.\n" +
				"Rightmost box contains an inner and an outer shape, the outer shape acts as a sensor.\n" +
				"The TTY will output estimated post collision velocities.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		Shape box_shape = new BoxShape(new Vec3(0.5f, 1.0f, 2.0f));

		// Dynamic body 1, this body will have restitution 1 for new contacts and restitution 0 for persisting contacts
		Body body1 = mBodyInterface.CreateBody(new BodyCreationSettings(box_shape, new RVec3(0, 10, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
		body1.SetAllowSleeping(false);
		mBodyInterface.AddBody(body1.ID, Activation.Activate);

		// Dynamic body 2
		Body body2 = mBodyInterface.CreateBody(new BodyCreationSettings(box_shape, new RVec3(5, 10, 0), Quat.Rotation(Vec3.AxisX(), 0.25f * JPH_PI), MotionType.Dynamic, Layers.MOVING));
		body2.SetAllowSleeping(false);
		mBodyInterface.AddBody(body2.ID, Activation.Activate);

		// Dynamic body 3
		Body body3 = mBodyInterface.CreateBody(new BodyCreationSettings(new SphereShape(2.0f), new RVec3(10, 10, 0), Quat.Rotation(Vec3.AxisX(), 0.25f * JPH_PI), MotionType.Dynamic, Layers.MOVING));
		body3.SetAllowSleeping(false);
		mBodyInterface.AddBody(body3.ID, Activation.Activate);

		// Dynamic body 4
		StaticCompoundShapeSettings compound_shape = new StaticCompoundShapeSettings();
		compound_shape.AddShape(Vec3.Zero(), Quat.Identity(), new CapsuleShape(5, 1));
		compound_shape.AddShape(new Vec3(0, -5, 0), Quat.Identity(), new SphereShape(2));
		compound_shape.AddShape(new Vec3(0, 5, 0), Quat.Identity(), new SphereShape(2));
		Body body4 = mBodyInterface.CreateBody(new BodyCreationSettings(compound_shape, new RVec3(15, 10, 0), Quat.Rotation(Vec3.AxisX(), 0.25f * JPH_PI), MotionType.Dynamic, Layers.MOVING));
		body4.SetAllowSleeping(false);
		mBodyInterface.AddBody(body4.ID, Activation.Activate);

		// Dynamic body 5, a cube with a bigger cube surrounding it that acts as a sensor
		StaticCompoundShapeSettings compound_shape2 = new StaticCompoundShapeSettings();
		compound_shape2.AddShape(Vec3.Zero(), Quat.Identity(), new BoxShape(Vec3.Replicate(1)));
		compound_shape2.AddShape(Vec3.Zero(), Quat.Identity(), new BoxShape(Vec3.Replicate(2))); // This will become a sensor in the contact callback
		BodyCreationSettings bcs5 = new BodyCreationSettings(compound_shape2, new RVec3(20, 10, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING);
		bcs5.UseManifoldReduction = false; // Needed in order to prevent the physics system from combining contacts between sensor and non-sensor sub shapes
		Body body5 = mBodyInterface.CreateBody(bcs5);
		body5.SetAllowSleeping(false);
		mBodyInterface.AddBody(body5.ID, Activation.Activate);

		// Store bodies for later use
		mBody[0] = body1;
		mBody[1] = body2;
		mBody[2] = body3;
		mBody[3] = body4;
		mBody[4] = body5;
	}

	public override void PostPhysicsUpdate(float inDeltaTime)
	{
		// Check that predicted velocities match actual velocities
		using var @lock = mPredictedVelocitiesMutex.EnterScope();
		foreach (PredictedVelocity v in mPredictedVelocities)
		{
			using var body_lock = new BodyLockRead(mPhysicsSystem.BodyLockInterface, v.mBodyID);
			if (body_lock.Succeeded())
			{
				Body body = body_lock.GetBody();
				Vec3 linear_velocity = body.GetLinearVelocity();
				Vec3 angular_velocity = body.GetAngularVelocity();
				float diff_v = (v.mLinearVelocity - linear_velocity).Length();
				float diff_w = (v.mAngularVelocity - angular_velocity).Length();
				if (diff_v > 1.0e-3f || diff_w > 1.0e-3f)
					Trace(string.Create(CultureInfo.InvariantCulture, $"Mispredicted collision for body: {body.ID.Index:x8}, v={ConvertToString(linear_velocity)}, w={ConvertToString(angular_velocity)}, predicted_v={ConvertToString(v.mLinearVelocity)}, predicted_w={ConvertToString(v.mAngularVelocity)}, diff_v={(double)diff_v:F6}, diff_w={(double)diff_w:F6}"));
			}
		}
		mPredictedVelocities.Clear();
	}

	// If this test implements a contact listener, it should be returned here
	public override ContactListener GetContactListener() { return mContactListener ??= new ContactListenerAdapter(this); }

	// See: ContactListener
	public ValidateResult OnContactValidate(Body inBody1, Body inBody2, RVec3Arg inBaseOffset, in CollideShapeResult inCollisionResult)
	{
		// Body 1 and 2 should never collide
		return ((inBody1 == mBody[0] && inBody2 == mBody[1]) || (inBody1 == mBody[1] && inBody2 == mBody[0]))? ValidateResult.RejectAllContactsForThisBodyPair : ValidateResult.AcceptAllContactsForThisBodyPair;
	}

	public void OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		// Make body 1 bounce only when a new contact point is added but not when it is persisted (its restitution is normally 0)
		if (inBody1 == mBody[0] || inBody2 == mBody[0])
		{
			JPH.Assert(ioSettings.CombinedRestitution == 0.0f);
			ioSettings.CombinedRestitution = 1.0f;
		}

		MakeBody5PartialSensor(inBody1, inBody2, inManifold, ref ioSettings);

		// Estimate the contact impulses.
		CollisionEstimationResult result = new CollisionEstimationResult();
		EstimateCollisionResponse(inBody1, inBody2, inManifold, ref result, ioSettings);

		// Trace the result
		string impulses_str = "";
		foreach (float impulse in result.ContactImpulse)
			impulses_str += string.Create(CultureInfo.InvariantCulture, $"{(double)impulse:F6} ");

		Trace(string.Create(CultureInfo.InvariantCulture, $"Estimated velocity after collision, body1: {inBody1.ID.Index:x8}, v={ConvertToString(result.LinearVelocity1)}, w={ConvertToString(result.AngularVelocity1)}, body2: {inBody2.ID.Index:x8}, v={ConvertToString(result.LinearVelocity2)}, w={ConvertToString(result.AngularVelocity2)}, impulses: {impulses_str}"));

		// Log predicted velocities
		{
			using var @lock = mPredictedVelocitiesMutex.EnterScope();
			mPredictedVelocities.Add(new PredictedVelocity { mBodyID = inBody1.ID, mLinearVelocity = result.LinearVelocity1, mAngularVelocity = result.AngularVelocity1 });
			mPredictedVelocities.Add(new PredictedVelocity { mBodyID = inBody2.ID, mLinearVelocity = result.LinearVelocity2, mAngularVelocity = result.AngularVelocity2 });
		}
	}

	public void OnContactPersisted(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		MakeBody5PartialSensor(inBody1, inBody2, inManifold, ref ioSettings);
	}

	private void MakeBody5PartialSensor(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		// Make the 2nd shape of body 5 a sensor
		SubShapeID body5_subshape_1 = ((CompoundShape)mBody[4].GetShape()).GetSubShapeIDFromIndex(1, new SubShapeIDCreator()).ID;
		if ((inBody1 == mBody[4] && inManifold.SubShapeID1 == body5_subshape_1)
			|| (inBody2 == mBody[4] && inManifold.SubShapeID2 == body5_subshape_1))
		{
			Trace(string.Create(CultureInfo.InvariantCulture, $"Sensor contact detected between body {inBody1.ID.IndexAndSequenceNumber:x8} and body {inBody2.ID.IndexAndSequenceNumber:x8}"));
			ioSettings.IsSensor = true;
		}
	}

	// Deviation: C# has one base class, so the ContactListener base of the source is a nested adapter that forwards to the members above
	private sealed class ContactListenerAdapter : ContactListener
	{
		private readonly ContactListenerTest mOwner;

		public ContactListenerAdapter(ContactListenerTest inOwner) { mOwner = inOwner; }

		public override ValidateResult OnContactValidate(Body inBody1, Body inBody2, RVec3Arg inBaseOffset, in CollideShapeResult inCollisionResult)
		{
			return mOwner.OnContactValidate(inBody1, inBody2, inBaseOffset, inCollisionResult);
		}

		public override void OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
		{
			mOwner.OnContactAdded(inBody1, inBody2, inManifold, ref ioSettings);
		}

		public override void OnContactPersisted(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
		{
			mOwner.OnContactPersisted(inBody1, inBody2, inManifold, ref ioSettings);
		}
	}

	private ContactListenerAdapter? mContactListener;

	// The 5 bodies that we create
	[InlineArray(5)]
	private struct BodyArray
	{
		private Body mElement;
	}

	private BodyArray mBody;

	// Tracks predicted velocities so we can compare them with the actual velocities after time step
	private struct PredictedVelocity
	{
		public PredictedVelocity() { }

		public BodyID mBodyID = new BodyID();
		public Vec3 mLinearVelocity;
		public Vec3 mAngularVelocity;
	}
	private Lock mPredictedVelocitiesMutex = new Lock();
	private List<PredictedVelocity> mPredictedVelocities = new List<PredictedVelocity>();
}
