// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

internal class ConstraintVsCOMChangeTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return	"This test demonstrates how to notify a constraint that the center of mass of a body changed.\n" +
				"Constraints store their attachment points in center of mass space.";
	}

	// See: Test
	public override void Initialize()
	{
		int cChainLength = 15;
		float cMinAngle = DegreesToRadians(-10.0f);
		float cMaxAngle = DegreesToRadians(20.0f);

		// Floor
		CreateFloor();

		// Create box shape
		mBox = new BoxShape(Vec3.Replicate(0.5f * cBoxSize));

		// Build a collision group filter that disables collision between adjacent bodies
		GroupFilterTable group_filter = new GroupFilterTable((uint)cChainLength);
		for (uint32 i = 0; i < cChainLength - 1; ++i)
			group_filter.DisableCollision(i, i + 1);

		// Create chain of bodies
		RVec3 position = new RVec3(0, 25, 0);
		for (int i = 0; i < cChainLength; ++i)
		{
			position += new Vec3(cBoxSize, 0, 0);
			Quat rotation = Quat.Identity();

			// Create compound shape specific for this body
			MutableCompoundShapeSettings compound_shape = new MutableCompoundShapeSettings();
			// compound_shape.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
			compound_shape.AddShape(Vec3.Zero(), Quat.Identity(), mBox);

			// Create body
			Body segment = mBodyInterface.CreateBody(new BodyCreationSettings(compound_shape, position, rotation, i == 0 ? MotionType.Static : MotionType.Dynamic, i == 0 ? Layers.NON_MOVING : Layers.MOVING));
			segment.SetCollisionGroup(new CollisionGroup(group_filter, 0, (uint32)i));
			mBodyInterface.AddBody(segment.ID, Activation.Activate);

			if (i > 0)
			{
				// Create hinge
				HingeConstraintSettings settings = new HingeConstraintSettings();
				settings.Point1 = settings.Point2 = position + new Vec3(-0.5f * cBoxSize, -0.5f * cBoxSize, 0);
				settings.HingeAxis1 = settings.HingeAxis2 = Vec3.AxisZ();
				settings.NormalAxis1 = settings.NormalAxis2 = Vec3.AxisX();
				settings.LimitsMin = cMinAngle;
				settings.LimitsMax = cMaxAngle;
				Constraint constraint = settings.Create(mBodies[^1], segment);
				mPhysicsSystem.AddConstraint(constraint);

				mConstraints.Add(constraint);
			}

			mBodies.Add(segment);
		}
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Increment time
		mTime += inParams.mDeltaTime;

		UpdateShapes();
	}

	public override void SaveState(StateRecorder inStream)
	{
		inStream.Write(mTime);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		inStream.Read(ref mTime);

		UpdateShapes();
	}

	private void UpdateShapes()
	{
		// Check if we need to change the configuration
		int num_shapes = ((int)mTime & 1) != 0 ? 2 : 1;
		if (mNumShapes != num_shapes)
		{
			mNumShapes = num_shapes;

			// Change the COM of the bodies
			for (int i = 1; i < (int)mBodies.Count; i += 2)
			{
				Body b = mBodies[i];
				MutableCompoundShape s = (MutableCompoundShape)b.GetShape();

				// Remember the center of mass before the change
				Vec3 prev_com = s.GetCenterOfMass();

				// First remove all existing shapes
				for (int j = (int)s.NumSubShapes - 1; j >= 0; --j)
					s.RemoveShape((uint)j);

				// Then create the desired number of shapes
				for (int j = 0; j < num_shapes; ++j)
					s.AddShape(new Vec3(0, 0, (1.0f + cBoxSize) * j), Quat.Identity(), mBox);

				// Update the center of mass to account for the new box configuration
				s.AdjustCenterOfMass();

				// Notify the physics system that the shape has changed
				mBodyInterface.NotifyShapeChanged(b.ID, prev_com, true, Activation.Activate);

				// Notify the constraints that the shape has changed (this could be done more efficient as we know which constraints are affected)
				Vec3 delta_com = s.GetCenterOfMass() - prev_com;
				foreach (Constraint c in mConstraints)
					c.NotifyShapeChanged(b.ID, delta_com);
			}
		}
	}

	private Shape mBox;
	private List<Body> mBodies = new List<Body>();
	private List<Constraint> mConstraints = new List<Constraint>();

	private const float cBoxSize = 2.0f;

	private float mTime = 0.0f;
	private int mNumShapes = -1;
}
