// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class AllowedDOFsTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return	"Shows all permutations of allowed degrees of freedom for a body (see EAllowedDOFs).\n" +
				"The boxes are constrained to the world using a distance constraint, press C to show it.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		Vec3 box_size = new Vec3(0.5f, 1.0f, 2.0f);
		Shape box_shape = new BoxShape(box_size);

		for (int allowed_dofs = 1; allowed_dofs <= 0b111111; ++allowed_dofs)
		{
			float x = -35.0f + 10.0f * (allowed_dofs & 0b111);
			float z = -35.0f + 10.0f * ((allowed_dofs >> 3) & 0b111);

			// Create body
			BodyCreationSettings bcs = new BodyCreationSettings(box_shape, new RVec3(x, 10, z), Quat.Identity(), MotionType.Dynamic, Layers.MOVING);
			bcs.AllowedDOFs = (AllowedDOFs)allowed_dofs;
			BodyID id = mBodyInterface.CreateAndAddBody(bcs, Activation.Activate);
			mBodies.Add(id);

			// Create a constraint
			DistanceConstraintSettings dcs = new DistanceConstraintSettings();
			dcs.Point1 = bcs.Position + new Vec3(5, 5, 5);
			dcs.Point2 = bcs.Position + box_size;
			dcs.MinDistance = 0.0f;
			dcs.MaxDistance = Sqrt(3.0f) * 5.0f + 1.0f;
			mPhysicsSystem.AddConstraint(mBodyInterface.CreateConstraint(dcs, new BodyID(), id));

			// Draw degrees of freedom
			string allowed_dofs_str = "";
			if (((AllowedDOFs)allowed_dofs & AllowedDOFs.TranslationX) == AllowedDOFs.TranslationX)
				allowed_dofs_str += "X ";
			if (((AllowedDOFs)allowed_dofs & AllowedDOFs.TranslationY) == AllowedDOFs.TranslationY)
				allowed_dofs_str += "Y ";
			if (((AllowedDOFs)allowed_dofs & AllowedDOFs.TranslationZ) == AllowedDOFs.TranslationZ)
				allowed_dofs_str += "Z ";
			if (((AllowedDOFs)allowed_dofs & AllowedDOFs.RotationX) == AllowedDOFs.RotationX)
				allowed_dofs_str += "RX ";
			if (((AllowedDOFs)allowed_dofs & AllowedDOFs.RotationY) == AllowedDOFs.RotationY)
				allowed_dofs_str += "RY ";
			if (((AllowedDOFs)allowed_dofs & AllowedDOFs.RotationZ) == AllowedDOFs.RotationZ)
				allowed_dofs_str += "RZ ";
			SetBodyLabel(id, allowed_dofs_str);
		}
	}

	private BodyIDVector mBodies = new BodyIDVector();
}
