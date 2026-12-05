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
			BodyCreationSettings bcs = new BodyCreationSettings(box_shape, new RVec3(x, 10, z), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
			bcs.mAllowedDOFs = (EAllowedDOFs)allowed_dofs;
			BodyID id = mBodyInterface.CreateAndAddBody(bcs, EActivation.Activate);
			mBodies.push_back(id);

			// Create a constraint
			DistanceConstraintSettings dcs = new DistanceConstraintSettings();
			dcs.mPoint1 = bcs.mPosition + new Vec3(5, 5, 5);
			dcs.mPoint2 = bcs.mPosition + box_size;
			dcs.mMinDistance = 0.0f;
			dcs.mMaxDistance = Sqrt(3.0f) * 5.0f + 1.0f;
			mPhysicsSystem.AddConstraint(mBodyInterface.CreateConstraint(dcs, new BodyID(), id));

			// Draw degrees of freedom
			string allowed_dofs_str = "";
			if (((EAllowedDOFs)allowed_dofs & EAllowedDOFs.TranslationX) == EAllowedDOFs.TranslationX)
				allowed_dofs_str += "X ";
			if (((EAllowedDOFs)allowed_dofs & EAllowedDOFs.TranslationY) == EAllowedDOFs.TranslationY)
				allowed_dofs_str += "Y ";
			if (((EAllowedDOFs)allowed_dofs & EAllowedDOFs.TranslationZ) == EAllowedDOFs.TranslationZ)
				allowed_dofs_str += "Z ";
			if (((EAllowedDOFs)allowed_dofs & EAllowedDOFs.RotationX) == EAllowedDOFs.RotationX)
				allowed_dofs_str += "RX ";
			if (((EAllowedDOFs)allowed_dofs & EAllowedDOFs.RotationY) == EAllowedDOFs.RotationY)
				allowed_dofs_str += "RY ";
			if (((EAllowedDOFs)allowed_dofs & EAllowedDOFs.RotationZ) == EAllowedDOFs.RotationZ)
				allowed_dofs_str += "RZ ";
			SetBodyLabel(id, allowed_dofs_str);
		}
	}

	private BodyIDVector mBodies = new BodyIDVector();
}
