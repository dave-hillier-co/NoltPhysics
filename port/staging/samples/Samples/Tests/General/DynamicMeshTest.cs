// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class DynamicMeshTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return	"Drops a dynamic body with a mesh shape on a pile of boxes.\n" +
				"Note that mesh vs mesh collisions are currently not supported.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		float cTorusRadius = 3.0f;
		float cTubeRadius = 1.0f;

		// Create torus
		Shape mesh_shape = ShapeCreator.CreateTorusMesh(cTorusRadius, cTubeRadius);
		BodyCreationSettings settings = new BodyCreationSettings(mesh_shape, new RVec3(0, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);

		// Mesh cannot calculate its mass, we must provide it
		settings.mOverrideMassProperties = EOverrideMassProperties.MassAndInertiaProvided;
		settings.mMassPropertiesOverride.SetMassAndInertiaOfSolidBox(2.0f * new Vec3(cTorusRadius, cTubeRadius, cTorusRadius), 1000.0f);

		mBodyInterface.CreateAndAddBody(settings, EActivation.Activate);

		// Wall of blocks
		Shape box_shape = new BoxShape(Vec3.sReplicate(0.5f));
		for (int i = 0; i < 7; ++i)
			for (int j = i / 2; j < 7 - (i + 1) / 2; ++j)
			{
				RVec3 position = new RVec3(-3.5f + j * 1.0f + ((i & 1) != 0 ? 0.5f : 0.0f), 0.5f + i * 1.0f, 0.0f);
				Body wall = mBodyInterface.CreateBody(new BodyCreationSettings(box_shape, position, Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING));
				mBodyInterface.AddBody(wall.GetID(), EActivation.Activate);
			}
	}
}
