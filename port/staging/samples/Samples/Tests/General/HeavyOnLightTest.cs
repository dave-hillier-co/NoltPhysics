// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class HeavyOnLightTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return	"This test spawns a number of heavy boxes (with increasing weight) on light boxes.\n" +
				"Shows that iterative solvers have issues with large mass differences.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		BoxShape box = new BoxShape(Vec3.sReplicate(5));
		box.SetDensity(1000.0f);

		for (int i = 1; i <= 10; ++i)
		{
			BodyID id = mBodyInterface.CreateAndAddBody(new BodyCreationSettings(box, new RVec3(-75.0f + i * 15.0f, 10.0f, 0.0f), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
			// PORT-TODO(other): printf %g has no mapping in the rules; FormatG(x, 6) is %g's default precision, to be confirmed
			SetBodyLabel(id, $"Mass: {FormatG((double)box.GetMassProperties().mMass, 6)}");

			BoxShape box2 = new BoxShape(Vec3.sReplicate(5));
			box2.SetDensity(5000.0f * i);

			id = mBodyInterface.CreateAndAddBody(new BodyCreationSettings(box2, new RVec3(-75.0f + i * 15.0f, 30.0f, 0.0f), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
			// PORT-TODO(other): printf %g has no mapping in the rules; FormatG(x, 6) is %g's default precision, to be confirmed
			SetBodyLabel(id, $"Mass: {FormatG((double)box2.GetMassProperties().mMass, 6)}");
		}
	}
}
