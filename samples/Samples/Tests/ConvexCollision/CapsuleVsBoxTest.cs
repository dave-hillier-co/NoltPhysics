// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Does a very long capsule vs rotated embedded box test, this was a repro for a bug and can be used to test bug regression
internal class CapsuleVsBoxTest : Test
{
	// Update the test, called before the physics update
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Create box
		Vec3 box_min = new Vec3(-1.0f, -2.0f, 0.5f);
		Vec3 box_max = new Vec3(2.0f, -0.5f, 3.0f);
		RotatedTranslatedShapeSettings box_settings = new RotatedTranslatedShapeSettings(0.5f * (box_min + box_max), Quat.Identity(), new BoxShapeSettings(0.5f * (box_max - box_min)));
		Shape box_shape = box_settings.Create().Get();
		Mat44 box_transform = new Mat44(new Vec4(0.516170502f, -0.803887904f, -0.295520246f, 0.0f), new Vec4(0.815010250f, 0.354940295f, 0.458012700f, 0.0f), new Vec4(-0.263298869f, -0.477264702f, 0.838386655f, 0.0f), new Vec4(-10.2214508f, -18.6808319f, 40.7468987f, 1.0f));

		// Create capsule
		float capsule_half_height = 75.0f;
		float capsule_radius = 1.5f;
		Quat capsule_compound_rotation = new Quat(0.499999970f, -0.499999970f, -0.499999970f, 0.499999970f);
		RotatedTranslatedShapeSettings capsule_settings = new RotatedTranslatedShapeSettings(new Vec3(0, 0, 75), capsule_compound_rotation, new CapsuleShapeSettings(capsule_half_height, capsule_radius));
		Shape capsule_shape = capsule_settings.Create().Get();
		Mat44 capsule_transform = Mat44.Translation(new Vec3(-9.68538570f, -18.0328083f, 41.3212280f));

		// Collision settings
		CollideShapeSettings settings = new CollideShapeSettings();
		settings.ActiveEdgeMode = ActiveEdgeMode.CollideWithAll;
		settings.BackFaceMode = BackFaceMode.CollideWithBackFaces;
		settings.CollectFacesMode = CollectFacesMode.NoFaces;

		// Collide the two shapes
		AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>();
		CollisionDispatch.CollideShapeVsShape(capsule_shape, box_shape, Vec3.One(), Vec3.One(), capsule_transform, box_transform, new SubShapeIDCreator(), new SubShapeIDCreator(), settings, collector);

#if JPH_DEBUG_RENDERER
		// Draw the shapes
		box_shape.Draw(mDebugRenderer, (RMat44)box_transform, Vec3.One(), Color.White, false, false);
		capsule_shape.Draw(mDebugRenderer, (RMat44)capsule_transform, Vec3.One(), Color.White, false, false);
#endif // JPH_DEBUG_RENDERER

		// Draw contact points
		ref readonly CollideShapeResult hit = ref System.Runtime.InteropServices.CollectionsMarshal.AsSpan(collector.Hits)[0];
		DrawMarkerSP(mDebugRenderer, hit.ContactPointOn1, Color.Red, 1.0f);
		DrawMarkerSP(mDebugRenderer, hit.ContactPointOn2, Color.Green, 1.0f);

		// Draw penetration axis with length of the penetration
		Vec3 pen_axis = hit.PenetrationAxis;
		float pen_axis_len = pen_axis.Length();
		if (pen_axis_len > 0.0f)
		{
			pen_axis *= hit.PenetrationDepth / pen_axis_len;
			DrawArrowSP(mDebugRenderer, hit.ContactPointOn2, hit.ContactPointOn2 + pen_axis, Color.Yellow, 0.01f);

#if JPH_DEBUG_RENDERER
			Mat44 resolved_box = box_transform.PostTranslated(pen_axis);
			box_shape.Draw(mDebugRenderer, (RMat44)resolved_box, Vec3.One(), Color.Green, false, false);
#endif // JPH_DEBUG_RENDERER
		}
	}
}
