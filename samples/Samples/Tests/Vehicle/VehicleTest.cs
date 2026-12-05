// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// This is the base class for vehicle tests, it will create some sample geometry
public class VehicleTest : Test
{
	// See: Test
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Render the track
		foreach (Line l in mTrackData)
			mDebugRenderer.DrawLine(l.mStart, l.mEnd, Color.Black);
	}

	public override void Initialize()
	{
		if (string.CompareOrdinal(sSceneName, "Flat") == 0)
		{
			// Flat test floor
			Body floor = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(new Vec3(1000.0f, 1.0f, 1000.0f), 0.0f), new RVec3(0.0f, -1.0f, 0.0f), Quat.Identity(), MotionType.Static, Layers.NON_MOVING));
			floor.SetFriction(1.0f);
			mBodyInterface.AddBody(floor.ID, Activation.DontActivate);

			// Load a race track to have something to assess speed and steering behavior
			LoadRaceTrack("Racetracks/Zandvoort.csv");
		}
		else if (string.CompareOrdinal(sSceneName, "Flat With Slope") == 0)
		{
			float cSlopeStartDistance = 100.0f;
			float cSlopeLength = 100.0f;
			float cSlopeAngle = DegreesToRadians(30.0f);

			// Flat test floor
			Body floor = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(new Vec3(1000.0f, 1.0f, 1000.0f), 0.0f), new RVec3(0.0f, -1.0f, 0.0f), Quat.Identity(), MotionType.Static, Layers.NON_MOVING));
			floor.SetFriction(1.0f);
			mBodyInterface.AddBody(floor.ID, Activation.DontActivate);

			Body slope_up = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(new Vec3(25.0f, 1.0f, cSlopeLength), 0.0f), new RVec3(0.0f, cSlopeLength * Sin(cSlopeAngle) - 1.0f, cSlopeStartDistance + cSlopeLength * Cos(cSlopeAngle)), Quat.Rotation(Vec3.AxisX(), -cSlopeAngle), MotionType.Static, Layers.NON_MOVING));
			slope_up.SetFriction(1.0f);
			mBodyInterface.AddBody(slope_up.ID, Activation.DontActivate);

			Body slope_down = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(new Vec3(25.0f, 1.0f, cSlopeLength), 0.0f), new RVec3(0.0f, cSlopeLength * Sin(cSlopeAngle) - 1.0f, cSlopeStartDistance + 3.0f * cSlopeLength * Cos(cSlopeAngle)), Quat.Rotation(Vec3.AxisX(), cSlopeAngle), MotionType.Static, Layers.NON_MOVING));
			slope_down.SetFriction(1.0f);
			mBodyInterface.AddBody(slope_down.ID, Activation.DontActivate);
		}
		else if (string.CompareOrdinal(sSceneName, "Steep Slope") == 0)
		{
			// Steep slope test floor (20 degrees = 36% grade)
			Body floor = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(new Vec3(1000.0f, 1.0f, 1000.0f), 0.0f), new RVec3(0.0f, -1.0f, 0.0f), Quat.Rotation(Vec3.AxisX(), DegreesToRadians(-20.0f)), MotionType.Static, Layers.NON_MOVING));
			floor.SetFriction(1.0f);
			mBodyInterface.AddBody(floor.ID, Activation.DontActivate);
		}
		else if (string.CompareOrdinal(sSceneName, "Step") == 0)
		{
			// Flat test floor
			Body floor = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(new Vec3(1000.0f, 1.0f, 1000.0f), 0.0f), new RVec3(0.0f, -1.0f, 0.0f), Quat.Identity(), MotionType.Static, Layers.NON_MOVING));
			floor.SetFriction(1.0f);
			mBodyInterface.AddBody(floor.ID, Activation.DontActivate);

			// A 5cm step rotated under an angle
			const float cStepHeight = 0.05f;
			Body step = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(new Vec3(5.0f, 0.5f * cStepHeight, 5.0f), 0.0f), new RVec3(-2.0f, 0.5f * cStepHeight, 60.0f), Quat.Rotation(Vec3.AxisY(), -0.3f * JPH_PI), MotionType.Static, Layers.NON_MOVING));
			step.SetFriction(1.0f);
			mBodyInterface.AddBody(step.ID, Activation.DontActivate);
		}
		else if (string.CompareOrdinal(sSceneName, "Dynamic Step") == 0)
		{
			// Flat test floor
			Body floor = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(new Vec3(1000.0f, 1.0f, 1000.0f), 0.0f), new RVec3(0.0f, -1.0f, 0.0f), Quat.Identity(), MotionType.Static, Layers.NON_MOVING));
			floor.SetFriction(1.0f);
			mBodyInterface.AddBody(floor.ID, Activation.DontActivate);

			// A dynamic body that acts as a step to test sleeping behavior
			const float cStepHeight = 0.05f;
			Body step = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(new Vec3(15.0f, 0.5f * cStepHeight, 15.0f), 0.0f), new RVec3(-2.0f, 0.5f * cStepHeight, 30.0f), Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
			step.SetFriction(1.0f);
			mBodyInterface.AddBody(step.ID, Activation.Activate);
		}
		else if (string.CompareOrdinal(sSceneName, "Playground") == 0)
		{
			// Scene with hilly terrain and some objects to drive into
			Body floor = CreateMeshTerrain();
			floor.SetFriction(1.0f);

			CreateBridge();

			CreateWall();

			CreateRubble();
		}
		else if (string.CompareOrdinal(sSceneName, "Loop") == 0)
		{
			CreateFloor();

			TriangleList triangles = new TriangleList();
			const int cNumSegments = 100;
			const float cLoopWidth = 20.0f;
			const float cLoopRadius = 20.0f;
			const float cLoopThickness = 0.5f;
			Vec3 prev_center = Vec3.Zero();
			Vec3 prev_center_bottom = Vec3.Zero();
			for (int i = 0; i < cNumSegments; ++i)
			{
				float angle = i * 2.0f * JPH_PI / (cNumSegments - 1);
				Vec3 radial = new Vec3(0, -Cos(angle), Sin(angle));
				Vec3 center = new Vec3(-i * cLoopWidth / (cNumSegments - 1), cLoopRadius, cLoopRadius) + cLoopRadius * radial;
				Vec3 half_width = new Vec3(0.5f * cLoopWidth, 0, 0);
				Vec3 center_bottom = center + cLoopThickness * radial;
				if (i > 0)
				{
					// Top surface
					triangles.Add(new Triangle(prev_center + half_width, prev_center - half_width, center - half_width));
					triangles.Add(new Triangle(prev_center + half_width, center - half_width, center + half_width));

					// Bottom surface
					triangles.Add(new Triangle(prev_center_bottom + half_width, center_bottom - half_width, prev_center_bottom - half_width));
					triangles.Add(new Triangle(prev_center_bottom + half_width, center_bottom + half_width, center_bottom - half_width));

					// Sides
					triangles.Add(new Triangle(prev_center + half_width, center + half_width, prev_center_bottom + half_width));
					triangles.Add(new Triangle(prev_center_bottom + half_width, center + half_width, center_bottom + half_width));
					triangles.Add(new Triangle(prev_center - half_width, prev_center_bottom - half_width, center - half_width));
					triangles.Add(new Triangle(prev_center_bottom - half_width, center_bottom - half_width, center - half_width));
				}
				prev_center = center;
				prev_center_bottom = center_bottom;
			}
			MeshShapeSettings mesh = new MeshShapeSettings(triangles);

			Body loop = mBodyInterface.CreateBody(new BodyCreationSettings(mesh, RVec3.Zero(), Quat.Identity(), MotionType.Static, Layers.NON_MOVING));
			loop.SetFriction(1.0f);
			mBodyInterface.AddBody(loop.ID, Activation.Activate);
		}
		else
		{
			// Load scene
			PhysicsScene scene = null;
			using var stream = new AssetStream(ToLower((string)sSceneName) + ".bof");
			if (!ObjectStreamIn.sReadObject(stream.Get(), out scene))
				FatalError("Failed to load scene");
			foreach (BodyCreationSettings body in scene.Bodies)
				body.mObjectLayer = Layers.NON_MOVING;
			scene.FixInvalidScales();
			scene.CreateBodies(mPhysicsSystem);
		}
	}

	// Optional settings menu
	public override bool HasSettingsMenu() { return true; }

	public override void CreateSettingsMenu(DebugUI inUI, UIElement inSubMenu)
	{
		inUI.CreateTextButton(inSubMenu, "Select Scene", () =>
		{
			UIElement scene_name = inUI.CreateMenu();
			for (uint i = 0; i < (uint)sScenes.Length; ++i)
			{
				uint i_captured = i;
				inUI.CreateTextButton(scene_name, sScenes[i_captured], () => { sSceneName = sScenes[i_captured]; RestartTest(); });
			}
			inUI.ShowMenu(scene_name);
		});
	}

	// List of possible scene names
	private static string[] sScenes = { "Flat", "Flat With Slope", "Steep Slope", "Step", "Dynamic Step", "Playground", "Loop", "Terrain1" };

	// Filename of animation to load for this test
	private static string sSceneName = "Playground";

	private void CreateBridge()
	{
		const int cChainLength = 20;

		// Build a collision group filter that disables collision between adjacent bodies
		GroupFilterTable group_filter = new GroupFilterTable(cChainLength);
		for (uint32 i = 0; i < cChainLength - 1; ++i)
			group_filter.DisableCollision(i, i + 1);

		Vec3 part_half_size = new Vec3(2.5f, 0.25f, 1.0f);
		Shape part_shape = new BoxShape(part_half_size);

		Vec3 large_part_half_size = new Vec3(2.5f, 0.25f, 22.5f);
		Shape large_part_shape = new BoxShape(large_part_half_size);

		Quat first_part_rot = Quat.Rotation(Vec3.AxisX(), DegreesToRadians(-10.0f));

		RVec3 prev_pos = new RVec3(-25, 7, 0);
		Body prev_part = null;

		for (int i = 0; i < cChainLength; ++i)
		{
			RVec3 pos = prev_pos + new Vec3(0, 0, 2.0f * part_half_size.GetZ());

			Body part = i == 0
				? mBodyInterface.CreateBody(new BodyCreationSettings(large_part_shape, pos - first_part_rot * new Vec3(0, large_part_half_size.GetY() - part_half_size.GetY(), large_part_half_size.GetZ() - part_half_size.GetZ()), first_part_rot, MotionType.Static, Layers.NON_MOVING))
				: mBodyInterface.CreateBody(new BodyCreationSettings(part_shape, pos, Quat.Identity(), i == 19 ? MotionType.Static : MotionType.Dynamic, i == 19 ? Layers.NON_MOVING : Layers.MOVING));
			part.SetCollisionGroup(new CollisionGroup(group_filter, 1, (uint32)i));
			part.SetFriction(1.0f);
			mBodyInterface.AddBody(part.ID, Activation.Activate);

			if (prev_part != null)
			{
				DistanceConstraintSettings dc = new DistanceConstraintSettings();
				dc.Point1 = prev_pos + new Vec3(-part_half_size.GetX(), 0, part_half_size.GetZ());
				dc.Point2 = pos + new Vec3(-part_half_size.GetX(), 0, -part_half_size.GetZ());
				mPhysicsSystem.AddConstraint(dc.Create(prev_part, part));

				dc.Point1 = prev_pos + new Vec3(part_half_size.GetX(), 0, part_half_size.GetZ());
				dc.Point2 = pos + new Vec3(part_half_size.GetX(), 0, -part_half_size.GetZ());
				mPhysicsSystem.AddConstraint(dc.Create(prev_part, part));
			}

			prev_part = part;
			prev_pos = pos;
		}
	}

	private void CreateWall()
	{
		Shape box_shape = new BoxShape(new Vec3(0.5f, 0.5f, 0.5f));
		for (int i = 0; i < 3; ++i)
			for (int j = i / 2; j < 5 - (i + 1) / 2; ++j)
			{
				RVec3 position = new RVec3(2.0f + j * 1.0f + ((i & 1) != 0 ? 0.5f : 0.0f), 2.0f + i * 1.0f, 10.0f);
				mBodyInterface.CreateAndAddBody(new BodyCreationSettings(box_shape, position, Quat.Identity(), MotionType.Dynamic, Layers.MOVING), Activation.Activate);
			}
	}

	private void CreateRubble()
	{
		// Flat and light objects
		Shape box_shape = new BoxShape(new Vec3(0.5f, 0.1f, 0.5f));
		for (int i = 0; i < 5; ++i)
			for (int j = 0; j < 5; ++j)
			{
				RVec3 position = new RVec3(-5.0f + j, 2.0f + i * 0.2f, 10.0f + 0.5f * i);
				mBodyInterface.CreateAndAddBody(new BodyCreationSettings(box_shape, position, Quat.Identity(), MotionType.Dynamic, Layers.MOVING), Activation.Activate);
			}


		// Light convex shapes
		var random = new Mt19937();
		var hull_size = new UniformRealDistribution<float>(0.2f, 0.4f);
		for (int i = 0; i < 10; ++i)
			for (int j = 0; j < 10; ++j)
			{
				// Create random points
				List<Vec3> points = new List<Vec3>();
				for (int k = 0; k < 20; ++k)
					points.Add(hull_size.Invoke(random) * Vec3.Random(random));

				mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ConvexHullShapeSettings(points), new RVec3(-5.0f + 0.5f * j, 2.0f, 15.0f + 0.5f * i), Quat.Identity(), MotionType.Dynamic, Layers.MOVING), Activation.Activate);
			}
	}

	private struct LoadRaceTrack_Segment
	{
		public RVec3 mCenter;
		public float mWidthLeft;
		public float mWidthRight;
	}

	// Equivalent of: stream >> x >> c >> y >> c >> wl >> c >> wr (whitespace skipping, one separator char between numbers)
	private static bool TryReadTrackRecord(string inText, ref int ioPos, out double outX, out double outY, out float outWl, out float outWr)
	{
		outX = 0; outY = 0; outWl = 0; outWr = 0;
		int pos = ioPos;
		if (!TryReadNumber(inText, ref pos, out outX)) return false;
		if (!TryReadSeparator(inText, ref pos)) return false;
		if (!TryReadNumber(inText, ref pos, out outY)) return false;
		if (!TryReadSeparator(inText, ref pos)) return false;
		if (!TryReadNumber(inText, ref pos, out double wl)) return false;
		if (!TryReadSeparator(inText, ref pos)) return false;
		if (!TryReadNumber(inText, ref pos, out double wr)) return false;
		outWl = (float)wl;
		outWr = (float)wr;
		ioPos = pos;
		return true;
	}

	private static bool TryReadSeparator(string inText, ref int ioPos)
	{
		while (ioPos < inText.Length && char.IsWhiteSpace(inText[ioPos])) ++ioPos;
		if (ioPos >= inText.Length) return false;
		++ioPos;
		return true;
	}

	private static bool TryReadNumber(string inText, ref int ioPos, out double outValue)
	{
		outValue = 0;
		while (ioPos < inText.Length && char.IsWhiteSpace(inText[ioPos])) ++ioPos;
		int start = ioPos;
		while (ioPos < inText.Length && (char.IsDigit(inText[ioPos]) || inText[ioPos] == '-' || inText[ioPos] == '+' || inText[ioPos] == '.' || inText[ioPos] == 'e' || inText[ioPos] == 'E')) ++ioPos;
		return start != ioPos && double.TryParse(inText.AsSpan(start, ioPos - start), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out outValue);
	}

	private void LoadRaceTrack(string inFileName)
	{
		// Open the track file
		using var asset_stream = new AssetStream(inFileName);
		using StreamReader reader = new(asset_stream.Get());

		// Ignore header line
		string line;
		line = reader.ReadLine();

		// Read coordinates
		List<LoadRaceTrack_Segment> segments = new List<LoadRaceTrack_Segment>();
		Real x = default, y = default;
		float wl = default, wr = default;
		char c = default;
		RVec3 track_center = RVec3.Zero();
		string remaining = reader.ReadToEnd();
		int pos_in_text = 0;
		while (TryReadTrackRecord(remaining, ref pos_in_text, out double x_d, out double y_d, out wl, out wr))
		{
			x = (Real)x_d;
			y = (Real)y_d;
			RVec3 center = new RVec3(x, 0, -y);
			segments.Add(new LoadRaceTrack_Segment { mCenter = center, mWidthLeft = wl, mWidthRight = wr });
			track_center += center;
		}
		if (!(segments.Count == 0))
			track_center /= (float)segments.Count;

		// Convert to line segments
		RVec3 prev_tleft = RVec3.Zero(), prev_tright = RVec3.Zero();
		for (size_t i = 0; i < (size_t)segments.Count; ++i)
		{
			ref readonly LoadRaceTrack_Segment segment = ref CollectionsMarshal.AsSpan(segments)[(int)i];
			ref readonly LoadRaceTrack_Segment next_segment = ref CollectionsMarshal.AsSpan(segments)[(int)((i + 1) % (size_t)segments.Count)];

			// Calculate left and right point of the track
			Vec3 fwd = next_segment.mCenter - segment.mCenter;
			Vec3 right = fwd.Cross(Vec3.AxisY()).Normalized();
			RVec3 tcenter = segment.mCenter - track_center + new Vec3(0, 0.1f, 0); // Put a bit above the floor to avoid z fighting
			RVec3 tleft = tcenter - right * segment.mWidthLeft;
			RVec3 tright = tcenter + right * segment.mWidthRight;
			mTrackData.Add(new Line { mStart = tleft, mEnd = tright });

			// Connect left and right point with the previous left and right point
			if (i > 0)
			{
				mTrackData.Add(new Line { mStart = prev_tleft, mEnd = tleft });
				mTrackData.Add(new Line { mStart = prev_tright, mEnd = tright });
			}

			prev_tleft = tleft;
			prev_tright = tright;
		}
	}

	// A set of line segments to render a race track
	private struct Line
	{
		public RVec3 mStart;
		public RVec3 mEnd;
	}
	private List<Line> mTrackData = new List<Line>();
}
