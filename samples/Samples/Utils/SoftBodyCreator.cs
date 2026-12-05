// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class SoftBodyCreator
{
	public static SoftBodySharedSettings CreateCloth(uint inGridSizeX = 30, uint inGridSizeZ = 30, float inGridSpacing = 0.75f)
	{
		return CreateCloth(inGridSizeX, inGridSizeZ, inGridSpacing, (uint _, uint __) => 1.0f);
	}

	public static SoftBodySharedSettings CreateCloth(uint inGridSizeX, uint inGridSizeZ, float inGridSpacing, Func<uint, uint, float> inVertexGetInvMass)
	{
		return CreateCloth(inGridSizeX, inGridSizeZ, inGridSpacing, inVertexGetInvMass, (uint _, uint __) => Vec3.Zero(), SoftBodySharedSettings.BendType.None, new SoftBodySharedSettings.VertexAttributes(1.0e-5f, 1.0e-5f, 1.0e-5f));
	}

	/// <summary>
	/// Create a square cloth
	/// @param inGridSizeX Number of points along the X axis
	/// @param inGridSizeZ Number of points along the Z axis
	/// @param inGridSpacing Distance between points
	/// @param inVertexGetInvMass Function that determines the inverse mass of each vertex
	/// </summary>
	[SkipLocalsInit]
	public static SoftBodySharedSettings CreateCloth(uint inGridSizeX, uint inGridSizeZ, float inGridSpacing, Func<uint, uint, float> inVertexGetInvMass, Func<uint, uint, Vec3> inVertexPerturbation, SoftBodySharedSettings.BendType inBendType, in SoftBodySharedSettings.VertexAttributes inVertexAttributes)
	{
		float cOffsetX = -0.5f * inGridSpacing * (inGridSizeX - 1);
		float cOffsetZ = -0.5f * inGridSpacing * (inGridSizeZ - 1);

		// Create settings
		SoftBodySharedSettings settings = new SoftBodySharedSettings();
		for (uint z = 0; z < inGridSizeZ; ++z)
			for (uint x = 0; x < inGridSizeX; ++x)
			{
				SoftBodySharedSettings.Vertex v = new SoftBodySharedSettings.Vertex();
				Vec3 position = inVertexPerturbation(x, z) + new Vec3(cOffsetX + x * inGridSpacing, 0.0f, cOffsetZ + z * inGridSpacing);
				position.StoreFloat3(out v.Position);
				v.InvMass = inVertexGetInvMass(x, z);
				settings.Vertices.Add(v);
			}

		// Function to get the vertex index of a point on the cloth
		var vertex_index = uint (uint inX, uint inY) =>
		{
			return inX + inY * inGridSizeX;
		};

		// Create faces
		for (uint z = 0; z < inGridSizeZ - 1; ++z)
			for (uint x = 0; x < inGridSizeX - 1; ++x)
			{
				SoftBodySharedSettings.Face f = new SoftBodySharedSettings.Face();
				f.mVertex[0] = vertex_index(x, z);
				f.mVertex[1] = vertex_index(x, z + 1);
				f.mVertex[2] = vertex_index(x + 1, z + 1);
				settings.AddFace(f);

				f.mVertex[1] = vertex_index(x + 1, z + 1);
				f.mVertex[2] = vertex_index(x + 1, z);
				settings.AddFace(f);
			}

		// Create constraints
		settings.CreateConstraints(new ReadOnlySpan<SoftBodySharedSettings.VertexAttributes>(in inVertexAttributes), inBendType);

		// Optimize the settings
		settings.Optimize();

		return settings;
	}

	/// <summary>
	/// Same as above but fixates the corners of the cloth
	/// </summary>
	public static SoftBodySharedSettings CreateClothWithFixatedCorners(uint inGridSizeX = 30, uint inGridSizeZ = 30, float inGridSpacing = 0.75f)
	{
		var inv_mass = (uint inX, uint inZ) => {
			return (inX == 0 && inZ == 0)
				|| (inX == inGridSizeX - 1 && inZ == 0)
				|| (inX == 0 && inZ == inGridSizeZ - 1)
				|| (inX == inGridSizeX - 1 && inZ == inGridSizeZ - 1)? 0.0f : 1.0f;
		};

		return CreateCloth(inGridSizeX, inGridSizeZ, inGridSpacing, inv_mass, (inX, inZ) => Vec3.Zero(), SoftBodySharedSettings.BendType.None, new SoftBodySharedSettings.VertexAttributes(1.0e-5f, 1.0e-5f, 1.0e-5f));
	}

	public static SoftBodySharedSettings CreateSphere(float inRadius = 1.0f, uint inNumTheta = 10, uint inNumPhi = 20)
	{
		return CreateSphere(inRadius, inNumTheta, inNumPhi, SoftBodySharedSettings.BendType.None, new SoftBodySharedSettings.VertexAttributes(1.0e-4f, 1.0e-4f, 1.0e-3f));
	}

	/// <summary>
	/// Create a hollow sphere
	/// @param inRadius Radius of the sphere
	/// @param inNumTheta Number of segments in the theta direction
	/// @param inNumPhi Number of segments in the phi direction
	/// </summary>
	[SkipLocalsInit]
	public static SoftBodySharedSettings CreateSphere(float inRadius, uint inNumTheta, uint inNumPhi, SoftBodySharedSettings.BendType inBendType, in SoftBodySharedSettings.VertexAttributes inVertexAttributes)
	{
		// Create settings
		SoftBodySharedSettings settings = new SoftBodySharedSettings();

		// Create vertices
		// NOTE: This is not how you should create a soft body sphere, we explicitly use polar coordinates to make the vertices unevenly distributed.
		// Doing it this way tests the pressure algorithm as it receives non-uniform triangles. Better is to use uniform triangles,
		// see the use of DebugRenderer::Create8thSphere for an example.
		SoftBodySharedSettings.Vertex v = new SoftBodySharedSettings.Vertex();
		(inRadius * Vec3.UnitSpherical(0, 0)).StoreFloat3(out v.Position);
		settings.Vertices.Add(v);
		(inRadius * Vec3.UnitSpherical(JPH_PI, 0)).StoreFloat3(out v.Position);
		settings.Vertices.Add(v);
		for (uint theta = 1; theta < inNumTheta - 1; ++theta)
			for (uint phi = 0; phi < inNumPhi; ++phi)
			{
				(inRadius * Vec3.UnitSpherical(JPH_PI * theta / (inNumTheta - 1), 2.0f * JPH_PI * phi / inNumPhi)).StoreFloat3(out v.Position);
				settings.Vertices.Add(v);
			}

		// Function to get the vertex index of a point on the sphere
		var vertex_index = uint (uint inTheta, uint inPhi) =>
		{
			if (inTheta == 0)
				return 0;
			else if (inTheta == inNumTheta - 1)
				return 1;
			else
				return 2 + (inTheta - 1) * inNumPhi + inPhi % inNumPhi;
		};

		// Create faces
		SoftBodySharedSettings.Face f = new SoftBodySharedSettings.Face();
		for (uint phi = 0; phi < inNumPhi; ++phi)
		{
			for (uint theta = 0; theta < inNumTheta - 2; ++theta)
			{
				f.mVertex[0] = vertex_index(theta, phi);
				f.mVertex[1] = vertex_index(theta + 1, phi);
				f.mVertex[2] = vertex_index(theta + 1, phi + 1);
				settings.AddFace(f);

				if (theta > 0)
				{
					f.mVertex[1] = vertex_index(theta + 1, phi + 1);
					f.mVertex[2] = vertex_index(theta, phi + 1);
					settings.AddFace(f);
				}
			}

			f.mVertex[0] = vertex_index(inNumTheta - 2, phi + 1);
			f.mVertex[1] = vertex_index(inNumTheta - 2, phi);
			f.mVertex[2] = vertex_index(inNumTheta - 1, 0);
			settings.AddFace(f);
		}

		// Create constraints
		settings.CreateConstraints(new ReadOnlySpan<SoftBodySharedSettings.VertexAttributes>(in inVertexAttributes), inBendType);

		// Optimize the settings
		settings.Optimize();

		return settings;
	}
}
