// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Describes the mass and inertia properties of a body. Used during body construction only.
/// </summary>
public struct MassProperties
{
	/// <summary>
	/// Test if two MassProperties are equal
	/// </summary>
	public static bool operator ==(in MassProperties lhs, in MassProperties rhs) => lhs.Mass == rhs.Mass && lhs.Inertia == rhs.Inertia;

	public static bool operator !=(in MassProperties lhs, in MassProperties rhs) => !(lhs == rhs);

	public override readonly bool Equals(object inObject) => inObject is MassProperties other && this == other;

	public override int GetHashCode() => throw new NotSupportedException();

	/// <summary>
	/// Using eigendecomposition, decompose the inertia tensor into a diagonal matrix D and a right-handed rotation matrix R so that the inertia tensor is \f$R \: D \: R^{-1}\f$.
	/// @see https://en.wikipedia.org/wiki/Moment_of_inertia section 'Principal axes'
	/// </summary>
	/// <param name="rotation">The rotation matrix R</param>
	/// <param name="diagonal">The diagonal of the diagonal matrix D</param>
	/// <returns>True if successful, false if failed</returns>
	public readonly bool DecomposePrincipalMomentsOfInertia(out Mat44 rotation, ref Vec3 diagonal)
	{
		rotation = default;

		// Using eigendecomposition to get the principal components of the inertia tensor
		// See: https://en.wikipedia.org/wiki/Eigendecomposition_of_a_matrix
		Matrix_3_3 inertia = new();
		inertia.CopyPart(Inertia, 0, 0, 3, 3, 0, 0);
		Matrix_3_3 eigenVec = Matrix_3_3.Identity();
		Vector_3 eigenVal = new();
		if (!EigenValueSymmetric(inertia, ref eigenVec, ref eigenVal))
			return false;

		// Sort so that the biggest value goes first
		int[] indices = { 0, 1, 2 };
		InsertionSort(indices, 0, 3, (int left, int right) => eigenVal[(uint)left] > eigenVal[(uint)right]);

		// Convert to a regular Mat44 and Vec3
		rotation = Mat44.Identity();
		for (int i = 0; i < 3; ++i)
		{
			rotation.SetColumn3((uint)i, new Vec3(Unsafe.As<Vector_3, Float3>(ref eigenVec.GetColumn(indices[i]))));
			diagonal.SetComponent((uint)i, eigenVal[(uint)indices[i]]);
		}

		// Make sure that the rotation matrix is a right handed matrix
		if (rotation.GetAxisX().Cross(rotation.GetAxisY()).Dot(rotation.GetAxisZ()) < 0.0f)
			rotation.SetAxisZ(-rotation.GetAxisZ());

#if JPH_ENABLE_ASSERTS
		// Validate that the solution is correct, for each axis we want to make sure that the difference in inertia is
		// smaller than some fraction of the inertia itself in that axis
		Mat44 newInertia = rotation * Mat44.Scale(diagonal) * rotation.Inversed();
		for (int i = 0; i < 3; ++i)
			JPH.Assert(newInertia.GetColumn3((uint)i).IsClose(Inertia.GetColumn3((uint)i), Inertia.GetColumn3((uint)i).LengthSq() * 1.0e-10f));
#endif

		return true;
	}

	/// <summary>
	/// Set the mass and inertia of a box with edge size boxSize and density density
	/// </summary>
	public void SetMassAndInertiaOfSolidBox(Vec3 boxSize, float density)
	{
		// Calculate mass
		Mass = boxSize.GetX() * boxSize.GetY() * boxSize.GetZ() * density;

		// Calculate inertia
		Vec3 sizeSq = boxSize * boxSize;
		Vec3 scale = (sizeSq.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_X) + sizeSq.Swizzle(SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Y)) * (Mass / 12.0f);
		Inertia = Mat44.Scale(scale);
	}

	/// <summary>
	/// Set the mass and scale the inertia tensor to match the mass
	/// </summary>
	public void ScaleToMass(float mass)
	{
		if (Mass > 0.0f)
		{
			// Calculate how much we have to scale the inertia tensor
			float massScale = mass / Mass;

			// Update mass
			Mass = mass;

			// Update inertia tensor
			for (int i = 0; i < 3; ++i)
				Inertia.SetColumn4((uint)i, Inertia.GetColumn4((uint)i) * massScale);
		}
		else
		{
			// Just set the mass
			Mass = mass;
		}
	}

	/// <summary>
	/// Calculates the size of the solid box that has an inertia tensor diagonal inertiaDiagonal
	/// </summary>
	public static Vec3 GetEquivalentSolidBoxSize(float mass, Vec3 inertiaDiagonal)
	{
		// Moment of inertia of a solid box has diagonal:
		// mass / 12 * [size_y^2 + size_z^2, size_x^2 + size_z^2, size_x^2 + size_y^2]
		// Solving for size_x, size_y and size_y (diagonal and mass are known):
		Vec3 diagonal = inertiaDiagonal * (12.0f / mass);
		return new Vec3(Sqrt(0.5f * (-diagonal[0] + diagonal[1] + diagonal[2])), Sqrt(0.5f * (diagonal[0] - diagonal[1] + diagonal[2])), Sqrt(0.5f * (diagonal[0] + diagonal[1] - diagonal[2])));
	}

	/// <summary>
	/// Rotate the inertia by 3x3 matrix rotation
	/// </summary>
	public void Rotate(Mat44 rotation) => Inertia = rotation.Multiply3x3(Inertia).Multiply3x3RightTransposed(rotation);

	/// <summary>
	/// Translate the inertia by a vector translation
	/// </summary>
	public void Translate(Vec3 translation)
	{
		// Transform the inertia using the parallel axis theorem: I' = I + m * (translation^2 E - translation translation^T)
		// Where I is the original body's inertia and E the identity matrix
		// See: https://en.wikipedia.org/wiki/Parallel_axis_theorem
		Inertia += Mass * (Mat44.Scale(translation.Dot(translation)) - Mat44.OuterProduct(translation, translation));

		// Ensure that inertia is a 3x3 matrix, adding inertias causes the bottom right element to change
		Inertia.SetColumn4(3, new Vec4(0, 0, 0, 1));
	}

	/// <summary>
	/// Scale the mass and inertia by scale, note that elements can be &lt; 0 to flip the shape
	/// </summary>
	public void Scale(Vec3 scale)
	{
		// See: https://en.wikipedia.org/wiki/Moment_of_inertia#Inertia_tensor
		// The diagonal of the inertia tensor can be calculated like this:
		// Ixx = sum_{k = 1 to n}(m_k * (y_k^2 + z_k^2))
		// Iyy = sum_{k = 1 to n}(m_k * (x_k^2 + z_k^2))
		// Izz = sum_{k = 1 to n}(m_k * (x_k^2 + y_k^2))
		//
		// We want to isolate the terms x_k, y_k and z_k:
		// d = [0.5, 0.5, 0.5].[Ixx, Iyy, Izz]
		// [sum_{k = 1 to n}(m_k * x_k^2), sum_{k = 1 to n}(m_k * y_k^2), sum_{k = 1 to n}(m_k * z_k^2)] = [d, d, d] - [Ixx, Iyy, Izz]
		Vec3 diagonal = Inertia.GetDiagonal3();
		Vec3 xyzSq = Vec3.Replicate(Vec3.Replicate(0.5f).Dot(diagonal)) - diagonal;

		// When scaling a shape these terms change like this:
		// sum_{k = 1 to n}(m_k * (scale_x * x_k)^2) = scale_x^2 * sum_{k = 1 to n}(m_k * x_k^2)
		// Same for y_k and z_k
		// Using these terms we can calculate the new diagonal of the inertia tensor:
		Vec3 xyzScaledSq = scale * scale * xyzSq;
		float iXx = xyzScaledSq.GetY() + xyzScaledSq.GetZ();
		float iYy = xyzScaledSq.GetX() + xyzScaledSq.GetZ();
		float iZz = xyzScaledSq.GetX() + xyzScaledSq.GetY();

		// The off diagonal elements are calculated like:
		// Ixy = -sum_{k = 1 to n}(x_k y_k)
		// Ixz = -sum_{k = 1 to n}(x_k z_k)
		// Iyz = -sum_{k = 1 to n}(y_k z_k)
		// Scaling these is simple:
		float iXy = scale.GetX() * scale.GetY() * Inertia[0, 1];
		float iXz = scale.GetX() * scale.GetZ() * Inertia[0, 2];
		float iYz = scale.GetY() * scale.GetZ() * Inertia[1, 2];

		// Update inertia tensor
		Inertia[0, 0] = iXx;
		Inertia[0, 1] = iXy;
		Inertia[1, 0] = iXy;
		Inertia[1, 1] = iYy;
		Inertia[0, 2] = iXz;
		Inertia[2, 0] = iXz;
		Inertia[1, 2] = iYz;
		Inertia[2, 1] = iYz;
		Inertia[2, 2] = iZz;

		// Mass scales linear with volume (note that the scaling can be negative and we don't want the mass to become negative)
		float massScale = MathF.Abs(scale.GetX() * scale.GetY() * scale.GetZ());
		Mass *= massScale;

		// Inertia scales linear with mass. This updates the m_k terms above.
		Inertia *= massScale;

		// Ensure that the bottom right element is a 1 again
		Inertia[3, 3] = 1.0f;
	}

	/// <summary>
	/// Saves the state of this object in binary form to stream.
	/// </summary>
	public readonly void SaveBinaryState(StreamOut stream)
	{
		stream.Write(Mass);
		stream.Write(Inertia);
	}

	/// <summary>
	/// Restore the state of this object from stream.
	/// </summary>
	public void RestoreBinaryState(StreamIn stream)
	{
		stream.Read(ref Mass);
		stream.Read(ref Inertia);
	}

	/// <summary>
	/// Mass of the shape (kg)
	/// </summary>
	[Serialize(0, "mMass")]
	public float Mass;

	/// <summary>
	/// Inertia tensor of the shape (kg m^2)
	/// </summary>
	[Serialize(1, "mInertia")]
	public Mat44 Inertia;

	public MassProperties()
	{
		Mass = 0.0f;
		Inertia = Mat44.Zero();
	}
}
