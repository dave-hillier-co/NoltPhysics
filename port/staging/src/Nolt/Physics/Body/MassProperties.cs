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
	public static bool operator ==(in MassProperties inLHS, in MassProperties inRHS)
	{
		return inLHS.mMass == inRHS.mMass && inLHS.mInertia == inRHS.mInertia;
	}

	public static bool operator !=(in MassProperties inLHS, in MassProperties inRHS)
	{
		return !(inLHS == inRHS);
	}

	public override bool Equals(object inObject)
	{
		return inObject is MassProperties other && this == other;
	}

	public override int GetHashCode()
	{
		throw new NotSupportedException();
	}

	/// <summary>
	/// Using eigendecomposition, decompose the inertia tensor into a diagonal matrix D and a right-handed rotation matrix R so that the inertia tensor is \f$R \: D \: R^{-1}\f$.
	/// @see https://en.wikipedia.org/wiki/Moment_of_inertia section 'Principal axes'
	/// @param outRotation The rotation matrix R
	/// @param outDiagonal The diagonal of the diagonal matrix D
	/// @return True if successful, false if failed
	/// </summary>
	public readonly bool DecomposePrincipalMomentsOfInertia(out Mat44 outRotation, ref Vec3 outDiagonal)
	{
		outRotation = default;

		// Using eigendecomposition to get the principal components of the inertia tensor
		// See: https://en.wikipedia.org/wiki/Eigendecomposition_of_a_matrix
		Matrix_3_3 inertia = new Matrix_3_3();
		inertia.CopyPart(mInertia, 0, 0, 3, 3, 0, 0);
		Matrix_3_3 eigen_vec = Matrix_3_3.sIdentity();
		Vector_3 eigen_val = new Vector_3();
		if (!EigenValueSymmetric(inertia, eigen_vec, eigen_val))
			return false;

		// Sort so that the biggest value goes first
		int[] indices = { 0, 1, 2 };
		InsertionSort(indices, 0, 3, (int inLeft, int inRight) => eigen_val[inLeft] > eigen_val[inRight]);

		// Convert to a regular Mat44 and Vec3
		outRotation = Mat44.sIdentity();
		for (int i = 0; i < 3; ++i)
		{
			// PORT-TODO(cast): reinterpret_cast<Float3 &>(eigen_vec.GetColumn(indices[i])) reinterprets Vector_3 as Float3; the rules do not cover this pair
			outRotation.SetColumn3(i, new Vec3(eigen_vec.GetColumn(indices[i])));
			outDiagonal.SetComponent(i, eigen_val[indices[i]]);
		}

		// Make sure that the rotation matrix is a right handed matrix
		if (outRotation.GetAxisX().Cross(outRotation.GetAxisY()).Dot(outRotation.GetAxisZ()) < 0.0f)
			outRotation.SetAxisZ(-outRotation.GetAxisZ());

#if JPH_ENABLE_ASSERTS
		// Validate that the solution is correct, for each axis we want to make sure that the difference in inertia is
		// smaller than some fraction of the inertia itself in that axis
		Mat44 new_inertia = outRotation * Mat44.sScale(outDiagonal) * outRotation.Inversed();
		for (int i = 0; i < 3; ++i)
			JPH.Assert(new_inertia.GetColumn3(i).IsClose(mInertia.GetColumn3(i), mInertia.GetColumn3(i).LengthSq() * 1.0e-10f));
#endif

		return true;
	}

	/// <summary>
	/// Set the mass and inertia of a box with edge size inBoxSize and density inDensity
	/// </summary>
	public void SetMassAndInertiaOfSolidBox(Vec3Arg inBoxSize, float inDensity)
	{
		// Calculate mass
		mMass = inBoxSize.GetX() * inBoxSize.GetY() * inBoxSize.GetZ() * inDensity;

		// Calculate inertia
		Vec3 size_sq = inBoxSize * inBoxSize;
		Vec3 scale = (size_sq.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_X) + size_sq.Swizzle(SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Y)) * (mMass / 12.0f);
		mInertia = Mat44.sScale(scale);
	}

	/// <summary>
	/// Set the mass and scale the inertia tensor to match the mass
	/// </summary>
	public void ScaleToMass(float inMass)
	{
		if (mMass > 0.0f)
		{
			// Calculate how much we have to scale the inertia tensor
			float mass_scale = inMass / mMass;

			// Update mass
			mMass = inMass;

			// Update inertia tensor
			for (int i = 0; i < 3; ++i)
				mInertia.SetColumn4(i, mInertia.GetColumn4(i) * mass_scale);
		}
		else
		{
			// Just set the mass
			mMass = inMass;
		}
	}

	/// <summary>
	/// Calculates the size of the solid box that has an inertia tensor diagonal inInertiaDiagonal
	/// </summary>
	public static Vec3 sGetEquivalentSolidBoxSize(float inMass, Vec3Arg inInertiaDiagonal)
	{
		// Moment of inertia of a solid box has diagonal:
		// mass / 12 * [size_y^2 + size_z^2, size_x^2 + size_z^2, size_x^2 + size_y^2]
		// Solving for size_x, size_y and size_y (diagonal and mass are known):
		Vec3 diagonal = inInertiaDiagonal * (12.0f / inMass);
		return new Vec3(Sqrt(0.5f * (-diagonal[0] + diagonal[1] + diagonal[2])), Sqrt(0.5f * (diagonal[0] - diagonal[1] + diagonal[2])), Sqrt(0.5f * (diagonal[0] + diagonal[1] - diagonal[2])));
	}

	/// <summary>
	/// Rotate the inertia by 3x3 matrix inRotation
	/// </summary>
	public void Rotate(Mat44Arg inRotation)
	{
		mInertia = inRotation.Multiply3x3(mInertia).Multiply3x3RightTransposed(inRotation);
	}

	/// <summary>
	/// Translate the inertia by a vector inTranslation
	/// </summary>
	public void Translate(Vec3Arg inTranslation)
	{
		// Transform the inertia using the parallel axis theorem: I' = I + m * (translation^2 E - translation translation^T)
		// Where I is the original body's inertia and E the identity matrix
		// See: https://en.wikipedia.org/wiki/Parallel_axis_theorem
		mInertia += mMass * (Mat44.sScale(inTranslation.Dot(inTranslation)) - Mat44.sOuterProduct(inTranslation, inTranslation));

		// Ensure that inertia is a 3x3 matrix, adding inertias causes the bottom right element to change
		mInertia.SetColumn4(3, new Vec4(0, 0, 0, 1));
	}

	/// <summary>
	/// Scale the mass and inertia by inScale, note that elements can be &lt; 0 to flip the shape
	/// </summary>
	public void Scale(Vec3Arg inScale)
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
		Vec3 diagonal = mInertia.GetDiagonal3();
		Vec3 xyz_sq = Vec3.sReplicate(Vec3.sReplicate(0.5f).Dot(diagonal)) - diagonal;

		// When scaling a shape these terms change like this:
		// sum_{k = 1 to n}(m_k * (scale_x * x_k)^2) = scale_x^2 * sum_{k = 1 to n}(m_k * x_k^2)
		// Same for y_k and z_k
		// Using these terms we can calculate the new diagonal of the inertia tensor:
		Vec3 xyz_scaled_sq = inScale * inScale * xyz_sq;
		float i_xx = xyz_scaled_sq.GetY() + xyz_scaled_sq.GetZ();
		float i_yy = xyz_scaled_sq.GetX() + xyz_scaled_sq.GetZ();
		float i_zz = xyz_scaled_sq.GetX() + xyz_scaled_sq.GetY();

		// The off diagonal elements are calculated like:
		// Ixy = -sum_{k = 1 to n}(x_k y_k)
		// Ixz = -sum_{k = 1 to n}(x_k z_k)
		// Iyz = -sum_{k = 1 to n}(y_k z_k)
		// Scaling these is simple:
		float i_xy = inScale.GetX() * inScale.GetY() * mInertia[0, 1];
		float i_xz = inScale.GetX() * inScale.GetZ() * mInertia[0, 2];
		float i_yz = inScale.GetY() * inScale.GetZ() * mInertia[1, 2];

		// Update inertia tensor
		mInertia[0, 0] = i_xx;
		mInertia[0, 1] = i_xy;
		mInertia[1, 0] = i_xy;
		mInertia[1, 1] = i_yy;
		mInertia[0, 2] = i_xz;
		mInertia[2, 0] = i_xz;
		mInertia[1, 2] = i_yz;
		mInertia[2, 1] = i_yz;
		mInertia[2, 2] = i_zz;

		// Mass scales linear with volume (note that the scaling can be negative and we don't want the mass to become negative)
		float mass_scale = MathF.Abs(inScale.GetX() * inScale.GetY() * inScale.GetZ());
		mMass *= mass_scale;

		// Inertia scales linear with mass. This updates the m_k terms above.
		mInertia *= mass_scale;

		// Ensure that the bottom right element is a 1 again
		mInertia[3, 3] = 1.0f;
	}

	/// <summary>
	/// Saves the state of this object in binary form to inStream.
	/// </summary>
	public readonly void SaveBinaryState(StreamOut inStream)
	{
		inStream.Write(mMass);
		inStream.Write(mInertia);
	}

	/// <summary>
	/// Restore the state of this object from inStream.
	/// </summary>
	public void RestoreBinaryState(StreamIn inStream)
	{
		inStream.Read(mMass);
		inStream.Read(mInertia);
	}

	/// <summary>
	/// Mass of the shape (kg)
	/// </summary>
	[Serialize(0)]
	public float mMass;

	/// <summary>
	/// Inertia tensor of the shape (kg m^2)
	/// </summary>
	[Serialize(1)]
	public Mat44 mInertia;

	public MassProperties()
	{
		mMass = 0.0f;
		mInertia = Mat44.sZero();
	}
}
