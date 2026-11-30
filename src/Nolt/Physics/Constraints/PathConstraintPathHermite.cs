// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>A path that follows a Hermite spline</summary>
public sealed class PathConstraintPathHermite : PathConstraintPath
{
	// See PathConstraintPath::GetPathMaxFraction
	public override float GetPathMaxFraction() => (float)(IsLooping() ? _points.Count : _points.Count - 1);

	// See PathConstraintPath::GetClosestPoint
	public override float GetClosestPoint(Vec3Arg inPosition, float fractionHint)
	{
		int numPoints = (int)_points.Count;

		// Start with last point on the path, in the non-looping case we won't be visiting this point
		float bestDistSq = (_points[numPoints - 1].mPosition - inPosition).LengthSq();
		float bestT = (float)(numPoints - 1);

		// Loop over all points
		for (int i = 0, maxI = IsLooping() ? numPoints : numPoints - 1; i < maxI; ++i)
		{
			ref readonly Point p1 = ref CollectionsMarshal.AsSpan(_points)[i];
			ref readonly Point p2 = ref CollectionsMarshal.AsSpan(_points)[(i + 1) % numPoints];

			// Make the curve relative to inPosition
			Vec3 p1Pos = p1.mPosition - inPosition;
			Vec3 p2Pos = p2.mPosition - inPosition;

			// Get distance to p1
			float distSq = p1Pos.LengthSq();
			if (distSq < bestDistSq)
			{
				bestT = (float)i;
				bestDistSq = distSq;
			}

			// First find an interval for the closest point so that we can start doing Newton Raphson steps
			float tMin, tMax;
			sCalculateClosestPointThroughBisection(p1Pos, p1.mTangent, p2Pos, p2.mTangent, out tMin, out tMax);

			if (tMin == tMax)
			{
				// If the function above returned no interval then it found the root already and we can just calculate the distance
				Vec3 position, tangent;
				sCalculatePositionAndTangent(p1Pos, p1.mTangent, p2Pos, p2.mTangent, tMin, out position, out tangent);
				distSq = position.LengthSq();
				if (distSq < bestDistSq)
				{
					bestT = (float)i + tMin;
					bestDistSq = distSq;
				}
			}
			else
			{
				// Get closest distance along curve segment
				float t = sCalculateClosestPointThroughNewtonRaphson(p1Pos, p1.mTangent, p2Pos, p2.mTangent, tMin, tMax, out distSq);
				if (t >= 0.0f && t <= 1.0f && distSq < bestDistSq)
				{
					bestT = (float)i + t;
					bestDistSq = distSq;
				}
			}
		}

		return bestT;
	}

	// See PathConstraintPath::GetPointOnPath
	public override void GetPointOnPath(float fraction, out Vec3 pathPosition, out Vec3 pathTangent, out Vec3 pathNormal, out Vec3 pathBinormal)
	{
		// Determine which hermite spline segment we need
		int index;
		float t;
		GetIndexAndT(fraction, out index, out t);

		// Get the points on the segment
		ref readonly Point p1 = ref CollectionsMarshal.AsSpan(_points)[index];
		ref readonly Point p2 = ref CollectionsMarshal.AsSpan(_points)[(index + 1) % (int)_points.Count];

		// Calculate the position and tangent on the path
		Vec3 tangent;
		sCalculatePositionAndTangent(p1.mPosition, p1.mTangent, p2.mPosition, p2.mTangent, t, out pathPosition, out tangent);
		pathTangent = tangent.Normalized();

		// Just linearly interpolate the normal
		Vec3 normal = (1.0f - t) * p1.mNormal + t * p2.mNormal;

		// Calculate binormal
		pathBinormal = normal.Cross(pathTangent).Normalized();

		// Recalculate normal so it is perpendicular to both (linear interpolation will cause it not to be)
		pathNormal = pathTangent.Cross(pathBinormal);
		JPH.Assert(pathNormal.IsNormalized());
	}

	/// <summary>Adds a point to the path</summary>
	public void AddPoint(Vec3Arg position, Vec3Arg tangent, Vec3Arg normal) => _points.Add(new Point { mPosition = position, mTangent = tangent, mNormal = normal });

	// See: PathConstraintPath::SaveBinaryState
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(_points);
	}

	public struct Point
	{
		[Serialize(0)]
		/// <summary>Position on the path</summary>
		public Vec3 mPosition;

		[Serialize(1)]
		/// <summary>Tangent of the path, does not need to be normalized (in the direction of the path)</summary>
		public Vec3 mTangent;

		[Serialize(2)]
		/// <summary>Normal of the path (together with the tangent along the curve this forms a basis for the constraint)</summary>
		public Vec3 mNormal;
	}

	// See: PathConstraintPath::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref _points);
	}

	/// <summary>Helper function that returns the index of the path segment and the fraction t on the path segment based on the full path fraction</summary>
	private void GetIndexAndT(float fraction, out int outIndex, out float outT)
	{
		int numPoints = (int)_points.Count;

		// Start by truncating the fraction to get the index and storing the remainder in t
		int index = (int)MathF.Truncate(fraction);
		float t = fraction - (float)index;

		if (IsLooping())
		{
			JPH.Assert(!_points[0].mPosition.IsClose(_points[^1].mPosition), "A looping path should have a different first and last point!");

			// Make sure index is positive by adding a multiple of num_points
			if (index < 0)
				index += (-index / numPoints + 1) * numPoints;

			// Index needs to be modulo num_points
			index %= numPoints;
		}
		else
		{
			// Clamp against range of points
			if (index < 0)
			{
				index = 0;
				t = 0.0f;
			}
			else if (index >= numPoints - 1)
			{
				index = numPoints - 2;
				t = 1.0f;
			}
		}

		outIndex = index;
		outT = t;
	}

	// using Points = Array<Point>;

	/// <summary>Points on the Hermite spline</summary>
	[Serialize(0, "mPoints")]
	private List<Point> _points = new();

	// Calculate position and tangent for a Cubic Hermite Spline segment
	private static void sCalculatePositionAndTangent(Vec3Arg p1, Vec3Arg m1, Vec3Arg p2, Vec3Arg m2, float t, out Vec3 position, out Vec3 tangent)
	{
		// Calculate factors for Cubic Hermite Spline
		// See: https://en.wikipedia.org/wiki/Cubic_Hermite_spline
		float t2 = t * t;
		float t3 = t * t2;
		float h00 = 2.0f * t3 - 3.0f * t2 + 1.0f;
		float h10 = t3 - 2.0f * t2 + t;
		float h01 = -2.0f * t3 + 3.0f * t2;
		float h11 = t3 - t2;

		// Calculate d/dt for factors to calculate the tangent
		float ddtH00 = 6.0f * (t2 - t);
		float ddtH10 = 3.0f * t2 - 4.0f * t + 1.0f;
		float ddtH01 = -ddtH00;
		float ddtH11 = 3.0f * t2 - 2.0f * t;

		position = h00 * p1 + h10 * m1 + h01 * p2 + h11 * m2;
		tangent = ddtH00 * p1 + ddtH10 * m1 + ddtH01 * p2 + ddtH11 * m2;
	}

	// Calculate the closest point to the origin for a Cubic Hermite Spline segment
	// This is used to get an estimate for the interval in which the closest point can be found,
	// the interval [0, 1] is too big for Newton Raphson to work on because it is solving a 5th degree polynomial which may
	// have multiple local minima that are not the root. This happens especially when the path is straight (tangents aligned with inP2 - inP1).
	// Based on the bisection method: https://en.wikipedia.org/wiki/Bisection_method
	private static void sCalculateClosestPointThroughBisection(Vec3Arg p1, Vec3Arg m1, Vec3Arg p2, Vec3Arg m2, out float tMin, out float tMax)
	{
		tMin = 0.0f;
		tMax = 1.0f;

		// To get the closest point of the curve to the origin we need to solve:
		// d/dt P(t) . P(t) = 0 for t, where P(t) is the point on the curve segment
		// Using d/dt (a(t) . b(t)) = d/dt a(t) . b(t) + a(t) . d/dt b(t)
		// See: https://proofwiki.org/wiki/Derivative_of_Dot_Product_of_Vector-Valued_Functions
		// d/dt P(t) . P(t) = 2 P(t) d/dt P(t) = 2 P(t) . Tangent(t)

		// Calculate the derivative at t = 0, we know P(0) = inP1 and Tangent(0) = inM1
		float ddtMin = p1.Dot(m1); // Leaving out factor 2, we're only interested in the root
		if (MathF.Abs(ddtMin) < 1.0e-6f)
		{
			// Derivative is near zero, we found our root
			tMax = 0.0f;
			return;
		}
		bool ddtMinNegative = ddtMin < 0.0f;

		// Calculate derivative at t = 1, we know P(1) = inP2 and Tangent(1) = inM2
		float ddtMax = p2.Dot(m2);
		if (MathF.Abs(ddtMax) < 1.0e-6f)
		{
			// Derivative is near zero, we found our root
			tMin = 1.0f;
			return;
		}
		bool ddtMaxNegative = ddtMax < 0.0f;

		// If the signs of the derivative are not different, this algorithm can't find the root
		if (ddtMinNegative == ddtMaxNegative)
			return;

		// With 4 iterations we'll get a result accurate to 1 / 2^4 = 0.0625
		for (int iteration = 0; iteration < 4; ++iteration)
		{
			float tMid = 0.5f * (tMin + tMax);
			Vec3 position, tangent;
			sCalculatePositionAndTangent(p1, m1, p2, m2, tMid, out position, out tangent);
			float ddtMid = position.Dot(tangent);
			if (MathF.Abs(ddtMid) < 1.0e-6f)
			{
				// Derivative is near zero, we found our root
				tMin = tMax = tMid;
				return;
			}
			bool ddtMidNegative = ddtMid < 0.0f;

			// Update the search interval so that the signs of the derivative at both ends of the interval are still different
			if (ddtMidNegative == ddtMinNegative)
				tMin = tMid;
			else
				tMax = tMid;
		}
	}

	// Calculate the closest point to the origin for a Cubic Hermite Spline segment
	// Only considers the range t e [inTMin, inTMax] and will stop as soon as the closest point falls outside of that range
	private static float sCalculateClosestPointThroughNewtonRaphson(Vec3Arg p1, Vec3Arg m1, Vec3Arg p2, Vec3Arg m2, float tMin, float tMax, out float distanceSq)
	{
		// This is the closest position on the curve to the origin that we found
		Vec3 position = default;

		// Calculate the size of the interval
		float interval = tMax - tMin;

		// Start in the middle of the interval
		float t = 0.5f * (tMin + tMax);

		// Do max 10 iterations to prevent taking too much CPU time
		for (int iteration = 0; iteration < 10; ++iteration)
		{
			// Calculate derivative at t, see comment at sCalculateClosestPointThroughBisection for derivation of the equations
			Vec3 tangent;
			sCalculatePositionAndTangent(p1, m1, p2, m2, t, out position, out tangent);
			float ddt = position.Dot(tangent); // Leaving out factor 2, we're only interested in the root

			// Calculate derivative of ddt: d^2/dt P(t) . P(t) = d/dt (2 P(t) . Tangent(t))
			// = 2 (d/dt P(t)) . Tangent(t) + P(t) . d/dt Tangent(t)) = 2 (Tangent(t) . Tangent(t) + P(t) . d/dt Tangent(t))
			float d2dtH00 = 12.0f * t - 6.0f;
			float d2dtH10 = 6.0f * t - 4.0f;
			float d2dtH01 = -d2dtH00;
			float d2dtH11 = 6.0f * t - 2.0f;
			Vec3 ddtTangent = d2dtH00 * p1 + d2dtH10 * m1 + d2dtH01 * p2 + d2dtH11 * m2;
			float d2dt = tangent.Dot(tangent) + position.Dot(ddtTangent); // Leaving out factor 2, because we left it out above too

			// If d2dt is zero, the curve is flat and there are multiple t's for which we are closest to the origin, stop now
			if (d2dt == 0.0f)
				break;

			// Do a Newton Raphson step
			// See: https://en.wikipedia.org/wiki/Newton%27s_method
			// Clamp against [-interval, interval] to avoid overshooting too much, we're not interested outside the interval
			float delta = Clamp(-ddt / d2dt, -interval, interval);

			// If we're stepping away further from t e [inTMin, inTMax] stop now
			if ((t > tMax && delta > 0.0f) || (t < tMin && delta < 0.0f))
				break;

			// If we've converged, stop now
			t += delta;
			if (MathF.Abs(delta) < 1.0e-4f)
				break;
		}

		// Calculate the distance squared for the origin to the curve
		distanceSq = position.LengthSq();
		return t;
	}
}
