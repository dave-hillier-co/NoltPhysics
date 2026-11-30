// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// How the swing limit behaves
/// </summary>
public enum SwingType : byte
{
	/// <summary>
	/// Swing is limited by a cone shape, note that this cone starts to deform for larger swing angles. Cone limits only support limits that are symmetric around 0.
	/// </summary>
	Cone,
	/// <summary>
	/// Swing is limited by a pyramid shape, note that this pyramid starts to deform for larger swing angles.
	/// </summary>
	Pyramid,
}

/// <summary>
/// Quaternion based constraint that decomposes the rotation in constraint space in swing and twist: q = q_swing * q_twist
/// where q_swing.x = 0 and where q_twist.y = q_twist.z = 0
///
/// - Rotation around the twist (x-axis) is within [twistMinAngle, twistMaxAngle].
/// - Rotation around the swing axis (y and z axis) are limited to an ellipsoid in quaternion space formed by the equation:
///
/// (q_swing.y / sin(inSwingYHalfAngle / 2))^2 + (q_swing.z / sin(inSwingZHalfAngle / 2))^2 &lt;= 1
///
/// Which roughly corresponds to an elliptic cone shape with major axis (inSwingYHalfAngle, inSwingZHalfAngle).
///
/// In case inSwingYHalfAngle = 0, the rotation around Y will be constrained to 0 and the rotation around Z
/// will be constrained between [-inSwingZHalfAngle, inSwingZHalfAngle]. Vice versa if inSwingZHalfAngle = 0.
/// </summary>
public struct SwingTwistConstraintPart
{
	public SwingTwistConstraintPart()
	{
	}

	/// <summary>
	/// Override the swing type
	/// </summary>
	public void SetSwingType(SwingType swingType) => _swingType = swingType;

	/// <summary>
	/// Get the swing type for this part
	/// </summary>
	public readonly SwingType GetSwingType() => _swingType;

	/// <summary>
	/// Set limits for this constraint (see description above for parameters)
	/// </summary>
	public void SetLimits(float twistMinAngle, float twistMaxAngle, float swingYMinAngle, float swingYMaxAngle, float swingZMinAngle, float swingZMaxAngle)
	{
		float lockedAngle = DegreesToRadians(0.5f);
		float freeAngle = DegreesToRadians(179.5f);

		// Assume sane input
		JPH.Assert(twistMinAngle <= twistMaxAngle);
		JPH.Assert(swingYMinAngle <= swingYMaxAngle);
		JPH.Assert(swingZMinAngle <= swingZMaxAngle);
		JPH.Assert(swingYMinAngle >= -JPH_PI && swingYMaxAngle <= JPH_PI);
		JPH.Assert(swingZMinAngle >= -JPH_PI && swingZMaxAngle <= JPH_PI);

		// Calculate the sine and cosine of the half angles
		Vec4 halfTwist = 0.5f * new Vec4(twistMinAngle, twistMaxAngle, 0, 0);
		Vec4 twistS, twistC;
		halfTwist.SinCos(out twistS, out twistC);
		Vec4 halfSwing = 0.5f * new Vec4(swingYMinAngle, swingYMaxAngle, swingZMinAngle, swingZMaxAngle);
		Vec4 swingS, swingC;
		halfSwing.SinCos(out swingS, out swingC);

		// Store half angles for pyramid limit
		_swingYHalfMinAngle = halfSwing.GetX();
		_swingYHalfMaxAngle = halfSwing.GetY();
		_swingZHalfMinAngle = halfSwing.GetZ();
		_swingZHalfMaxAngle = halfSwing.GetW();

		// Store axis flags which are used at runtime to quickly decided which constraints to apply
		_rotationFlags = 0;
		if (twistMinAngle > -lockedAngle && twistMaxAngle < lockedAngle)
		{
			_rotationFlags |= TwistXLocked;
			_sinTwistHalfMinAngle = 0.0f;
			_sinTwistHalfMaxAngle = 0.0f;
			_cosTwistHalfMinAngle = 1.0f;
			_cosTwistHalfMaxAngle = 1.0f;
		}
		else if (twistMinAngle < -freeAngle && twistMaxAngle > freeAngle)
		{
			_rotationFlags |= TwistXFree;
			_sinTwistHalfMinAngle = -1.0f;
			_sinTwistHalfMaxAngle = 1.0f;
			_cosTwistHalfMinAngle = 0.0f;
			_cosTwistHalfMaxAngle = 0.0f;
		}
		else
		{
			_sinTwistHalfMinAngle = twistS.GetX();
			_sinTwistHalfMaxAngle = twistS.GetY();
			_cosTwistHalfMinAngle = twistC.GetX();
			_cosTwistHalfMaxAngle = twistC.GetY();
		}

		if (swingYMinAngle > -lockedAngle && swingYMaxAngle < lockedAngle)
		{
			_rotationFlags |= SwingYLocked;
			_sinSwingYHalfMinAngle = 0.0f;
			_sinSwingYHalfMaxAngle = 0.0f;
			_cosSwingYHalfMinAngle = 1.0f;
			_cosSwingYHalfMaxAngle = 1.0f;
		}
		else if (swingYMinAngle < -freeAngle && swingYMaxAngle > freeAngle)
		{
			_rotationFlags |= SwingYFree;
			_sinSwingYHalfMinAngle = -1.0f;
			_sinSwingYHalfMaxAngle = 1.0f;
			_cosSwingYHalfMinAngle = 0.0f;
			_cosSwingYHalfMaxAngle = 0.0f;
		}
		else
		{
			_sinSwingYHalfMinAngle = swingS.GetX();
			_sinSwingYHalfMaxAngle = swingS.GetY();
			_cosSwingYHalfMinAngle = swingC.GetX();
			_cosSwingYHalfMaxAngle = swingC.GetY();
			JPH.Assert(_sinSwingYHalfMinAngle <= _sinSwingYHalfMaxAngle);
		}

		if (swingZMinAngle > -lockedAngle && swingZMaxAngle < lockedAngle)
		{
			_rotationFlags |= SwingZLocked;
			_sinSwingZHalfMinAngle = 0.0f;
			_sinSwingZHalfMaxAngle = 0.0f;
			_cosSwingZHalfMinAngle = 1.0f;
			_cosSwingZHalfMaxAngle = 1.0f;
		}
		else if (swingZMinAngle < -freeAngle && swingZMaxAngle > freeAngle)
		{
			_rotationFlags |= SwingZFree;
			_sinSwingZHalfMinAngle = -1.0f;
			_sinSwingZHalfMaxAngle = 1.0f;
			_cosSwingZHalfMinAngle = 0.0f;
			_cosSwingZHalfMaxAngle = 0.0f;
		}
		else
		{
			_sinSwingZHalfMinAngle = swingS.GetZ();
			_sinSwingZHalfMaxAngle = swingS.GetW();
			_cosSwingZHalfMinAngle = swingC.GetZ();
			_cosSwingZHalfMaxAngle = swingC.GetW();
			JPH.Assert(_sinSwingZHalfMinAngle <= _sinSwingZHalfMaxAngle);
		}
	}

	/// <summary>
	/// Flags to indicate which axis got clamped by ClampSwingTwist
	/// </summary>
	public const uint ClampedTwistMin = 1 << 0;
	public const uint ClampedTwistMax = 1 << 1;
	public const uint ClampedSwingYMin = 1 << 2;
	public const uint ClampedSwingYMax = 1 << 3;
	public const uint ClampedSwingZMin = 1 << 4;
	public const uint ClampedSwingZMax = 1 << 5;

	/// <summary>
	/// Helper function to determine if we're clamped against the min or max limit
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool DistanceToMinShorter(float deltaMin, float deltaMax)
	{
		// We're outside of the limits, get actual delta to min/max range
		// Note that a swing/twist of -1 and 1 represent the same angle, so if the difference is bigger than 1, the shortest angle is the other way around (2 - difference)
		// We should actually be working with angles rather than sin(angle / 2). When the difference is small the approximation is accurate, but
		// when working with extreme values the calculation is off and e.g. when the limit is between 0 and 180 a value of approx -60 will clamp
		// to 180 rather than 0 (you'd expect anything > -90 to go to 0).
		deltaMin = MathF.Abs(deltaMin);
		if (deltaMin > 1.0f) deltaMin = 2.0f - deltaMin;
		deltaMax = MathF.Abs(deltaMax);
		if (deltaMax > 1.0f) deltaMax = 2.0f - deltaMax;
		return deltaMin < deltaMax;
	}

	/// <summary>
	/// Clamp twist and swing against the constraint limits, returns which parts were clamped (everything assumed in constraint space)
	/// </summary>
	public readonly void ClampSwingTwist(ref Quat swing, ref Quat twist, out uint clampedAxis)
	{
		// Start with not clamped
		clampedAxis = 0;

		// Check that swing and twist quaternions don't contain rotations around the wrong axis
		JPH.Assert(swing.GetX() == 0.0f);
		JPH.Assert(twist.GetY() == 0.0f);
		JPH.Assert(twist.GetZ() == 0.0f);

		// Ensure quaternions have w > 0
		bool negateSwing = swing.GetW() < 0.0f;
		if (negateSwing)
			swing = -swing;
		bool negateTwist = twist.GetW() < 0.0f;
		if (negateTwist)
			twist = -twist;

		if ((_rotationFlags & TwistXLocked) != 0)
		{
			// Twist axis is locked, clamp whenever twist is not identity
			clampedAxis |= twist.GetX() != 0.0f ? (ClampedTwistMin | ClampedTwistMax) : 0;
			twist = Quat.Identity();
		}
		else if ((_rotationFlags & TwistXFree) == 0)
		{
			// Twist axis has limit, clamp whenever out of range
			float deltaMin = _sinTwistHalfMinAngle - twist.GetX();
			float deltaMax = twist.GetX() - _sinTwistHalfMaxAngle;
			if (deltaMin > 0.0f || deltaMax > 0.0f)
			{
				// Pick the twist that corresponds to the smallest delta
				if (DistanceToMinShorter(deltaMin, deltaMax))
				{
					twist = new Quat(_sinTwistHalfMinAngle, 0, 0, _cosTwistHalfMinAngle);
					clampedAxis |= ClampedTwistMin;
				}
				else
				{
					twist = new Quat(_sinTwistHalfMaxAngle, 0, 0, _cosTwistHalfMaxAngle);
					clampedAxis |= ClampedTwistMax;
				}
			}
		}

		// Clamp swing
		if ((_rotationFlags & SwingYLocked) != 0)
		{
			if ((_rotationFlags & SwingZLocked) != 0)
			{
				// Both swing Y and Z are disabled, no degrees of freedom in swing
				clampedAxis |= swing.GetY() != 0.0f ? (ClampedSwingYMin | ClampedSwingYMax) : 0;
				clampedAxis |= swing.GetZ() != 0.0f ? (ClampedSwingZMin | ClampedSwingZMax) : 0;
				swing = Quat.Identity();
			}
			else
			{
				// Swing Y angle disabled, only 1 degree of freedom in swing
				clampedAxis |= swing.GetY() != 0.0f ? (ClampedSwingYMin | ClampedSwingYMax) : 0;
				float deltaMin = _sinSwingZHalfMinAngle - swing.GetZ();
				float deltaMax = swing.GetZ() - _sinSwingZHalfMaxAngle;
				if (deltaMin > 0.0f || deltaMax > 0.0f)
				{
					// Pick the swing that corresponds to the smallest delta
					if (DistanceToMinShorter(deltaMin, deltaMax))
					{
						swing = new Quat(0, 0, _sinSwingZHalfMinAngle, _cosSwingZHalfMinAngle);
						clampedAxis |= ClampedSwingZMin;
					}
					else
					{
						swing = new Quat(0, 0, _sinSwingZHalfMaxAngle, _cosSwingZHalfMaxAngle);
						clampedAxis |= ClampedSwingZMax;
					}
				}
				else if ((clampedAxis & ClampedSwingYMin) != 0)
				{
					float z = swing.GetZ();
					swing = new Quat(0, 0, z, Sqrt(1.0f - Square(z)));
				}
			}
		}
		else if ((_rotationFlags & SwingZLocked) != 0)
		{
			// Swing Z angle disabled, only 1 degree of freedom in swing
			clampedAxis |= swing.GetZ() != 0.0f ? (ClampedSwingZMin | ClampedSwingZMax) : 0;
			float deltaMin = _sinSwingYHalfMinAngle - swing.GetY();
			float deltaMax = swing.GetY() - _sinSwingYHalfMaxAngle;
			if (deltaMin > 0.0f || deltaMax > 0.0f)
			{
				// Pick the swing that corresponds to the smallest delta
				if (DistanceToMinShorter(deltaMin, deltaMax))
				{
					swing = new Quat(0, _sinSwingYHalfMinAngle, 0, _cosSwingYHalfMinAngle);
					clampedAxis |= ClampedSwingYMin;
				}
				else
				{
					swing = new Quat(0, _sinSwingYHalfMaxAngle, 0, _cosSwingYHalfMaxAngle);
					clampedAxis |= ClampedSwingYMax;
				}
			}
			else if ((clampedAxis & ClampedSwingZMin) != 0)
			{
				float y = swing.GetY();
				swing = new Quat(0, y, 0, Sqrt(1.0f - Square(y)));
			}
		}
		else
		{
			// Two degrees of freedom
			if (_swingType == SwingType.Cone)
			{
				// Use ellipse to solve limits
				Ellipse ellipse = new(_sinSwingYHalfMaxAngle, _sinSwingZHalfMaxAngle);
				Float2 point = new(swing.GetY(), swing.GetZ());
				if (!ellipse.IsInside(point))
				{
					Float2 closest = ellipse.GetClosestPoint(point);
					swing = new Quat(0, closest.x, closest.y, Sqrt((0.0f < (1.0f - Square(closest.x) - Square(closest.y)) ? (1.0f - Square(closest.x) - Square(closest.y)) : 0.0f)));
					clampedAxis |= ClampedSwingYMin | ClampedSwingYMax | ClampedSwingZMin | ClampedSwingZMax; // We're not using the flags on which side we got clamped here
				}
			}
			else
			{
				// Use pyramid to solve limits
				// The quaternion rotating by angle y around the Y axis then rotating by angle z around the Z axis is:
				// q = Quat::sRotation(Vec3::sAxisZ(), z) * Quat::sRotation(Vec3::sAxisY(), y)
				// [q.x, q.y, q.z, q.w] = [-sin(y / 2) * sin(z / 2), sin(y / 2) * cos(z / 2), cos(y / 2) * sin(z / 2), cos(y / 2) * cos(z / 2)]
				// So we can calculate y / 2 = atan2(q.y, q.w) and z / 2 = atan2(q.z, q.w)
				Vec4 halfAngle = Vec4.ATan2(swing.XYZW.Swizzle(SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Z), swing.XYZW.SplatW());
				Vec4 minHalfAngle = new(_swingYHalfMinAngle, _swingYHalfMinAngle, _swingZHalfMinAngle, _swingZHalfMinAngle);
				Vec4 maxHalfAngle = new(_swingYHalfMaxAngle, _swingYHalfMaxAngle, _swingZHalfMaxAngle, _swingZHalfMaxAngle);
				Vec4 clampedHalfAngle = Vec4.Min(Vec4.Max(halfAngle, minHalfAngle), maxHalfAngle);
				UVec4 unclamped = Vec4.sEquals(halfAngle, clampedHalfAngle);
				if (!unclamped.TestAllTrue())
				{
					// We now calculate the quaternion again using the formula for q above,
					// but we leave out the x component in order to not introduce twist
					Vec4 s, c;
					clampedHalfAngle.SinCos(out s, out c);
					swing = new Quat(0, s.GetY() * c.GetZ(), c.GetY() * s.GetZ(), c.GetY() * c.GetZ()).Normalized();
					clampedAxis |= ClampedSwingYMin | ClampedSwingYMax | ClampedSwingZMin | ClampedSwingZMax; // We're not using the flags on which side we got clamped here
				}
			}
		}

		// Flip sign back
		if (negateSwing)
			swing = -swing;
		if (negateTwist)
			twist = -twist;

		JPH.Assert(swing.IsNormalized());
		JPH.Assert(twist.IsNormalized());
	}

	/// <summary>
	/// Calculate properties used during the functions below
	/// </summary>
	/// <param name="body1">The first body that this constraint is attached to</param>
	/// <param name="body2">The second body that this constraint is attached to</param>
	/// <param name="constraintRotation">The current rotation of the constraint in constraint space</param>
	/// <param name="constraintToWorld">Rotates from constraint space into world space</param>
	public void CalculateConstraintProperties(Body body1, Body body2, Quat constraintRotation, Quat constraintToWorld)
	{
		// Decompose into swing and twist
		Quat qSwing, qTwist;
		constraintRotation.GetSwingTwist(out qSwing, out qTwist);

		// Clamp against joint limits
		Quat qClampedSwing = qSwing, qClampedTwist = qTwist;
		uint clampedAxis;
		ClampSwingTwist(ref qClampedSwing, ref qClampedTwist, out clampedAxis);

		if ((_rotationFlags & SwingYLocked) != 0)
		{
			Quat twistToWorld = constraintToWorld * qSwing;
			_worldSpaceSwingLimitYRotationAxis = twistToWorld.RotateAxisY();
			_worldSpaceSwingLimitZRotationAxis = twistToWorld.RotateAxisZ();

			if ((_rotationFlags & SwingZLocked) != 0)
			{
				// Swing fully locked
				_swingLimitYConstraintPart.CalculateConstraintProperties(body1, body2, _worldSpaceSwingLimitYRotationAxis);
				_swingLimitZConstraintPart.CalculateConstraintProperties(body1, body2, _worldSpaceSwingLimitZRotationAxis);
			}
			else
			{
				// Swing only locked around Y
				_swingLimitYConstraintPart.CalculateConstraintProperties(body1, body2, _worldSpaceSwingLimitYRotationAxis);
				if ((clampedAxis & (ClampedSwingZMin | ClampedSwingZMax)) != 0)
				{
					if ((clampedAxis & ClampedSwingZMin) != 0)
						_worldSpaceSwingLimitZRotationAxis = -_worldSpaceSwingLimitZRotationAxis; // Flip axis if hitting min limit because the impulse limit is going to be between [-FLT_MAX, 0]
					_swingLimitZConstraintPart.CalculateConstraintProperties(body1, body2, _worldSpaceSwingLimitZRotationAxis);
				}
				else
					_swingLimitZConstraintPart.Deactivate();
			}
		}
		else if ((_rotationFlags & SwingZLocked) != 0)
		{
			// Swing only locked around Z
			Quat twistToWorld = constraintToWorld * qSwing;
			_worldSpaceSwingLimitYRotationAxis = twistToWorld.RotateAxisY();
			_worldSpaceSwingLimitZRotationAxis = twistToWorld.RotateAxisZ();

			if ((clampedAxis & (ClampedSwingYMin | ClampedSwingYMax)) != 0)
			{
				if ((clampedAxis & ClampedSwingYMin) != 0)
					_worldSpaceSwingLimitYRotationAxis = -_worldSpaceSwingLimitYRotationAxis; // Flip axis if hitting min limit because the impulse limit is going to be between [-FLT_MAX, 0]
				_swingLimitYConstraintPart.CalculateConstraintProperties(body1, body2, _worldSpaceSwingLimitYRotationAxis);
			}
			else
				_swingLimitYConstraintPart.Deactivate();
			_swingLimitZConstraintPart.CalculateConstraintProperties(body1, body2, _worldSpaceSwingLimitZRotationAxis);
		}
		else if ((_rotationFlags & SwingYZFree) != SwingYZFree)
		{
			// Swing has limits around Y and Z
			if ((clampedAxis & (ClampedSwingYMin | ClampedSwingYMax | ClampedSwingZMin | ClampedSwingZMax)) != 0)
			{
				// Calculate axis of rotation from clamped swing to swing
				Vec3 current = (constraintToWorld * qSwing).RotateAxisX();
				Vec3 desired = (constraintToWorld * qClampedSwing).RotateAxisX();
				_worldSpaceSwingLimitYRotationAxis = desired.Cross(current);
				float len = _worldSpaceSwingLimitYRotationAxis.Length();
				if (len != 0.0f)
				{
					_worldSpaceSwingLimitYRotationAxis /= len;
					_swingLimitYConstraintPart.CalculateConstraintProperties(body1, body2, _worldSpaceSwingLimitYRotationAxis);
				}
				else
					_swingLimitYConstraintPart.Deactivate();
			}
			else
				_swingLimitYConstraintPart.Deactivate();
			_swingLimitZConstraintPart.Deactivate();
		}
		else
		{
			// No swing limits
			_swingLimitYConstraintPart.Deactivate();
			_swingLimitZConstraintPart.Deactivate();
		}

		if ((_rotationFlags & TwistXLocked) != 0)
		{
			// Twist locked, always activate constraint
			_worldSpaceTwistLimitRotationAxis = (constraintToWorld * qSwing).RotateAxisX();
			_twistLimitConstraintPart.CalculateConstraintProperties(body1, body2, _worldSpaceTwistLimitRotationAxis);
		}
		else if ((_rotationFlags & TwistXFree) == 0)
		{
			// Twist has limits
			if ((clampedAxis & (ClampedTwistMin | ClampedTwistMax)) != 0)
			{
				_worldSpaceTwistLimitRotationAxis = (constraintToWorld * qSwing).RotateAxisX();
				if ((clampedAxis & ClampedTwistMin) != 0)
					_worldSpaceTwistLimitRotationAxis = -_worldSpaceTwistLimitRotationAxis; // Flip axis if hitting min limit because the impulse limit is going to be between [-FLT_MAX, 0]
				_twistLimitConstraintPart.CalculateConstraintProperties(body1, body2, _worldSpaceTwistLimitRotationAxis);
			}
			else
				_twistLimitConstraintPart.Deactivate();
		}
		else
		{
			// No twist limits
			_twistLimitConstraintPart.Deactivate();
		}
	}

	/// <summary>
	/// Deactivate this constraint
	/// </summary>
	public void Deactivate()
	{
		_swingLimitYConstraintPart.Deactivate();
		_swingLimitZConstraintPart.Deactivate();
		_twistLimitConstraintPart.Deactivate();
	}

	/// <summary>
	/// Check if constraint is active
	/// </summary>
	public readonly bool IsActive() => _swingLimitYConstraintPart.IsActive || _swingLimitZConstraintPart.IsActive || _twistLimitConstraintPart.IsActive;

	/// <summary>
	/// Must be called from the WarmStartVelocityConstraint call to apply the previous frame's impulses
	/// </summary>
	public void WarmStart(Body body1, Body body2, float warmStartImpulseRatio)
	{
		_swingLimitYConstraintPart.WarmStart(body1, body2, warmStartImpulseRatio);
		_swingLimitZConstraintPart.WarmStart(body1, body2, warmStartImpulseRatio);
		_twistLimitConstraintPart.WarmStart(body1, body2, warmStartImpulseRatio);
	}

	/// <summary>
	/// Iteratively update the velocity constraint. Makes sure d/dt C(...) = 0, where C is the constraint equation.
	/// </summary>
	public bool SolveVelocityConstraint(Body body1, Body body2)
	{
		bool impulse = false;

		// Solve swing constraint
		if (_swingLimitYConstraintPart.IsActive)
			impulse |= _swingLimitYConstraintPart.SolveVelocityConstraint(body1, body2, _worldSpaceSwingLimitYRotationAxis, -FLT_MAX, _sinSwingYHalfMinAngle == _sinSwingYHalfMaxAngle ? FLT_MAX : 0.0f);

		if (_swingLimitZConstraintPart.IsActive)
			impulse |= _swingLimitZConstraintPart.SolveVelocityConstraint(body1, body2, _worldSpaceSwingLimitZRotationAxis, -FLT_MAX, _sinSwingZHalfMinAngle == _sinSwingZHalfMaxAngle ? FLT_MAX : 0.0f);

		// Solve twist constraint
		if (_twistLimitConstraintPart.IsActive)
			impulse |= _twistLimitConstraintPart.SolveVelocityConstraint(body1, body2, _worldSpaceTwistLimitRotationAxis, -FLT_MAX, _sinTwistHalfMinAngle == _sinTwistHalfMaxAngle ? FLT_MAX : 0.0f);

		return impulse;
	}

	/// <summary>
	/// Iteratively update the position constraint. Makes sure C(...) = 0.
	/// </summary>
	/// <param name="body1">The first body that this constraint is attached to</param>
	/// <param name="body2">The second body that this constraint is attached to</param>
	/// <param name="constraintRotation">The current rotation of the constraint in constraint space</param>
	/// <param name="constraintToBody1">Rotates from constraint space to body 1 space</param>
	/// <param name="constraintToBody2">Rotates from constraint space to body 2 space</param>
	/// <param name="baumgarte">Baumgarte constant (fraction of the error to correct)</param>
	public readonly bool SolvePositionConstraint(Body body1, Body body2, Quat constraintRotation, Quat constraintToBody1, Quat constraintToBody2, float baumgarte)
	{
		Quat qSwing, qTwist;
		constraintRotation.GetSwingTwist(out qSwing, out qTwist);

		uint clampedAxis;
		ClampSwingTwist(ref qSwing, ref qTwist, out clampedAxis);

		// Solve rotation violations
		if (clampedAxis != 0)
		{
			RotationEulerConstraintPart part = new();
			Quat invInitialOrientation = constraintToBody2 * (constraintToBody1 * qSwing * qTwist).Conjugated();
			part.CalculateConstraintProperties(body1, Mat44.Rotation(body1.GetRotation()), body2, Mat44.Rotation(body2.GetRotation()));
			return part.SolvePositionConstraint(body1, body2, invInitialOrientation, baumgarte);
		}

		return false;
	}

	/// <summary>
	/// Return lagrange multiplier for swing
	/// </summary>
	public readonly float GetTotalSwingYLambda() => _swingLimitYConstraintPart.TotalLambda;

	public readonly float GetTotalSwingZLambda() => _swingLimitZConstraintPart.TotalLambda;

	/// <summary>
	/// Return lagrange multiplier for twist
	/// </summary>
	public readonly float GetTotalTwistLambda() => _twistLimitConstraintPart.TotalLambda;

	/// <summary>
	/// Save state of this constraint part
	/// </summary>
	public readonly void SaveState(StateRecorder stream)
	{
		_swingLimitYConstraintPart.SaveState(stream);
		_swingLimitZConstraintPart.SaveState(stream);
		_twistLimitConstraintPart.SaveState(stream);
	}

	/// <summary>
	/// Restore state of this constraint part
	/// </summary>
	public void RestoreState(StateRecorder stream)
	{
		_swingLimitYConstraintPart.RestoreState(stream);
		_swingLimitZConstraintPart.RestoreState(stream);
		_twistLimitConstraintPart.RestoreState(stream);
	}

	// CONFIGURATION PROPERTIES FOLLOW

	private enum RotationFlags
	{
		/// <summary>
		/// Indicates that axis is completely locked (cannot rotate around this axis)
		/// </summary>
		TwistXLocked = 1 << 0,
		SwingYLocked = 1 << 1,
		SwingZLocked = 1 << 2,

		/// <summary>
		/// Indicates that axis is completely free (can rotate around without limits)
		/// </summary>
		TwistXFree = 1 << 3,
		SwingYFree = 1 << 4,
		SwingZFree = 1 << 5,
		SwingYZFree = SwingYFree | SwingZFree
	}

	public const int TwistXLocked = 1 << 0;
	public const int SwingYLocked = 1 << 1;
	public const int SwingZLocked = 1 << 2;
	public const int TwistXFree = 1 << 3;
	public const int SwingYFree = 1 << 4;
	public const int SwingZFree = 1 << 5;
	public const int SwingYZFree = SwingYFree | SwingZFree;

	private byte _rotationFlags;

	// Constants
	private SwingType _swingType = SwingType.Cone;
	private float _sinTwistHalfMinAngle;
	private float _sinTwistHalfMaxAngle;
	private float _cosTwistHalfMinAngle;
	private float _cosTwistHalfMaxAngle;
	private float _swingYHalfMinAngle;
	private float _swingYHalfMaxAngle;
	private float _swingZHalfMinAngle;
	private float _swingZHalfMaxAngle;
	private float _sinSwingYHalfMinAngle;
	private float _sinSwingYHalfMaxAngle;
	private float _sinSwingZHalfMinAngle;
	private float _sinSwingZHalfMaxAngle;
	private float _cosSwingYHalfMinAngle;
	private float _cosSwingYHalfMaxAngle;
	private float _cosSwingZHalfMinAngle;
	private float _cosSwingZHalfMaxAngle;

	// RUN TIME PROPERTIES FOLLOW

	/// <summary>
	/// Rotation axis for the angle constraint parts
	/// </summary>
	private Vec3 _worldSpaceSwingLimitYRotationAxis;
	private Vec3 _worldSpaceSwingLimitZRotationAxis;
	private Vec3 _worldSpaceTwistLimitRotationAxis;

	/// <summary>
	/// The constraint parts
	/// </summary>
	private AngleConstraintPart _swingLimitYConstraintPart;
	private AngleConstraintPart _swingLimitZConstraintPart;
	private AngleConstraintPart _twistLimitConstraintPart;
}
