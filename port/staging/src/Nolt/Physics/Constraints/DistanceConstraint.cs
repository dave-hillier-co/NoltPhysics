// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// using namespace literals;

/// <summary>
/// Distance constraint settings, used to create a distance constraint
/// </summary>
public sealed class DistanceConstraintSettings : TwoBodyConstraintSettings
{
	// See: ConstraintSettings::SaveBinaryState
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		inStream.Write(mSpace);
		inStream.Write(mPoint1);
		inStream.Write(mPoint2);
		inStream.Write(mMinDistance);
		inStream.Write(mMaxDistance);
		mLimitsSpringSettings.SaveBinaryState(inStream);
	}

	/// <summary>
	/// Create an instance of this constraint
	/// </summary>
	public override TwoBodyConstraint Create(Body inBody1, Body inBody2)
	{
		return new DistanceConstraint(inBody1, inBody2, this);
	}

	/// <summary>
	/// This determines in which space the constraint is setup, all properties below should be in the specified space
	/// </summary>
	[Serialize(0)]
	public EConstraintSpace mSpace = EConstraintSpace.WorldSpace;

	/// <summary>
	/// Body 1 constraint reference frame (space determined by mSpace).
	/// Constraint will keep mPoint1 (a point on body 1) and mPoint2 (a point on body 2) at the same distance.
	/// Note that this constraint can be used as a cheap PointConstraint by setting mPoint1 = mPoint2 (but this removes only 1 degree of freedom instead of 3).
	/// </summary>
	[Serialize(1)]
	public RVec3 mPoint1 = RVec3.sZero();

	/// <summary>
	/// Body 2 constraint reference frame (space determined by mSpace)
	/// </summary>
	[Serialize(2)]
	public RVec3 mPoint2 = RVec3.sZero();

	/// <summary>
	/// Ability to override the distance range at which the two points are kept apart. If the value is negative, it will be replaced by the distance between mPoint1 and mPoint2 (works only if mSpace is world space).
	/// </summary>
	[Serialize(3)]
	public float mMinDistance = -1.0f;
	[Serialize(4)]
	public float mMaxDistance = -1.0f;

	/// <summary>
	/// When enabled, this makes the limits soft. When the constraint exceeds the limits, a spring force will pull it back.
	/// </summary>
	// PORT-TODO(other): JPH_ADD_ATTRIBUTE on dotted members mLimitsSpringSettings.mMode, mFrequency and mDamping names fields of SpringSettings, not of this class, so no [Serialize] rule applies
	// Renaming attributes to stay compatible with old versions of the library
	public SpringSettings mLimitsSpringSettings;

	// See: ConstraintSettings::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		inStream.Read(mSpace);
		inStream.Read(mPoint1);
		inStream.Read(mPoint2);
		inStream.Read(mMinDistance);
		inStream.Read(mMaxDistance);
		mLimitsSpringSettings.RestoreBinaryState(inStream);
	}
}

/// <summary>
/// This constraint is a stiff spring that holds 2 points at a fixed distance from each other
/// </summary>
public sealed class DistanceConstraint : TwoBodyConstraint
{
	/// <summary>
	/// Construct distance constraint
	/// </summary>
	public DistanceConstraint(Body inBody1, Body inBody2, DistanceConstraintSettings inSettings) : base(inBody1, inBody2, inSettings)
	{
		mMinDistance = inSettings.mMinDistance;
		mMaxDistance = inSettings.mMaxDistance;

		if (inSettings.mSpace == EConstraintSpace.WorldSpace)
		{
			// If all properties were specified in world space, take them to local space now
			mLocalSpacePosition1 = (Vec3)(inBody1.GetInverseCenterOfMassTransform() * inSettings.mPoint1);
			mLocalSpacePosition2 = (Vec3)(inBody2.GetInverseCenterOfMassTransform() * inSettings.mPoint2);
			mWorldSpacePosition1 = inSettings.mPoint1;
			mWorldSpacePosition2 = inSettings.mPoint2;
		}
		else
		{
			// If properties were specified in local space, we need to calculate world space positions
			mLocalSpacePosition1 = (Vec3)inSettings.mPoint1;
			mLocalSpacePosition2 = (Vec3)inSettings.mPoint2;
			mWorldSpacePosition1 = inBody1.GetCenterOfMassTransform() * inSettings.mPoint1;
			mWorldSpacePosition2 = inBody2.GetCenterOfMassTransform() * inSettings.mPoint2;
		}

		// Store distance we want to keep between the world space points
		float distance = ((Vec3)(mWorldSpacePosition2 - mWorldSpacePosition1)).Length();
		float min_distance, max_distance;
		if (mMinDistance < 0.0f && mMaxDistance < 0.0f)
		{
			min_distance = max_distance = distance;
		}
		else
		{
			min_distance = mMinDistance < 0.0f ? min(distance, mMaxDistance) : mMinDistance;
			max_distance = mMaxDistance < 0.0f ? max(distance, mMinDistance) : mMaxDistance;
		}
		SetDistance(min_distance, max_distance);

		// Most likely gravity is going to tear us apart (this is only used when the distance between the points = 0)
		mWorldSpaceNormal = Vec3.sAxisY();

		// Store spring settings
		SetLimitsSpringSettings(inSettings.mLimitsSpringSettings);
	}

	// Generic interface of a constraint
	public override EConstraintSubType GetSubType()
	{
		return EConstraintSubType.Distance;
	}

	public override void NotifyShapeChanged(in BodyID inBodyID, Vec3Arg inDeltaCOM)
	{
		if (mBody1.GetID() == inBodyID)
			mLocalSpacePosition1 -= inDeltaCOM;
		else if (mBody2.GetID() == inBodyID)
			mLocalSpacePosition2 -= inDeltaCOM;
	}

	public override void SetupVelocityConstraint(float inDeltaTime)
	{
		CalculateConstraintProperties(inDeltaTime);
	}

	public override void ResetWarmStart()
	{
		mAxisConstraint.Deactivate();
	}

	public override void WarmStartVelocityConstraint(float inWarmStartImpulseRatio)
	{
		mAxisConstraint.WarmStart(mBody1, mBody2, mWorldSpaceNormal, inWarmStartImpulseRatio);
	}

	public override bool SolveVelocityConstraint(float inDeltaTime)
	{
		if (mAxisConstraint.IsActive())
			return mAxisConstraint.SolveVelocityConstraint(mBody1, mBody2, mWorldSpaceNormal, mMinLambda, mMaxLambda);
		else
			return false;
	}

	public override bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte)
	{
		if (mLimitsSpringSettings.mFrequency <= 0.0f) // When the spring is active, we don't need to solve the position constraint
		{
			float distance = ((Vec3)(mWorldSpacePosition2 - mWorldSpacePosition1)).Dot(mWorldSpaceNormal);

			// Calculate position error
			float position_error = 0.0f;
			if (distance < mMinDistance)
				position_error = distance - mMinDistance;
			else if (distance > mMaxDistance)
				position_error = distance - mMaxDistance;

			if (position_error != 0.0f)
			{
				// Update constraint properties (bodies may have moved)
				CalculateConstraintProperties(inDeltaTime);

				return mAxisConstraint.SolvePositionConstraint(mBody1, mBody2, mWorldSpaceNormal, position_error, inBaumgarte);
			}
		}

		return false;
	}

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer inRenderer)
	{
		// Draw constraint
		Vec3 delta = (Vec3)(mWorldSpacePosition2 - mWorldSpacePosition1);
		float len = delta.Length();
		if (len < mMinDistance)
		{
			RVec3 real_end_pos = mWorldSpacePosition1 + (len > 0.0f ? delta * mMinDistance / len : new Vec3(0, len, 0));
			inRenderer.DrawLine(mWorldSpacePosition1, mWorldSpacePosition2, Color.sGreen);
			inRenderer.DrawLine(mWorldSpacePosition2, real_end_pos, Color.sYellow);
		}
		else if (len > mMaxDistance)
		{
			RVec3 real_end_pos = mWorldSpacePosition1 + (len > 0.0f ? delta * mMaxDistance / len : new Vec3(0, len, 0));
			inRenderer.DrawLine(mWorldSpacePosition1, real_end_pos, Color.sGreen);
			inRenderer.DrawLine(real_end_pos, mWorldSpacePosition2, Color.sRed);
		}
		else
			inRenderer.DrawLine(mWorldSpacePosition1, mWorldSpacePosition2, Color.sGreen);

		// Draw constraint end points
		inRenderer.DrawMarker(mWorldSpacePosition1, Color.sWhite, 0.1f);
		inRenderer.DrawMarker(mWorldSpacePosition2, Color.sWhite, 0.1f);

		// Draw current length
		// PORT-TODO(other): 0.5_r is the Jolt Real user-defined literal; written as 0.5f because the Real type is not declared in this brief
		inRenderer.DrawText3D(0.5f * (mWorldSpacePosition1 + mWorldSpacePosition2), StringFormat("%.2f", (double)len));
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder inStream)
	{
		base.SaveState(inStream);

		mAxisConstraint.SaveState(inStream);
		inStream.Write(mWorldSpaceNormal); // When distance = 0, the normal is used from last frame so we need to store it
	}

	public override void RestoreState(StateRecorder inStream)
	{
		base.RestoreState(inStream);

		mAxisConstraint.RestoreState(inStream);
		inStream.Read(mWorldSpaceNormal);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		DistanceConstraintSettings settings = new DistanceConstraintSettings();
		ToConstraintSettings(settings);
		settings.mSpace = EConstraintSpace.LocalToBodyCOM;
		settings.mPoint1 = (RVec3)mLocalSpacePosition1;
		settings.mPoint2 = (RVec3)mLocalSpacePosition2;
		settings.mMinDistance = mMinDistance;
		settings.mMaxDistance = mMaxDistance;
		settings.mLimitsSpringSettings = mLimitsSpringSettings;
		return settings;
	}

	// See: TwoBodyConstraint
	public override Mat44 GetConstraintToBody1Matrix()
	{
		return Mat44.sTranslation(mLocalSpacePosition1);
	}

	public override Mat44 GetConstraintToBody2Matrix()
	{
		return Mat44.sTranslation(mLocalSpacePosition2);
	} // Note: Incorrect rotation as we don't track the original rotation difference, should not matter though as the constraint is not limiting rotation.

	/// <summary>
	/// Update the minimum and maximum distance for the constraint
	/// </summary>
	public void SetDistance(float inMinDistance, float inMaxDistance)
	{
		JPH.Assert(inMinDistance <= inMaxDistance);
		mMinDistance = inMinDistance;
		mMaxDistance = inMaxDistance;
	}

	public float GetMinDistance()
	{
		return mMinDistance;
	}

	public float GetMaxDistance()
	{
		return mMaxDistance;
	}

	/// <summary>
	/// Update the limits spring settings
	/// </summary>
	// const SpringSettings & GetLimitsSpringSettings() const { return mLimitsSpringSettings; }
	// PORT-TODO(other): C++ const and non-const GetLimitsSpringSettings overloads differ only in const, which C# cannot overload; the ref-returning overload is kept and the const overload above is a comment
	public ref SpringSettings GetLimitsSpringSettings()
	{
		return ref mLimitsSpringSettings;
	}

	public void SetLimitsSpringSettings(in SpringSettings inLimitsSpringSettings)
	{
		mLimitsSpringSettings = inLimitsSpringSettings;
	}

	/// <summary>
	/// @name Get Lagrange multiplier from last physics update (the linear impulse applied to satisfy the constraint)
	/// </summary>
	public float GetTotalLambdaPosition()
	{
		return mAxisConstraint.GetTotalLambda();
	}

	// Internal helper function to calculate the values below
	private void CalculateConstraintProperties(float inDeltaTime)
	{
		// Update world space positions (the bodies may have moved)
		mWorldSpacePosition1 = mBody1.GetCenterOfMassTransform() * mLocalSpacePosition1;
		mWorldSpacePosition2 = mBody2.GetCenterOfMassTransform() * mLocalSpacePosition2;

		// Calculate world space normal
		Vec3 delta = (Vec3)(mWorldSpacePosition2 - mWorldSpacePosition1);
		float delta_len = delta.Length();
		if (delta_len > 0.0f)
			mWorldSpaceNormal = delta / delta_len;

		// Calculate points relative to body
		// r1 + u = (p1 - x1) + (p2 - p1) = p2 - x1
		Vec3 r1_plus_u = (Vec3)(mWorldSpacePosition2 - mBody1.GetCenterOfMassPosition());
		Vec3 r2 = (Vec3)(mWorldSpacePosition2 - mBody2.GetCenterOfMassPosition());

		if (mMinDistance == mMaxDistance)
		{
			mAxisConstraint.CalculateConstraintPropertiesWithSettingsForLimit(inDeltaTime, mBody1, r1_plus_u, mBody2, r2, mWorldSpaceNormal, 0.0f, delta_len - mMinDistance, mLimitsSpringSettings);

			// Single distance, allow constraint forces in both directions
			mMinLambda = -FLT_MAX;
			mMaxLambda = FLT_MAX;
		}
		else if (delta_len <= mMinDistance)
		{
			mAxisConstraint.CalculateConstraintPropertiesWithSettingsForLimit(inDeltaTime, mBody1, r1_plus_u, mBody2, r2, mWorldSpaceNormal, 0.0f, delta_len - mMinDistance, mLimitsSpringSettings);

			// Allow constraint forces to make distance bigger only
			mMinLambda = 0;
			mMaxLambda = FLT_MAX;
		}
		else if (delta_len >= mMaxDistance)
		{
			mAxisConstraint.CalculateConstraintPropertiesWithSettingsForLimit(inDeltaTime, mBody1, r1_plus_u, mBody2, r2, mWorldSpaceNormal, 0.0f, delta_len - mMaxDistance, mLimitsSpringSettings);

			// Allow constraint forces to make distance smaller only
			mMinLambda = -FLT_MAX;
			mMaxLambda = 0;
		}
		else
			mAxisConstraint.Deactivate();
	}

	// CONFIGURATION PROPERTIES FOLLOW

	// Local space constraint positions
	private Vec3 mLocalSpacePosition1;
	private Vec3 mLocalSpacePosition2;

	// Min/max distance that must be kept between the world space points
	private float mMinDistance;
	private float mMaxDistance;

	// Soft constraint limits
	private SpringSettings mLimitsSpringSettings;

	// RUN TIME PROPERTIES FOLLOW

	// World space positions and normal
	private RVec3 mWorldSpacePosition1;
	private RVec3 mWorldSpacePosition2;
	private Vec3 mWorldSpaceNormal;

	// Depending on if the distance < min or distance > max we can apply forces to prevent further violations
	private float mMinLambda;
	private float mMaxLambda;

	// The constraint part
	private AxisConstraintPart mAxisConstraint;
}
