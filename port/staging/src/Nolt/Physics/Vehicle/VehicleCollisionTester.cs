// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that does collision detection between wheels and ground
/// </summary>
public abstract class VehicleCollisionTester
{
	// Virtual destructor

	/// <summary>
	/// Constructors
	/// </summary>
	public VehicleCollisionTester(ObjectLayer inObjectLayer) { mObjectLayer = inObjectLayer; }

	/// <summary>
	/// The object layer the wheel belongs to. This is used to determine which objects the wheel can collide with. Works as BodyCreationSettings::mObjectLayer.
	/// Used only when the ObjectLayerFilter is not overridden.
	/// </summary>
	public ObjectLayer GetObjectLayer() { return mObjectLayer; }
	public void SetObjectLayer(ObjectLayer inObjectLayer) { mObjectLayer = inObjectLayer; }

	/// <summary>
	/// Access to the broad phase layer filter, when set this overrides the object layer supplied in the constructor
	/// </summary>
	public void SetBroadPhaseLayerFilter(BroadPhaseLayerFilter inFilter) { mBroadPhaseLayerFilter = inFilter; }
	public BroadPhaseLayerFilter? GetBroadPhaseLayerFilter() { return mBroadPhaseLayerFilter; }

	/// <summary>
	/// Access to the object layer filter, when set this overrides the object layer supplied in the constructor
	/// </summary>
	public void SetObjectLayerFilter(ObjectLayerFilter inFilter) { mObjectLayerFilter = inFilter; }
	public ObjectLayerFilter? GetObjectLayerFilter() { return mObjectLayerFilter; }

	/// <summary>
	/// Access to the body filter, when set this overrides the default filter that filters out the vehicle body
	/// </summary>
	public void SetBodyFilter(BodyFilter inFilter) { mBodyFilter = inFilter; }
	public BodyFilter? GetBodyFilter() { return mBodyFilter; }

	/// <summary>
	/// Do a collision test with the world
	/// @param inPhysicsSystem The physics system that should be tested against
	/// @param inVehicleConstraint The vehicle constraint
	/// @param inWheelIndex Index of the wheel that we're testing collision for
	/// @param inOrigin Origin for the test, corresponds to the world space position for the suspension attachment point
	/// @param inDirection Direction for the test (unit vector, world space)
	/// @param inVehicleBodyID This body should be filtered out during collision detection to avoid self collisions
	/// @param outBody Body that the wheel collided with
	/// @param outSubShapeID Sub shape ID that the wheel collided with
	/// @param outContactPosition Contact point between wheel and floor, in world space
	/// @param outContactNormal Contact normal between wheel and floor, pointing away from the floor
	/// @param outSuspensionLength New length of the suspension [0, inSuspensionMaxLength]
	/// @return True when collision found, false if not
	/// </summary>
	public abstract bool Collide(PhysicsSystem inPhysicsSystem, VehicleConstraint inVehicleConstraint, uint inWheelIndex, RVec3Arg inOrigin, Vec3Arg inDirection, in BodyID inVehicleBodyID, out Body outBody, out SubShapeID outSubShapeID, out RVec3 outContactPosition, out Vec3 outContactNormal, out float outSuspensionLength);

	/// <summary>
	/// Do a cheap contact properties prediction based on the contact properties from the last collision test (provided as input parameters)
	/// @param inPhysicsSystem The physics system that should be tested against
	/// @param inVehicleConstraint The vehicle constraint
	/// @param inWheelIndex Index of the wheel that we're testing collision for
	/// @param inOrigin Origin for the test, corresponds to the world space position for the suspension attachment point
	/// @param inDirection Direction for the test (unit vector, world space)
	/// @param inVehicleBodyID The body ID for the vehicle itself
	/// @param ioBody Body that the wheel previously collided with
	/// @param ioSubShapeID Sub shape ID that the wheel collided with during the last check
	/// @param ioContactPosition Contact point between wheel and floor during the last check, in world space
	/// @param ioContactNormal Contact normal between wheel and floor during the last check, pointing away from the floor
	/// @param ioSuspensionLength New length of the suspension [0, inSuspensionMaxLength]
	/// </summary>
	public abstract void PredictContactProperties(PhysicsSystem inPhysicsSystem, VehicleConstraint inVehicleConstraint, uint inWheelIndex, RVec3Arg inOrigin, Vec3Arg inDirection, in BodyID inVehicleBodyID, ref Body ioBody, ref SubShapeID ioSubShapeID, ref RVec3 ioContactPosition, ref Vec3 ioContactNormal, ref float ioSuspensionLength);

	protected BroadPhaseLayerFilter? mBroadPhaseLayerFilter = null;
	protected ObjectLayerFilter? mObjectLayerFilter = null;
	protected BodyFilter? mBodyFilter = null;
	protected ObjectLayer mObjectLayer = cObjectLayerInvalid;
}

/// <summary>
/// Collision tester that tests collision using a raycast
/// </summary>
public class VehicleCollisionTesterRay : VehicleCollisionTester
{
	/// <summary>
	/// Constructor
	/// @param inObjectLayer The object layer the wheel belongs to. This is used to determine which objects the wheel can collide with. Works as BodyCreationSettings::mObjectLayer.
	/// @param inUp World space up vector, used to avoid colliding with vertical walls.
	/// @param inMaxSlopeAngle Max angle (rad) that is considered for colliding wheels. This is to avoid colliding with vertical walls.
	/// </summary>
	// PORT-TODO(other): C# default values must be constants; the source defaults Vec3::sAxisY() and DegreesToRadians(80.0f) are calls
	public VehicleCollisionTesterRay(ObjectLayer inObjectLayer, Vec3Arg inUp = Vec3.sAxisY(), float inMaxSlopeAngle = DegreesToRadians(80.0f)) : base(inObjectLayer) { mUp = inUp; mCosMaxSlopeAngle = Cos(inMaxSlopeAngle); }

	// See: VehicleCollisionTester
	private class Collide_MyCollector : CastRayCollector
	{
		public Collide_MyCollector(PhysicsSystem inPhysicsSystem, in RRayCast inRay, Vec3Arg inUpDirection, float inCosMaxSlopeAngle)
		{
			mPhysicsSystem = inPhysicsSystem;
			mRay = inRay;
			mUpDirection = inUpDirection;
			mCosMaxSlopeAngle = inCosMaxSlopeAngle;
		}

		public override void AddHit(in RayCastResult inResult)
		{
			// Test if this collision is closer than the previous one
			if (inResult.mFraction < GetEarlyOutFraction())
			{
				// Lock the body
				using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterfaceNoLock(), inResult.mBodyID);
				JPH.Assert(@lock.Succeeded()); // When this runs all bodies are locked so this should not fail
				Body body = @lock.GetBody();

				if (body.IsSensor())
					return;

				// Test that we're not hitting a vertical wall
				RVec3 contact_pos = mRay.GetPointOnRay(inResult.mFraction);
				Vec3 normal = body.GetWorldSpaceSurfaceNormal(inResult.mSubShapeID2, contact_pos);
				if (normal.Dot(mUpDirection) > mCosMaxSlopeAngle)
				{
					// Update early out fraction to this hit
					UpdateEarlyOutFraction(inResult.mFraction);

					// Get the contact properties
					mBody = body;
					mSubShapeID2 = inResult.mSubShapeID2;
					mContactPosition = contact_pos;
					mContactNormal = normal;
				}
			}
		}

		// Configuration
		public PhysicsSystem mPhysicsSystem;
		public RRayCast mRay;
		public Vec3 mUpDirection;
		public float mCosMaxSlopeAngle;

		// Resulting closest collision
		public Body? mBody = null;
		public SubShapeID mSubShapeID2;
		public RVec3 mContactPosition;
		public Vec3 mContactNormal;
	}

	public override bool Collide(PhysicsSystem inPhysicsSystem, VehicleConstraint inVehicleConstraint, uint inWheelIndex, RVec3Arg inOrigin, Vec3Arg inDirection, in BodyID inVehicleBodyID, out Body outBody, out SubShapeID outSubShapeID, out RVec3 outContactPosition, out Vec3 outContactNormal, out float outSuspensionLength)
	{
		outBody = default;
		outSubShapeID = default;
		outContactPosition = default;
		outContactNormal = default;
		outSuspensionLength = default;

		DefaultBroadPhaseLayerFilter default_broadphase_layer_filter = inPhysicsSystem.GetDefaultBroadPhaseLayerFilter(mObjectLayer);
		BroadPhaseLayerFilter broadphase_layer_filter = mBroadPhaseLayerFilter != null ? mBroadPhaseLayerFilter : default_broadphase_layer_filter;

		DefaultObjectLayerFilter default_object_layer_filter = inPhysicsSystem.GetDefaultLayerFilter(mObjectLayer);
		ObjectLayerFilter object_layer_filter = mObjectLayerFilter != null ? mObjectLayerFilter : default_object_layer_filter;

		IgnoreSingleBodyFilter default_body_filter = new IgnoreSingleBodyFilter(inVehicleBodyID);
		BodyFilter body_filter = mBodyFilter != null ? mBodyFilter : default_body_filter;

		WheelSettings wheel_settings = inVehicleConstraint.GetWheel(inWheelIndex).GetSettings();
		float wheel_radius = wheel_settings.mRadius;
		float ray_length = wheel_settings.mSuspensionMaxLength + wheel_radius;
		RRayCast ray = new RRayCast(inOrigin, ray_length * inDirection);

		RayCastSettings settings = new RayCastSettings();

		Collide_MyCollector collector = new Collide_MyCollector(inPhysicsSystem, ray, mUp, mCosMaxSlopeAngle);
		inPhysicsSystem.GetNarrowPhaseQueryNoLock().CastRay(ray, settings, collector, broadphase_layer_filter, object_layer_filter, body_filter);
		if (collector.mBody == null)
			return false;

		outBody = collector.mBody;
		outSubShapeID = collector.mSubShapeID2;
		outContactPosition = collector.mContactPosition;
		outContactNormal = collector.mContactNormal;
		outSuspensionLength = (0.0f < (ray_length * collector.GetEarlyOutFraction() - wheel_radius) ? (ray_length * collector.GetEarlyOutFraction() - wheel_radius) : 0.0f);

		return true;
	}

	public override void PredictContactProperties(PhysicsSystem inPhysicsSystem, VehicleConstraint inVehicleConstraint, uint inWheelIndex, RVec3Arg inOrigin, Vec3Arg inDirection, in BodyID inVehicleBodyID, ref Body ioBody, ref SubShapeID ioSubShapeID, ref RVec3 ioContactPosition, ref Vec3 ioContactNormal, ref float ioSuspensionLength)
	{
		// Recalculate the contact points assuming the contact point is on an infinite plane
		WheelSettings wheel_settings = inVehicleConstraint.GetWheel(inWheelIndex).GetSettings();
		float d_dot_n = inDirection.Dot(ioContactNormal);
		if (d_dot_n < -1.0e-6f)
		{
			// Reproject the contact position using the suspension ray and the plane formed by the contact position and normal
			ioContactPosition = inOrigin + ((Vec3)(ioContactPosition - inOrigin)).Dot(ioContactNormal) / d_dot_n * inDirection;

			// The suspension length is simply the distance between the contact position and the suspension origin excluding the wheel radius
			ioSuspensionLength = Clamp(((Vec3)(ioContactPosition - inOrigin)).Dot(inDirection) - wheel_settings.mRadius, 0.0f, wheel_settings.mSuspensionMaxLength);
		}
		else
		{
			// If the normal is pointing away we assume there's no collision anymore
			ioSuspensionLength = wheel_settings.mSuspensionMaxLength;
		}
	}

	private Vec3 mUp;
	private float mCosMaxSlopeAngle;
}

/// <summary>
/// Collision tester that tests collision using a sphere cast
/// </summary>
public class VehicleCollisionTesterCastSphere : VehicleCollisionTester
{
	/// <summary>
	/// Constructor
	/// @param inObjectLayer The object layer the wheel belongs to. This is used to determine which objects the wheel can collide with. Works as BodyCreationSettings::mObjectLayer.
	/// @param inUp World space up vector, used to avoid colliding with vertical walls.
	/// @param inRadius Radius of sphere
	/// @param inMaxSlopeAngle Max angle (rad) that is considered for colliding wheels. This is to avoid colliding with vertical walls.
	/// </summary>
	// PORT-TODO(other): C# default values must be constants; the source defaults Vec3::sAxisY() and DegreesToRadians(80.0f) are calls
	public VehicleCollisionTesterCastSphere(ObjectLayer inObjectLayer, float inRadius, Vec3Arg inUp = Vec3.sAxisY(), float inMaxSlopeAngle = DegreesToRadians(80.0f)) : base(inObjectLayer) { mRadius = inRadius; mUp = inUp; mCosMaxSlopeAngle = Cos(inMaxSlopeAngle); }

	// See: VehicleCollisionTester
	private class Collide_MyCollector : CastShapeCollector
	{
		public Collide_MyCollector(PhysicsSystem inPhysicsSystem, in RShapeCast inShapeCast, Vec3Arg inUpDirection, float inCosMaxSlopeAngle)
		{
			mPhysicsSystem = inPhysicsSystem;
			// PORT-TODO(other): const RShapeCast & member; C# cannot hold a reference to a struct, so this holds a copy that is only read
			mShapeCast = inShapeCast;
			mUpDirection = inUpDirection;
			mCosMaxSlopeAngle = inCosMaxSlopeAngle;
		}

		public override void AddHit(in ShapeCastResult inResult)
		{
			// Test if this collision is closer/deeper than the previous one
			float early_out = inResult.GetEarlyOutFraction();
			if (early_out < GetEarlyOutFraction())
			{
				// Lock the body
				using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterfaceNoLock(), inResult.mBodyID2);
				JPH.Assert(@lock.Succeeded()); // When this runs all bodies are locked so this should not fail
				Body body = @lock.GetBody();

				if (body.IsSensor())
					return;

				// Test that we're not hitting a vertical wall
				Vec3 normal = -inResult.mPenetrationAxis.Normalized();
				if (normal.Dot(mUpDirection) > mCosMaxSlopeAngle)
				{
					// Update early out fraction to this hit
					UpdateEarlyOutFraction(early_out);

					// Get the contact properties
					mBody = body;
					mSubShapeID2 = inResult.mSubShapeID2;
					mContactPosition = mShapeCast.mCenterOfMassStart.GetTranslation() + inResult.mContactPointOn2;
					mContactNormal = normal;
					mFraction = inResult.mFraction;
				}
			}
		}

		// Configuration
		public PhysicsSystem mPhysicsSystem;
		public RShapeCast mShapeCast;
		public Vec3 mUpDirection;
		public float mCosMaxSlopeAngle;

		// Resulting closest collision
		public Body? mBody = null;
		public SubShapeID mSubShapeID2;
		public RVec3 mContactPosition;
		public Vec3 mContactNormal;
		public float mFraction;
	}

	public override bool Collide(PhysicsSystem inPhysicsSystem, VehicleConstraint inVehicleConstraint, uint inWheelIndex, RVec3Arg inOrigin, Vec3Arg inDirection, in BodyID inVehicleBodyID, out Body outBody, out SubShapeID outSubShapeID, out RVec3 outContactPosition, out Vec3 outContactNormal, out float outSuspensionLength)
	{
		outBody = default;
		outSubShapeID = default;
		outContactPosition = default;
		outContactNormal = default;
		outSuspensionLength = default;

		DefaultBroadPhaseLayerFilter default_broadphase_layer_filter = inPhysicsSystem.GetDefaultBroadPhaseLayerFilter(mObjectLayer);
		BroadPhaseLayerFilter broadphase_layer_filter = mBroadPhaseLayerFilter != null ? mBroadPhaseLayerFilter : default_broadphase_layer_filter;

		DefaultObjectLayerFilter default_object_layer_filter = inPhysicsSystem.GetDefaultLayerFilter(mObjectLayer);
		ObjectLayerFilter object_layer_filter = mObjectLayerFilter != null ? mObjectLayerFilter : default_object_layer_filter;

		IgnoreSingleBodyFilter default_body_filter = new IgnoreSingleBodyFilter(inVehicleBodyID);
		BodyFilter body_filter = mBodyFilter != null ? mBodyFilter : default_body_filter;

		SphereShape sphere = new SphereShape(mRadius);

		WheelSettings wheel_settings = inVehicleConstraint.GetWheel(inWheelIndex).GetSettings();
		float wheel_radius = wheel_settings.mRadius;
		float shape_cast_length = wheel_settings.mSuspensionMaxLength + wheel_radius - mRadius;
		RShapeCast shape_cast = new RShapeCast(sphere, Vec3.sOne(), RMat44.sTranslation(inOrigin), inDirection * shape_cast_length);

		ShapeCastSettings settings = new ShapeCastSettings();
		settings.mUseShrunkenShapeAndConvexRadius = true;
		settings.mReturnDeepestPoint = true;

		Collide_MyCollector collector = new Collide_MyCollector(inPhysicsSystem, shape_cast, mUp, mCosMaxSlopeAngle);
		inPhysicsSystem.GetNarrowPhaseQueryNoLock().CastShape(shape_cast, settings, shape_cast.mCenterOfMassStart.GetTranslation(), collector, broadphase_layer_filter, object_layer_filter, body_filter);
		if (collector.mBody == null)
			return false;

		outBody = collector.mBody;
		outSubShapeID = collector.mSubShapeID2;
		outContactPosition = collector.mContactPosition;
		outContactNormal = collector.mContactNormal;
		outSuspensionLength = (0.0f < (shape_cast_length * collector.mFraction + mRadius - wheel_radius) ? (shape_cast_length * collector.mFraction + mRadius - wheel_radius) : 0.0f);

		return true;
	}

	public override void PredictContactProperties(PhysicsSystem inPhysicsSystem, VehicleConstraint inVehicleConstraint, uint inWheelIndex, RVec3Arg inOrigin, Vec3Arg inDirection, in BodyID inVehicleBodyID, ref Body ioBody, ref SubShapeID ioSubShapeID, ref RVec3 ioContactPosition, ref Vec3 ioContactNormal, ref float ioSuspensionLength)
	{
		// Recalculate the contact points assuming the contact point is on an infinite plane
		WheelSettings wheel_settings = inVehicleConstraint.GetWheel(inWheelIndex).GetSettings();
		float d_dot_n = inDirection.Dot(ioContactNormal);
		if (d_dot_n < -1.0e-6f)
		{
			// Reproject the contact position using the suspension cast sphere and the plane formed by the contact position and normal
			// This solves x = inOrigin + fraction * inDirection and (x - ioContactPosition) . ioContactNormal = mRadius for fraction
			float oc_dot_n = ((Vec3)(ioContactPosition - inOrigin)).Dot(ioContactNormal);
			float fraction = (mRadius + oc_dot_n) / d_dot_n;
			ioContactPosition = inOrigin + fraction * inDirection - mRadius * ioContactNormal;

			// Calculate the new suspension length in the same way as the cast sphere normally does
			ioSuspensionLength = Clamp(fraction + mRadius - wheel_settings.mRadius, 0.0f, wheel_settings.mSuspensionMaxLength);
		}
		else
		{
			// If the normal is pointing away we assume there's no collision anymore
			ioSuspensionLength = wheel_settings.mSuspensionMaxLength;
		}
	}

	private float mRadius;
	private Vec3 mUp;
	private float mCosMaxSlopeAngle;
}

/// <summary>
/// Collision tester that tests collision using a cylinder shape
/// </summary>
public class VehicleCollisionTesterCastCylinder : VehicleCollisionTester
{
	/// <summary>
	/// Constructor
	/// @param inObjectLayer The object layer the wheel belongs to. This is used to determine which objects the wheel can collide with. Works as BodyCreationSettings::mObjectLayer.
	/// @param inConvexRadiusFraction Fraction of half the wheel width (or wheel radius if it is smaller) that is used as the convex radius
	/// </summary>
	public VehicleCollisionTesterCastCylinder(ObjectLayer inObjectLayer, float inConvexRadiusFraction = 0.1f) : base(inObjectLayer) { mConvexRadiusFraction = inConvexRadiusFraction; JPH.Assert(mConvexRadiusFraction >= 0.0f && mConvexRadiusFraction <= 1.0f); }

	// See: VehicleCollisionTester
	private class Collide_MyCollector : CastShapeCollector
	{
		public Collide_MyCollector(PhysicsSystem inPhysicsSystem, in RShapeCast inShapeCast)
		{
			mPhysicsSystem = inPhysicsSystem;
			// PORT-TODO(other): const RShapeCast & member; C# cannot hold a reference to a struct, so this holds a copy that is only read
			mShapeCast = inShapeCast;
		}

		public override void AddHit(in ShapeCastResult inResult)
		{
			// Test if this collision is closer/deeper than the previous one
			float early_out = inResult.GetEarlyOutFraction();
			if (early_out < GetEarlyOutFraction())
			{
				// Lock the body
				using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterfaceNoLock(), inResult.mBodyID2);
				JPH.Assert(@lock.Succeeded()); // When this runs all bodies are locked so this should not fail
				Body body = @lock.GetBody();

				if (body.IsSensor())
					return;

				// Update early out fraction to this hit
				UpdateEarlyOutFraction(early_out);

				// Get the contact properties
				mBody = body;
				mSubShapeID2 = inResult.mSubShapeID2;
				mContactPosition = mShapeCast.mCenterOfMassStart.GetTranslation() + inResult.mContactPointOn2;
				mContactNormal = -inResult.mPenetrationAxis.Normalized();
				mFraction = inResult.mFraction;
			}
		}

		// Configuration
		public PhysicsSystem mPhysicsSystem;
		public RShapeCast mShapeCast;

		// Resulting closest collision
		public Body? mBody = null;
		public SubShapeID mSubShapeID2;
		public RVec3 mContactPosition;
		public Vec3 mContactNormal;
		public float mFraction;
	}

	public override bool Collide(PhysicsSystem inPhysicsSystem, VehicleConstraint inVehicleConstraint, uint inWheelIndex, RVec3Arg inOrigin, Vec3Arg inDirection, in BodyID inVehicleBodyID, out Body outBody, out SubShapeID outSubShapeID, out RVec3 outContactPosition, out Vec3 outContactNormal, out float outSuspensionLength)
	{
		outBody = default;
		outSubShapeID = default;
		outContactPosition = default;
		outContactNormal = default;
		outSuspensionLength = default;

		DefaultBroadPhaseLayerFilter default_broadphase_layer_filter = inPhysicsSystem.GetDefaultBroadPhaseLayerFilter(mObjectLayer);
		BroadPhaseLayerFilter broadphase_layer_filter = mBroadPhaseLayerFilter != null ? mBroadPhaseLayerFilter : default_broadphase_layer_filter;

		DefaultObjectLayerFilter default_object_layer_filter = inPhysicsSystem.GetDefaultLayerFilter(mObjectLayer);
		ObjectLayerFilter object_layer_filter = mObjectLayerFilter != null ? mObjectLayerFilter : default_object_layer_filter;

		IgnoreSingleBodyFilter default_body_filter = new IgnoreSingleBodyFilter(inVehicleBodyID);
		BodyFilter body_filter = mBodyFilter != null ? mBodyFilter : default_body_filter;

		WheelSettings wheel_settings = inVehicleConstraint.GetWheel(inWheelIndex).GetSettings();
		float max_suspension_length = wheel_settings.mSuspensionMaxLength;

		// Get the wheel transform given that the cylinder rotates around the Y axis
		RMat44 shape_cast_start = inVehicleConstraint.GetWheelWorldTransform(inWheelIndex, Vec3.sAxisY(), Vec3.sAxisX());
		shape_cast_start.SetTranslation(inOrigin);

		// Construct a cylinder with the dimensions of the wheel
		float wheel_half_width = 0.5f * wheel_settings.mWidth;
		CylinderShape cylinder = new CylinderShape(wheel_half_width, wheel_settings.mRadius, (wheel_settings.mRadius < wheel_half_width ? wheel_settings.mRadius : wheel_half_width) * mConvexRadiusFraction);

		RShapeCast shape_cast = new RShapeCast(cylinder, Vec3.sOne(), shape_cast_start, inDirection * max_suspension_length);

		ShapeCastSettings settings = new ShapeCastSettings();
		settings.mUseShrunkenShapeAndConvexRadius = true;
		settings.mReturnDeepestPoint = true;

		Collide_MyCollector collector = new Collide_MyCollector(inPhysicsSystem, shape_cast);
		inPhysicsSystem.GetNarrowPhaseQueryNoLock().CastShape(shape_cast, settings, shape_cast.mCenterOfMassStart.GetTranslation(), collector, broadphase_layer_filter, object_layer_filter, body_filter);
		if (collector.mBody == null)
			return false;

		outBody = collector.mBody;
		outSubShapeID = collector.mSubShapeID2;
		outContactPosition = collector.mContactPosition;
		outContactNormal = collector.mContactNormal;
		outSuspensionLength = max_suspension_length * collector.mFraction;

		return true;
	}

	public override void PredictContactProperties(PhysicsSystem inPhysicsSystem, VehicleConstraint inVehicleConstraint, uint inWheelIndex, RVec3Arg inOrigin, Vec3Arg inDirection, in BodyID inVehicleBodyID, ref Body ioBody, ref SubShapeID ioSubShapeID, ref RVec3 ioContactPosition, ref Vec3 ioContactNormal, ref float ioSuspensionLength)
	{
		// Recalculate the contact points assuming the contact point is on an infinite plane
		WheelSettings wheel_settings = inVehicleConstraint.GetWheel(inWheelIndex).GetSettings();
		float d_dot_n = inDirection.Dot(ioContactNormal);
		if (d_dot_n < -1.0e-6f)
		{
			// Wheel size
			float half_width = 0.5f * wheel_settings.mWidth;
			float radius = wheel_settings.mRadius;

			// Get the inverse local space contact normal for a cylinder pointing along Y
			RMat44 wheel_transform = inVehicleConstraint.GetWheelWorldTransform(inWheelIndex, Vec3.sAxisY(), Vec3.sAxisX());
			Vec3 inverse_local_normal = -wheel_transform.Multiply3x3Transposed(ioContactNormal);

			// Get the support point of this normal in local space of the cylinder
			// See CylinderShape::Cylinder::GetSupport
			float x = inverse_local_normal.GetX(), y = inverse_local_normal.GetY(), z = inverse_local_normal.GetZ();
			float o = Sqrt(Square(x) + Square(z));
			Vec3 support_point;
			if (o > 0.0f)
				support_point = new Vec3((radius * x) / o, Sign(y) * half_width, (radius * z) / o);
			else
				support_point = new Vec3(0, Sign(y) * half_width, 0);

			// Rotate back to world space
			support_point = wheel_transform.Multiply3x3(support_point);

			// Now we can use inOrigin + support_point as the start of a ray of our suspension to the contact plane
			// as know that it is the first point on the wheel that will hit the plane
			RVec3 origin = inOrigin + support_point;

			// Calculate contact position and suspension length, the is the same as VehicleCollisionTesterRay
			// but we don't need to take the radius into account anymore
			Vec3 oc = ioContactPosition - origin;
			ioContactPosition = origin + oc.Dot(ioContactNormal) / d_dot_n * inDirection;
			ioSuspensionLength = Clamp(oc.Dot(inDirection), 0.0f, wheel_settings.mSuspensionMaxLength);
		}
		else
		{
			// If the normal is pointing away we assume there's no collision anymore
			ioSuspensionLength = wheel_settings.mSuspensionMaxLength;
		}
	}

	private float mConvexRadiusFraction;
}
