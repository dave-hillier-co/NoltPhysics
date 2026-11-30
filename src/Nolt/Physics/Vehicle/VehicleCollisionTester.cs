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
	public VehicleCollisionTester(ObjectLayer objectLayer) { mObjectLayer = objectLayer; }

	/// <summary>
	/// The object layer the wheel belongs to. This is used to determine which objects the wheel can collide with. Works as BodyCreationSettings::mObjectLayer.
	/// Used only when the ObjectLayerFilter is not overridden.
	/// </summary>
	public ObjectLayer GetObjectLayer() => mObjectLayer;
	public void SetObjectLayer(ObjectLayer objectLayer) => mObjectLayer = objectLayer;

	/// <summary>
	/// Access to the broad phase layer filter, when set this overrides the object layer supplied in the constructor
	/// </summary>
	public void SetBroadPhaseLayerFilter(BroadPhaseLayerFilter filter) => mBroadPhaseLayerFilter = filter;
	public BroadPhaseLayerFilter? GetBroadPhaseLayerFilter() => mBroadPhaseLayerFilter;

	/// <summary>
	/// Access to the object layer filter, when set this overrides the object layer supplied in the constructor
	/// </summary>
	public void SetObjectLayerFilter(ObjectLayerFilter filter) => mObjectLayerFilter = filter;
	public ObjectLayerFilter? GetObjectLayerFilter() => mObjectLayerFilter;

	/// <summary>
	/// Access to the body filter, when set this overrides the default filter that filters out the vehicle body
	/// </summary>
	public void SetBodyFilter(BodyFilter filter) => mBodyFilter = filter;
	public BodyFilter? GetBodyFilter() => mBodyFilter;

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
	public abstract bool Collide(PhysicsSystem physicsSystem, VehicleConstraint vehicleConstraint, uint wheelIndex, RVec3Arg origin, Vec3Arg direction, in BodyID vehicleBodyID, out Body body, out SubShapeID subShapeID, out RVec3 contactPosition, out Vec3 contactNormal, out float suspensionLength);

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
	public abstract void PredictContactProperties(PhysicsSystem physicsSystem, VehicleConstraint vehicleConstraint, uint wheelIndex, RVec3Arg origin, Vec3Arg direction, in BodyID vehicleBodyID, ref Body body, ref SubShapeID subShapeID, ref RVec3 contactPosition, ref Vec3 contactNormal, ref float suspensionLength);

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
	public VehicleCollisionTesterRay(ObjectLayer objectLayer) : this(objectLayer, Vec3.sAxisY(), DegreesToRadians(80.0f)) { }
	public VehicleCollisionTesterRay(ObjectLayer objectLayer, Vec3Arg up) : this(objectLayer, up, DegreesToRadians(80.0f)) { }
	public VehicleCollisionTesterRay(ObjectLayer objectLayer, Vec3Arg up, float maxSlopeAngle) : base(objectLayer) { _up = up; _cosMaxSlopeAngle = Cos(maxSlopeAngle); }

	// See: VehicleCollisionTester
	private class Collide_MyCollector : CastRayCollector
	{
		public Collide_MyCollector(PhysicsSystem physicsSystem, in RRayCast ray, Vec3Arg upDirection, float cosMaxSlopeAngle)
		{
			mPhysicsSystem = physicsSystem;
			mRay = ray;
			mUpDirection = upDirection;
			mCosMaxSlopeAngle = cosMaxSlopeAngle;
		}

		public override void AddHit(in RayCastResult result)
		{
			// Test if this collision is closer than the previous one
			if (result.mFraction < GetEarlyOutFraction())
			{
				// Lock the body
				using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterfaceNoLock(), result.mBodyID);
				JPH.Assert(@lock.Succeeded()); // When this runs all bodies are locked so this should not fail
				Body body = @lock.GetBody();

				if (body.IsSensor())
					return;

				// Test that we're not hitting a vertical wall
				RVec3 contactPos = mRay.GetPointOnRay(result.mFraction);
				Vec3 normal = body.GetWorldSpaceSurfaceNormal(result.mSubShapeID2, contactPos);
				if (normal.Dot(mUpDirection) > mCosMaxSlopeAngle)
				{
					// Update early out fraction to this hit
					UpdateEarlyOutFraction(result.mFraction);

					// Get the contact properties
					mBody = body;
					mSubShapeID2 = result.mSubShapeID2;
					mContactPosition = contactPos;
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

	public override bool Collide(PhysicsSystem physicsSystem, VehicleConstraint vehicleConstraint, uint wheelIndex, RVec3Arg origin, Vec3Arg direction, in BodyID vehicleBodyID, out Body body, out SubShapeID subShapeID, out RVec3 contactPosition, out Vec3 contactNormal, out float suspensionLength)
	{
		body = default;
		subShapeID = default;
		contactPosition = default;
		contactNormal = default;
		suspensionLength = default;

		DefaultBroadPhaseLayerFilter defaultBroadphaseLayerFilter = physicsSystem.GetDefaultBroadPhaseLayerFilter(mObjectLayer);
		BroadPhaseLayerFilter broadphaseLayerFilter = mBroadPhaseLayerFilter ?? defaultBroadphaseLayerFilter;

		DefaultObjectLayerFilter defaultObjectLayerFilter = physicsSystem.GetDefaultLayerFilter(mObjectLayer);
		ObjectLayerFilter objectLayerFilter = mObjectLayerFilter ?? defaultObjectLayerFilter;

		IgnoreSingleBodyFilter defaultBodyFilter = new(vehicleBodyID);
		BodyFilter bodyFilter = mBodyFilter ?? defaultBodyFilter;

		WheelSettings wheelSettings = vehicleConstraint.GetWheel(wheelIndex).GetSettings();
		float wheelRadius = wheelSettings.mRadius;
		float rayLength = wheelSettings.mSuspensionMaxLength + wheelRadius;
		RRayCast ray = new(origin, rayLength * direction);

		RayCastSettings settings = new();

		Collide_MyCollector collector = new(physicsSystem, ray, _up, _cosMaxSlopeAngle);
		physicsSystem.GetNarrowPhaseQueryNoLock().CastRay(ray, settings, collector, broadphaseLayerFilter, objectLayerFilter, bodyFilter);
		if (collector.mBody == null)
			return false;

		body = collector.mBody;
		subShapeID = collector.mSubShapeID2;
		contactPosition = collector.mContactPosition;
		contactNormal = collector.mContactNormal;
		suspensionLength = (0.0f < (rayLength * collector.GetEarlyOutFraction() - wheelRadius) ? (rayLength * collector.GetEarlyOutFraction() - wheelRadius) : 0.0f);

		return true;
	}

	public override void PredictContactProperties(PhysicsSystem physicsSystem, VehicleConstraint vehicleConstraint, uint wheelIndex, RVec3Arg origin, Vec3Arg direction, in BodyID vehicleBodyID, ref Body body, ref SubShapeID subShapeID, ref RVec3 contactPosition, ref Vec3 contactNormal, ref float suspensionLength)
	{
		// Recalculate the contact points assuming the contact point is on an infinite plane
		WheelSettings wheelSettings = vehicleConstraint.GetWheel(wheelIndex).GetSettings();
		float dDotN = direction.Dot(contactNormal);
		if (dDotN < -1.0e-6f)
		{
			// Reproject the contact position using the suspension ray and the plane formed by the contact position and normal
			contactPosition = origin + ((Vec3)(contactPosition - origin)).Dot(contactNormal) / dDotN * direction;

			// The suspension length is simply the distance between the contact position and the suspension origin excluding the wheel radius
			suspensionLength = Clamp(((Vec3)(contactPosition - origin)).Dot(direction) - wheelSettings.mRadius, 0.0f, wheelSettings.mSuspensionMaxLength);
		}
		else
		{
			// If the normal is pointing away we assume there's no collision anymore
			suspensionLength = wheelSettings.mSuspensionMaxLength;
		}
	}

	private Vec3 _up;
	private readonly float _cosMaxSlopeAngle;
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
	public VehicleCollisionTesterCastSphere(ObjectLayer objectLayer, float radius) : this(objectLayer, radius, Vec3.sAxisY(), DegreesToRadians(80.0f)) { }
	public VehicleCollisionTesterCastSphere(ObjectLayer objectLayer, float radius, Vec3Arg up) : this(objectLayer, radius, up, DegreesToRadians(80.0f)) { }
	public VehicleCollisionTesterCastSphere(ObjectLayer objectLayer, float radius, Vec3Arg up, float maxSlopeAngle) : base(objectLayer) { _radius = radius; _up = up; _cosMaxSlopeAngle = Cos(maxSlopeAngle); }

	// See: VehicleCollisionTester
	private class Collide_MyCollector : CastShapeCollector
	{
		public Collide_MyCollector(PhysicsSystem physicsSystem, in RShapeCast shapeCast, Vec3Arg upDirection, float cosMaxSlopeAngle)
		{
			mPhysicsSystem = physicsSystem;
			mShapeCast = shapeCast;
			mUpDirection = upDirection;
			mCosMaxSlopeAngle = cosMaxSlopeAngle;
		}

		public override void AddHit(in ShapeCastResult result)
		{
			// Test if this collision is closer/deeper than the previous one
			float earlyOut = result.GetEarlyOutFraction();
			if (earlyOut < GetEarlyOutFraction())
			{
				// Lock the body
				using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterfaceNoLock(), result.mBodyID2);
				JPH.Assert(@lock.Succeeded()); // When this runs all bodies are locked so this should not fail
				Body body = @lock.GetBody();

				if (body.IsSensor())
					return;

				// Test that we're not hitting a vertical wall
				Vec3 normal = -result.mPenetrationAxis.Normalized();
				if (normal.Dot(mUpDirection) > mCosMaxSlopeAngle)
				{
					// Update early out fraction to this hit
					UpdateEarlyOutFraction(earlyOut);

					// Get the contact properties
					mBody = body;
					mSubShapeID2 = result.mSubShapeID2;
					mContactPosition = mShapeCast.mCenterOfMassStart.GetTranslation() + result.mContactPointOn2;
					mContactNormal = normal;
					mFraction = result.mFraction;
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

	public override bool Collide(PhysicsSystem physicsSystem, VehicleConstraint vehicleConstraint, uint wheelIndex, RVec3Arg origin, Vec3Arg direction, in BodyID vehicleBodyID, out Body body, out SubShapeID subShapeID, out RVec3 contactPosition, out Vec3 contactNormal, out float suspensionLength)
	{
		body = default;
		subShapeID = default;
		contactPosition = default;
		contactNormal = default;
		suspensionLength = default;

		DefaultBroadPhaseLayerFilter defaultBroadphaseLayerFilter = physicsSystem.GetDefaultBroadPhaseLayerFilter(mObjectLayer);
		BroadPhaseLayerFilter broadphaseLayerFilter = mBroadPhaseLayerFilter ?? defaultBroadphaseLayerFilter;

		DefaultObjectLayerFilter defaultObjectLayerFilter = physicsSystem.GetDefaultLayerFilter(mObjectLayer);
		ObjectLayerFilter objectLayerFilter = mObjectLayerFilter ?? defaultObjectLayerFilter;

		IgnoreSingleBodyFilter defaultBodyFilter = new(vehicleBodyID);
		BodyFilter bodyFilter = mBodyFilter ?? defaultBodyFilter;

		SphereShape sphere = new(_radius);

		WheelSettings wheelSettings = vehicleConstraint.GetWheel(wheelIndex).GetSettings();
		float wheelRadius = wheelSettings.mRadius;
		float shapeCastLength = wheelSettings.mSuspensionMaxLength + wheelRadius - _radius;
		RShapeCast shapeCast = new(sphere, Vec3.sOne(), RMat44.sTranslation(origin), direction * shapeCastLength);

		ShapeCastSettings settings = new();
		settings.mUseShrunkenShapeAndConvexRadius = true;
		settings.mReturnDeepestPoint = true;

		Collide_MyCollector collector = new(physicsSystem, shapeCast, _up, _cosMaxSlopeAngle);
		physicsSystem.GetNarrowPhaseQueryNoLock().CastShape(shapeCast, settings, shapeCast.mCenterOfMassStart.GetTranslation(), collector, broadphaseLayerFilter, objectLayerFilter, bodyFilter);
		if (collector.mBody == null)
			return false;

		body = collector.mBody;
		subShapeID = collector.mSubShapeID2;
		contactPosition = collector.mContactPosition;
		contactNormal = collector.mContactNormal;
		suspensionLength = (0.0f < (shapeCastLength * collector.mFraction + _radius - wheelRadius) ? (shapeCastLength * collector.mFraction + _radius - wheelRadius) : 0.0f);

		return true;
	}

	public override void PredictContactProperties(PhysicsSystem physicsSystem, VehicleConstraint vehicleConstraint, uint wheelIndex, RVec3Arg origin, Vec3Arg direction, in BodyID vehicleBodyID, ref Body body, ref SubShapeID subShapeID, ref RVec3 contactPosition, ref Vec3 contactNormal, ref float suspensionLength)
	{
		// Recalculate the contact points assuming the contact point is on an infinite plane
		WheelSettings wheelSettings = vehicleConstraint.GetWheel(wheelIndex).GetSettings();
		float dDotN = direction.Dot(contactNormal);
		if (dDotN < -1.0e-6f)
		{
			// Reproject the contact position using the suspension cast sphere and the plane formed by the contact position and normal
			// This solves x = inOrigin + fraction * inDirection and (x - ioContactPosition) . ioContactNormal = mRadius for fraction
			float ocDotN = ((Vec3)(contactPosition - origin)).Dot(contactNormal);
			float fraction = (_radius + ocDotN) / dDotN;
			contactPosition = origin + fraction * direction - _radius * contactNormal;

			// Calculate the new suspension length in the same way as the cast sphere normally does
			suspensionLength = Clamp(fraction + _radius - wheelSettings.mRadius, 0.0f, wheelSettings.mSuspensionMaxLength);
		}
		else
		{
			// If the normal is pointing away we assume there's no collision anymore
			suspensionLength = wheelSettings.mSuspensionMaxLength;
		}
	}

	private readonly float _radius;
	private Vec3 _up;
	private readonly float _cosMaxSlopeAngle;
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
	public VehicleCollisionTesterCastCylinder(ObjectLayer objectLayer, float convexRadiusFraction = 0.1f) : base(objectLayer) { _convexRadiusFraction = convexRadiusFraction; JPH.Assert(_convexRadiusFraction >= 0.0f && _convexRadiusFraction <= 1.0f); }

	// See: VehicleCollisionTester
	private class Collide_MyCollector : CastShapeCollector
	{
		public Collide_MyCollector(PhysicsSystem physicsSystem, in RShapeCast shapeCast)
		{
			mPhysicsSystem = physicsSystem;
			mShapeCast = shapeCast;
		}

		public override void AddHit(in ShapeCastResult result)
		{
			// Test if this collision is closer/deeper than the previous one
			float earlyOut = result.GetEarlyOutFraction();
			if (earlyOut < GetEarlyOutFraction())
			{
				// Lock the body
				using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterfaceNoLock(), result.mBodyID2);
				JPH.Assert(@lock.Succeeded()); // When this runs all bodies are locked so this should not fail
				Body body = @lock.GetBody();

				if (body.IsSensor())
					return;

				// Update early out fraction to this hit
				UpdateEarlyOutFraction(earlyOut);

				// Get the contact properties
				mBody = body;
				mSubShapeID2 = result.mSubShapeID2;
				mContactPosition = mShapeCast.mCenterOfMassStart.GetTranslation() + result.mContactPointOn2;
				mContactNormal = -result.mPenetrationAxis.Normalized();
				mFraction = result.mFraction;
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

	public override bool Collide(PhysicsSystem physicsSystem, VehicleConstraint vehicleConstraint, uint wheelIndex, RVec3Arg origin, Vec3Arg direction, in BodyID vehicleBodyID, out Body body, out SubShapeID subShapeID, out RVec3 contactPosition, out Vec3 contactNormal, out float suspensionLength)
	{
		body = default;
		subShapeID = default;
		contactPosition = default;
		contactNormal = default;
		suspensionLength = default;

		DefaultBroadPhaseLayerFilter defaultBroadphaseLayerFilter = physicsSystem.GetDefaultBroadPhaseLayerFilter(mObjectLayer);
		BroadPhaseLayerFilter broadphaseLayerFilter = mBroadPhaseLayerFilter ?? defaultBroadphaseLayerFilter;

		DefaultObjectLayerFilter defaultObjectLayerFilter = physicsSystem.GetDefaultLayerFilter(mObjectLayer);
		ObjectLayerFilter objectLayerFilter = mObjectLayerFilter ?? defaultObjectLayerFilter;

		IgnoreSingleBodyFilter defaultBodyFilter = new(vehicleBodyID);
		BodyFilter bodyFilter = mBodyFilter ?? defaultBodyFilter;

		WheelSettings wheelSettings = vehicleConstraint.GetWheel(wheelIndex).GetSettings();
		float maxSuspensionLength = wheelSettings.mSuspensionMaxLength;

		// Get the wheel transform given that the cylinder rotates around the Y axis
		RMat44 shapeCastStart = vehicleConstraint.GetWheelWorldTransform(wheelIndex, Vec3.sAxisY(), Vec3.sAxisX());
		shapeCastStart.SetTranslation(origin);

		// Construct a cylinder with the dimensions of the wheel
		float wheelHalfWidth = 0.5f * wheelSettings.mWidth;
		CylinderShape cylinder = new(wheelHalfWidth, wheelSettings.mRadius, (wheelSettings.mRadius < wheelHalfWidth ? wheelSettings.mRadius : wheelHalfWidth) * _convexRadiusFraction);

		RShapeCast shapeCast = new(cylinder, Vec3.sOne(), shapeCastStart, direction * maxSuspensionLength);

		ShapeCastSettings settings = new();
		settings.mUseShrunkenShapeAndConvexRadius = true;
		settings.mReturnDeepestPoint = true;

		Collide_MyCollector collector = new(physicsSystem, shapeCast);
		physicsSystem.GetNarrowPhaseQueryNoLock().CastShape(shapeCast, settings, shapeCast.mCenterOfMassStart.GetTranslation(), collector, broadphaseLayerFilter, objectLayerFilter, bodyFilter);
		if (collector.mBody == null)
			return false;

		body = collector.mBody;
		subShapeID = collector.mSubShapeID2;
		contactPosition = collector.mContactPosition;
		contactNormal = collector.mContactNormal;
		suspensionLength = maxSuspensionLength * collector.mFraction;

		return true;
	}

	public override void PredictContactProperties(PhysicsSystem physicsSystem, VehicleConstraint vehicleConstraint, uint wheelIndex, RVec3Arg inOrigin, Vec3Arg direction, in BodyID vehicleBodyID, ref Body body, ref SubShapeID subShapeID, ref RVec3 contactPosition, ref Vec3 contactNormal, ref float suspensionLength)
	{
		// Recalculate the contact points assuming the contact point is on an infinite plane
		WheelSettings wheelSettings = vehicleConstraint.GetWheel(wheelIndex).GetSettings();
		float dDotN = direction.Dot(contactNormal);
		if (dDotN < -1.0e-6f)
		{
			// Wheel size
			float halfWidth = 0.5f * wheelSettings.mWidth;
			float radius = wheelSettings.mRadius;

			// Get the inverse local space contact normal for a cylinder pointing along Y
			RMat44 wheelTransform = vehicleConstraint.GetWheelWorldTransform(wheelIndex, Vec3.sAxisY(), Vec3.sAxisX());
			Vec3 inverseLocalNormal = -wheelTransform.Multiply3x3Transposed(contactNormal);

			// Get the support point of this normal in local space of the cylinder
			// See CylinderShape::Cylinder::GetSupport
			float x = inverseLocalNormal.GetX(), y = inverseLocalNormal.GetY(), z = inverseLocalNormal.GetZ();
			float o = Sqrt(Square(x) + Square(z));
			Vec3 supportPoint;
			if (o > 0.0f)
				supportPoint = new Vec3((radius * x) / o, Sign(y) * halfWidth, (radius * z) / o);
			else
				supportPoint = new Vec3(0, Sign(y) * halfWidth, 0);

			// Rotate back to world space
			supportPoint = wheelTransform.Multiply3x3(supportPoint);

			// Now we can use inOrigin + support_point as the start of a ray of our suspension to the contact plane
			// as know that it is the first point on the wheel that will hit the plane
			RVec3 origin = inOrigin + supportPoint;

			// Calculate contact position and suspension length, the is the same as VehicleCollisionTesterRay
			// but we don't need to take the radius into account anymore
			Vec3 oc = contactPosition - origin;
			contactPosition = origin + oc.Dot(contactNormal) / dDotN * direction;
			suspensionLength = Clamp(oc.Dot(direction), 0.0f, wheelSettings.mSuspensionMaxLength);
		}
		else
		{
			// If the normal is pointing away we assume there's no collision anymore
			suspensionLength = wheelSettings.mSuspensionMaxLength;
		}
	}

	private readonly float _convexRadiusFraction;
}
