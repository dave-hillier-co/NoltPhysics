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
	public void SetBroadPhaseLayerFilter(BroadPhaseLayerFilter filter) => BroadPhaseLayerFilter = filter;
	public BroadPhaseLayerFilter? GetBroadPhaseLayerFilter() => BroadPhaseLayerFilter;

	/// <summary>
	/// Access to the object layer filter, when set this overrides the object layer supplied in the constructor
	/// </summary>
	public void SetObjectLayerFilter(ObjectLayerFilter filter) => ObjectLayerFilter = filter;
	public ObjectLayerFilter? GetObjectLayerFilter() => ObjectLayerFilter;

	/// <summary>
	/// Access to the body filter, when set this overrides the default filter that filters out the vehicle body
	/// </summary>
	public void SetBodyFilter(BodyFilter filter) => BodyFilter = filter;
	public BodyFilter? GetBodyFilter() => BodyFilter;

	/// <summary>
	/// Do a collision test with the world
	/// </summary>
	/// <param name="physicsSystem">The physics system that should be tested against</param>
	/// <param name="vehicleConstraint">The vehicle constraint</param>
	/// <param name="wheelIndex">Index of the wheel that we're testing collision for</param>
	/// <param name="origin">Origin for the test, corresponds to the world space position for the suspension attachment point</param>
	/// <param name="direction">Direction for the test (unit vector, world space)</param>
	/// <param name="vehicleBodyID">This body should be filtered out during collision detection to avoid self collisions</param>
	/// <param name="body">Body that the wheel collided with</param>
	/// <param name="subShapeID">Sub shape ID that the wheel collided with</param>
	/// <param name="contactPosition">Contact point between wheel and floor, in world space</param>
	/// <param name="contactNormal">Contact normal between wheel and floor, pointing away from the floor</param>
	/// <param name="suspensionLength">New length of the suspension [0, inSuspensionMaxLength]</param>
	/// <returns>True when collision found, false if not</returns>
	public abstract bool Collide(PhysicsSystem physicsSystem, VehicleConstraint vehicleConstraint, uint wheelIndex, RVec3Arg origin, Vec3 direction, in BodyID vehicleBodyID, out Body body, out SubShapeID subShapeID, out RVec3 contactPosition, out Vec3 contactNormal, out float suspensionLength);

	/// <summary>
	/// Do a cheap contact properties prediction based on the contact properties from the last collision test (provided as input parameters)
	/// </summary>
	/// <param name="physicsSystem">The physics system that should be tested against</param>
	/// <param name="vehicleConstraint">The vehicle constraint</param>
	/// <param name="wheelIndex">Index of the wheel that we're testing collision for</param>
	/// <param name="origin">Origin for the test, corresponds to the world space position for the suspension attachment point</param>
	/// <param name="direction">Direction for the test (unit vector, world space)</param>
	/// <param name="vehicleBodyID">The body ID for the vehicle itself</param>
	/// <param name="body">Body that the wheel previously collided with</param>
	/// <param name="subShapeID">Sub shape ID that the wheel collided with during the last check</param>
	/// <param name="contactPosition">Contact point between wheel and floor during the last check, in world space</param>
	/// <param name="contactNormal">Contact normal between wheel and floor during the last check, pointing away from the floor</param>
	/// <param name="suspensionLength">New length of the suspension [0, inSuspensionMaxLength]</param>
	public abstract void PredictContactProperties(PhysicsSystem physicsSystem, VehicleConstraint vehicleConstraint, uint wheelIndex, RVec3Arg origin, Vec3 direction, in BodyID vehicleBodyID, ref Body body, ref SubShapeID subShapeID, ref RVec3 contactPosition, ref Vec3 contactNormal, ref float suspensionLength);

	protected BroadPhaseLayerFilter? BroadPhaseLayerFilter = null;
	protected ObjectLayerFilter? ObjectLayerFilter = null;
	protected BodyFilter? BodyFilter = null;
	protected ObjectLayer mObjectLayer = ObjectLayerInvalid;
}

/// <summary>
/// Collision tester that tests collision using a raycast
/// </summary>
public class VehicleCollisionTesterRay : VehicleCollisionTester
{
	/// <summary>
	/// Constructor
	/// @param up World space up vector, used to avoid colliding with vertical walls.
	/// @param maxSlopeAngle Max angle (rad) that is considered for colliding wheels. This is to avoid colliding with vertical walls.
	/// </summary>
	/// <param name="objectLayer">The object layer the wheel belongs to. This is used to determine which objects the wheel can collide with. Works as BodyCreationSettings::mObjectLayer.</param>
	public VehicleCollisionTesterRay(ObjectLayer objectLayer) : this(objectLayer, Vec3.AxisY(), DegreesToRadians(80.0f)) { }
	public VehicleCollisionTesterRay(ObjectLayer objectLayer, Vec3 up) : this(objectLayer, up, DegreesToRadians(80.0f)) { }
	public VehicleCollisionTesterRay(ObjectLayer objectLayer, Vec3 up, float maxSlopeAngle) : base(objectLayer) { _up = up; _cosMaxSlopeAngle = Cos(maxSlopeAngle); }

	// See: VehicleCollisionTester
	private class Collide_MyCollector : CastRayCollector
	{
		public Collide_MyCollector(PhysicsSystem physicsSystem, in RRayCast ray, Vec3 upDirection, float cosMaxSlopeAngle)
		{
			PhysicsSystem = physicsSystem;
			Ray = ray;
			UpDirection = upDirection;
			CosMaxSlopeAngle = cosMaxSlopeAngle;
		}

		public override void AddHit(in RayCastResult result)
		{
			// Test if this collision is closer than the previous one
			if (result.Fraction < GetEarlyOutFraction())
			{
				// Lock the body
				using var @lock = new BodyLockRead(PhysicsSystem.GetBodyLockInterfaceNoLock(), result.BodyID);
				JPH.Assert(@lock.Succeeded()); // When this runs all bodies are locked so this should not fail
				Body body = @lock.GetBody();

				if (body.IsSensor())
					return;

				// Test that we're not hitting a vertical wall
				RVec3 contactPos = Ray.GetPointOnRay(result.Fraction);
				Vec3 normal = body.GetWorldSpaceSurfaceNormal(result.SubShapeID2, contactPos);
				if (normal.Dot(UpDirection) > CosMaxSlopeAngle)
				{
					// Update early out fraction to this hit
					UpdateEarlyOutFraction(result.Fraction);

					// Get the contact properties
					Body = body;
					SubShapeID2 = result.SubShapeID2;
					ContactPosition = contactPos;
					ContactNormal = normal;
				}
			}
		}

		// Configuration
		public PhysicsSystem PhysicsSystem;
		public RRayCast Ray;
		public Vec3 UpDirection;
		public float CosMaxSlopeAngle;

		// Resulting closest collision
		public Body? Body = null;
		public SubShapeID SubShapeID2;
		public RVec3 ContactPosition;
		public Vec3 ContactNormal;
	}

	public override bool Collide(PhysicsSystem physicsSystem, VehicleConstraint vehicleConstraint, uint wheelIndex, RVec3Arg origin, Vec3 direction, in BodyID vehicleBodyID, out Body body, out SubShapeID subShapeID, out RVec3 contactPosition, out Vec3 contactNormal, out float suspensionLength)
	{
		body = default;
		subShapeID = default;
		contactPosition = default;
		contactNormal = default;
		suspensionLength = default;

		DefaultBroadPhaseLayerFilter defaultBroadphaseLayerFilter = physicsSystem.GetDefaultBroadPhaseLayerFilter(mObjectLayer);
		BroadPhaseLayerFilter broadphaseLayerFilter = BroadPhaseLayerFilter ?? defaultBroadphaseLayerFilter;

		DefaultObjectLayerFilter defaultObjectLayerFilter = physicsSystem.GetDefaultLayerFilter(mObjectLayer);
		ObjectLayerFilter objectLayerFilter = ObjectLayerFilter ?? defaultObjectLayerFilter;

		IgnoreSingleBodyFilter defaultBodyFilter = new(vehicleBodyID);
		BodyFilter bodyFilter = BodyFilter ?? defaultBodyFilter;

		WheelSettings wheelSettings = vehicleConstraint.GetWheel(wheelIndex).Settings;
		float wheelRadius = wheelSettings.Radius;
		float rayLength = wheelSettings.SuspensionMaxLength + wheelRadius;
		RRayCast ray = new(origin, rayLength * direction);

		RayCastSettings settings = new();

		Collide_MyCollector collector = new(physicsSystem, ray, _up, _cosMaxSlopeAngle);
		physicsSystem.NarrowPhaseQueryNoLock.CastRay(ray, settings, collector, broadphaseLayerFilter, objectLayerFilter, bodyFilter);
		if (collector.Body == null)
			return false;

		body = collector.Body;
		subShapeID = collector.SubShapeID2;
		contactPosition = collector.ContactPosition;
		contactNormal = collector.ContactNormal;
		suspensionLength = (0.0f < (rayLength * collector.GetEarlyOutFraction() - wheelRadius) ? (rayLength * collector.GetEarlyOutFraction() - wheelRadius) : 0.0f);

		return true;
	}

	public override void PredictContactProperties(PhysicsSystem physicsSystem, VehicleConstraint vehicleConstraint, uint wheelIndex, RVec3Arg origin, Vec3 direction, in BodyID vehicleBodyID, ref Body body, ref SubShapeID subShapeID, ref RVec3 contactPosition, ref Vec3 contactNormal, ref float suspensionLength)
	{
		// Recalculate the contact points assuming the contact point is on an infinite plane
		WheelSettings wheelSettings = vehicleConstraint.GetWheel(wheelIndex).Settings;
		float dDotN = direction.Dot(contactNormal);
		if (dDotN < -1.0e-6f)
		{
			// Reproject the contact position using the suspension ray and the plane formed by the contact position and normal
			contactPosition = origin + ((Vec3)(contactPosition - origin)).Dot(contactNormal) / dDotN * direction;

			// The suspension length is simply the distance between the contact position and the suspension origin excluding the wheel radius
			suspensionLength = Clamp(((Vec3)(contactPosition - origin)).Dot(direction) - wheelSettings.Radius, 0.0f, wheelSettings.SuspensionMaxLength);
		}
		else
		{
			// If the normal is pointing away we assume there's no collision anymore
			suspensionLength = wheelSettings.SuspensionMaxLength;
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
	/// @param up World space up vector, used to avoid colliding with vertical walls.
	/// @param maxSlopeAngle Max angle (rad) that is considered for colliding wheels. This is to avoid colliding with vertical walls.
	/// </summary>
	/// <param name="objectLayer">The object layer the wheel belongs to. This is used to determine which objects the wheel can collide with. Works as BodyCreationSettings::mObjectLayer.</param>
	/// <param name="radius">Radius of sphere</param>
	public VehicleCollisionTesterCastSphere(ObjectLayer objectLayer, float radius) : this(objectLayer, radius, Vec3.AxisY(), DegreesToRadians(80.0f)) { }
	public VehicleCollisionTesterCastSphere(ObjectLayer objectLayer, float radius, Vec3 up) : this(objectLayer, radius, up, DegreesToRadians(80.0f)) { }
	public VehicleCollisionTesterCastSphere(ObjectLayer objectLayer, float radius, Vec3 up, float maxSlopeAngle) : base(objectLayer) { _radius = radius; _up = up; _cosMaxSlopeAngle = Cos(maxSlopeAngle); }

	// See: VehicleCollisionTester
	private class Collide_MyCollector : CastShapeCollector
	{
		public Collide_MyCollector(PhysicsSystem physicsSystem, in RShapeCast shapeCast, Vec3 upDirection, float cosMaxSlopeAngle)
		{
			PhysicsSystem = physicsSystem;
			ShapeCast = shapeCast;
			UpDirection = upDirection;
			CosMaxSlopeAngle = cosMaxSlopeAngle;
		}

		public override void AddHit(in ShapeCastResult result)
		{
			// Test if this collision is closer/deeper than the previous one
			float earlyOut = result.GetEarlyOutFraction();
			if (earlyOut < GetEarlyOutFraction())
			{
				// Lock the body
				using var @lock = new BodyLockRead(PhysicsSystem.GetBodyLockInterfaceNoLock(), result.BodyID2);
				JPH.Assert(@lock.Succeeded()); // When this runs all bodies are locked so this should not fail
				Body body = @lock.GetBody();

				if (body.IsSensor())
					return;

				// Test that we're not hitting a vertical wall
				Vec3 normal = -result.PenetrationAxis.Normalized();
				if (normal.Dot(UpDirection) > CosMaxSlopeAngle)
				{
					// Update early out fraction to this hit
					UpdateEarlyOutFraction(earlyOut);

					// Get the contact properties
					Body = body;
					SubShapeID2 = result.SubShapeID2;
					ContactPosition = ShapeCast.CenterOfMassStart.GetTranslation() + result.ContactPointOn2;
					ContactNormal = normal;
					Fraction = result.Fraction;
				}
			}
		}

		// Configuration
		public PhysicsSystem PhysicsSystem;
		public RShapeCast ShapeCast;
		public Vec3 UpDirection;
		public float CosMaxSlopeAngle;

		// Resulting closest collision
		public Body? Body = null;
		public SubShapeID SubShapeID2;
		public RVec3 ContactPosition;
		public Vec3 ContactNormal;
		public float Fraction;
	}

	public override bool Collide(PhysicsSystem physicsSystem, VehicleConstraint vehicleConstraint, uint wheelIndex, RVec3Arg origin, Vec3 direction, in BodyID vehicleBodyID, out Body body, out SubShapeID subShapeID, out RVec3 contactPosition, out Vec3 contactNormal, out float suspensionLength)
	{
		body = default;
		subShapeID = default;
		contactPosition = default;
		contactNormal = default;
		suspensionLength = default;

		DefaultBroadPhaseLayerFilter defaultBroadphaseLayerFilter = physicsSystem.GetDefaultBroadPhaseLayerFilter(mObjectLayer);
		BroadPhaseLayerFilter broadphaseLayerFilter = BroadPhaseLayerFilter ?? defaultBroadphaseLayerFilter;

		DefaultObjectLayerFilter defaultObjectLayerFilter = physicsSystem.GetDefaultLayerFilter(mObjectLayer);
		ObjectLayerFilter objectLayerFilter = ObjectLayerFilter ?? defaultObjectLayerFilter;

		IgnoreSingleBodyFilter defaultBodyFilter = new(vehicleBodyID);
		BodyFilter bodyFilter = BodyFilter ?? defaultBodyFilter;

		SphereShape sphere = new(_radius);

		WheelSettings wheelSettings = vehicleConstraint.GetWheel(wheelIndex).Settings;
		float wheelRadius = wheelSettings.Radius;
		float shapeCastLength = wheelSettings.SuspensionMaxLength + wheelRadius - _radius;
		RShapeCast shapeCast = new(sphere, Vec3.One(), RMat44.Translation(origin), direction * shapeCastLength);

		ShapeCastSettings settings = new();
		settings.UseShrunkenShapeAndConvexRadius = true;
		settings.ReturnDeepestPoint = true;

		Collide_MyCollector collector = new(physicsSystem, shapeCast, _up, _cosMaxSlopeAngle);
		physicsSystem.NarrowPhaseQueryNoLock.CastShape(shapeCast, settings, shapeCast.CenterOfMassStart.GetTranslation(), collector, broadphaseLayerFilter, objectLayerFilter, bodyFilter);
		if (collector.Body == null)
			return false;

		body = collector.Body;
		subShapeID = collector.SubShapeID2;
		contactPosition = collector.ContactPosition;
		contactNormal = collector.ContactNormal;
		suspensionLength = (0.0f < (shapeCastLength * collector.Fraction + _radius - wheelRadius) ? (shapeCastLength * collector.Fraction + _radius - wheelRadius) : 0.0f);

		return true;
	}

	public override void PredictContactProperties(PhysicsSystem physicsSystem, VehicleConstraint vehicleConstraint, uint wheelIndex, RVec3Arg origin, Vec3 direction, in BodyID vehicleBodyID, ref Body body, ref SubShapeID subShapeID, ref RVec3 contactPosition, ref Vec3 contactNormal, ref float suspensionLength)
	{
		// Recalculate the contact points assuming the contact point is on an infinite plane
		WheelSettings wheelSettings = vehicleConstraint.GetWheel(wheelIndex).Settings;
		float dDotN = direction.Dot(contactNormal);
		if (dDotN < -1.0e-6f)
		{
			// Reproject the contact position using the suspension cast sphere and the plane formed by the contact position and normal
			// This solves x = origin + fraction * direction and (x - contactPosition) . contactNormal = _radius for fraction
			float ocDotN = ((Vec3)(contactPosition - origin)).Dot(contactNormal);
			float fraction = (_radius + ocDotN) / dDotN;
			contactPosition = origin + fraction * direction - _radius * contactNormal;

			// Calculate the new suspension length in the same way as the cast sphere normally does
			suspensionLength = Clamp(fraction + _radius - wheelSettings.Radius, 0.0f, wheelSettings.SuspensionMaxLength);
		}
		else
		{
			// If the normal is pointing away we assume there's no collision anymore
			suspensionLength = wheelSettings.SuspensionMaxLength;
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
	/// </summary>
	/// <param name="objectLayer">The object layer the wheel belongs to. This is used to determine which objects the wheel can collide with. Works as BodyCreationSettings::mObjectLayer.</param>
	/// <param name="convexRadiusFraction">Fraction of half the wheel width (or wheel radius if it is smaller) that is used as the convex radius</param>
	public VehicleCollisionTesterCastCylinder(ObjectLayer objectLayer, float convexRadiusFraction = 0.1f) : base(objectLayer) { _convexRadiusFraction = convexRadiusFraction; JPH.Assert(_convexRadiusFraction >= 0.0f && _convexRadiusFraction <= 1.0f); }

	// See: VehicleCollisionTester
	private class Collide_MyCollector : CastShapeCollector
	{
		public Collide_MyCollector(PhysicsSystem physicsSystem, in RShapeCast shapeCast)
		{
			PhysicsSystem = physicsSystem;
			ShapeCast = shapeCast;
		}

		public override void AddHit(in ShapeCastResult result)
		{
			// Test if this collision is closer/deeper than the previous one
			float earlyOut = result.GetEarlyOutFraction();
			if (earlyOut < GetEarlyOutFraction())
			{
				// Lock the body
				using var @lock = new BodyLockRead(PhysicsSystem.GetBodyLockInterfaceNoLock(), result.BodyID2);
				JPH.Assert(@lock.Succeeded()); // When this runs all bodies are locked so this should not fail
				Body body = @lock.GetBody();

				if (body.IsSensor())
					return;

				// Update early out fraction to this hit
				UpdateEarlyOutFraction(earlyOut);

				// Get the contact properties
				Body = body;
				SubShapeID2 = result.SubShapeID2;
				ContactPosition = ShapeCast.CenterOfMassStart.GetTranslation() + result.ContactPointOn2;
				ContactNormal = -result.PenetrationAxis.Normalized();
				Fraction = result.Fraction;
			}
		}

		// Configuration
		public PhysicsSystem PhysicsSystem;
		public RShapeCast ShapeCast;

		// Resulting closest collision
		public Body? Body = null;
		public SubShapeID SubShapeID2;
		public RVec3 ContactPosition;
		public Vec3 ContactNormal;
		public float Fraction;
	}

	public override bool Collide(PhysicsSystem physicsSystem, VehicleConstraint vehicleConstraint, uint wheelIndex, RVec3Arg origin, Vec3 direction, in BodyID vehicleBodyID, out Body body, out SubShapeID subShapeID, out RVec3 contactPosition, out Vec3 contactNormal, out float suspensionLength)
	{
		body = default;
		subShapeID = default;
		contactPosition = default;
		contactNormal = default;
		suspensionLength = default;

		DefaultBroadPhaseLayerFilter defaultBroadphaseLayerFilter = physicsSystem.GetDefaultBroadPhaseLayerFilter(mObjectLayer);
		BroadPhaseLayerFilter broadphaseLayerFilter = BroadPhaseLayerFilter ?? defaultBroadphaseLayerFilter;

		DefaultObjectLayerFilter defaultObjectLayerFilter = physicsSystem.GetDefaultLayerFilter(mObjectLayer);
		ObjectLayerFilter objectLayerFilter = ObjectLayerFilter ?? defaultObjectLayerFilter;

		IgnoreSingleBodyFilter defaultBodyFilter = new(vehicleBodyID);
		BodyFilter bodyFilter = BodyFilter ?? defaultBodyFilter;

		WheelSettings wheelSettings = vehicleConstraint.GetWheel(wheelIndex).Settings;
		float maxSuspensionLength = wheelSettings.SuspensionMaxLength;

		// Get the wheel transform given that the cylinder rotates around the Y axis
		RMat44 shapeCastStart = vehicleConstraint.GetWheelWorldTransform(wheelIndex, Vec3.AxisY(), Vec3.AxisX());
		shapeCastStart.SetTranslation(origin);

		// Construct a cylinder with the dimensions of the wheel
		float wheelHalfWidth = 0.5f * wheelSettings.Width;
		CylinderShape cylinder = new(wheelHalfWidth, wheelSettings.Radius, (wheelSettings.Radius < wheelHalfWidth ? wheelSettings.Radius : wheelHalfWidth) * _convexRadiusFraction);

		RShapeCast shapeCast = new(cylinder, Vec3.One(), shapeCastStart, direction * maxSuspensionLength);

		ShapeCastSettings settings = new();
		settings.UseShrunkenShapeAndConvexRadius = true;
		settings.ReturnDeepestPoint = true;

		Collide_MyCollector collector = new(physicsSystem, shapeCast);
		physicsSystem.NarrowPhaseQueryNoLock.CastShape(shapeCast, settings, shapeCast.CenterOfMassStart.GetTranslation(), collector, broadphaseLayerFilter, objectLayerFilter, bodyFilter);
		if (collector.Body == null)
			return false;

		body = collector.Body;
		subShapeID = collector.SubShapeID2;
		contactPosition = collector.ContactPosition;
		contactNormal = collector.ContactNormal;
		suspensionLength = maxSuspensionLength * collector.Fraction;

		return true;
	}

	public override void PredictContactProperties(PhysicsSystem physicsSystem, VehicleConstraint vehicleConstraint, uint wheelIndex, RVec3Arg inOrigin, Vec3 direction, in BodyID vehicleBodyID, ref Body body, ref SubShapeID subShapeID, ref RVec3 contactPosition, ref Vec3 contactNormal, ref float suspensionLength)
	{
		// Recalculate the contact points assuming the contact point is on an infinite plane
		WheelSettings wheelSettings = vehicleConstraint.GetWheel(wheelIndex).Settings;
		float dDotN = direction.Dot(contactNormal);
		if (dDotN < -1.0e-6f)
		{
			// Wheel size
			float halfWidth = 0.5f * wheelSettings.Width;
			float radius = wheelSettings.Radius;

			// Get the inverse local space contact normal for a cylinder pointing along Y
			RMat44 wheelTransform = vehicleConstraint.GetWheelWorldTransform(wheelIndex, Vec3.AxisY(), Vec3.AxisX());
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

			// Now we can use inOrigin + supportPoint as the start of a ray of our suspension to the contact plane
			// as know that it is the first point on the wheel that will hit the plane
			RVec3 origin = inOrigin + supportPoint;

			// Calculate contact position and suspension length, the is the same as VehicleCollisionTesterRay
			// but we don't need to take the radius into account anymore
			Vec3 oc = contactPosition - origin;
			contactPosition = origin + oc.Dot(contactNormal) / dDotN * direction;
			suspensionLength = Clamp(oc.Dot(direction), 0.0f, wheelSettings.SuspensionMaxLength);
		}
		else
		{
			// If the normal is pointing away we assume there's no collision anymore
			suspensionLength = wheelSettings.SuspensionMaxLength;
		}
	}

	private readonly float _convexRadiusFraction;
}
