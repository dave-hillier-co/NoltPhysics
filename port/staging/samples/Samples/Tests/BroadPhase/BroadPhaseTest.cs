// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Base class for a test involving only the broad phase
public abstract class BroadPhaseTest : Test, IDisposable
{
	private const int NUM_BODIES = 10000;

	//#define BROAD_PHASE		BroadPhaseBruteForce()

	// Destructor
	// PORT-TODO(destructor): the source deletes mBroadPhase and mBodyManager; delete has no C# form here
	public void Dispose()
	{
	}

	// Initialize the test
	public override void Initialize()
	{
		// Create body manager
		mBodyManager = new BodyManager();
		mBodyManager.Init(NUM_BODIES, 0, mBroadPhaseLayerInterface);

		// Create broadphase
		mBroadPhase = new BroadPhaseQuadTree();
		mBroadPhase.Init(mBodyManager, mBroadPhaseLayerInterface);
	}

	// Update the test, called after the physics update
	public override void PostPhysicsUpdate(float inDeltaTime)
	{
#if JPH_DEBUG_RENDERER
		mBodyManager.Draw(new BodyManager.DrawSettings(), new PhysicsSettings(), mDebugRenderer);
#endif // JPH_DEBUG_RENDERER
	}

	// Create bodies according to method outlined in "FAST SOFTWARE FOR BOX INTERSECTIONS by AFRA ZOMORODIAN" section "The balanced distribution"
	// http://pub.ist.ac.at/~edels/Papers/2002-J-01-FastBoxIntersection.pdf
	[SkipLocalsInit]
	protected void CreateBalancedDistribution(BodyManager inBodyManager, int inNumBodies, float inEnvironmentSize = 512.0f)
	{
		var random = new Mt19937(0x1ee7c0de);
		var zero_to_one = new UniformRealDistribution<float>(0.0f, 1.0f);
		float n = (float)inNumBodies;
		Vec3 max_box_start = Vec3.sReplicate(inEnvironmentSize * (1.0f - MathF.Pow(n, -1.0f / 3.0f)));
		Vec3 min_box_size = Vec3.sReplicate(1.0f / inEnvironmentSize);
		Vec3 max_box_size = Vec3.sReplicate(inEnvironmentSize * MathF.Pow(n, -1.0f / 3.0f)) - min_box_size;
		for (int b = 0; b < inNumBodies; ++b)
		{
			Unsafe.SkipInit(out AABox box);
			box.mMin = max_box_start * new Vec3(zero_to_one.Invoke(random), zero_to_one.Invoke(random), zero_to_one.Invoke(random)) - Vec3.sReplicate(0.5f * inEnvironmentSize);
			box.mMax = box.mMin + min_box_size + max_box_size * new Vec3(zero_to_one.Invoke(random), zero_to_one.Invoke(random), zero_to_one.Invoke(random));

			BodyCreationSettings s = new BodyCreationSettings();
			s.SetShape(new BoxShape(box.GetExtent(), 0.0f));
			s.mPosition = (RVec3)box.GetCenter();
			s.mRotation = Quat.sIdentity();
			s.mObjectLayer = (random.Invoke() % 10) == 0 ? Layers.MOVING : Layers.NON_MOVING;
			Body body = inBodyManager.AllocateBody(s);
			inBodyManager.AddBody(body);
		}
	}

	protected BPLayerInterfaceImpl mBroadPhaseLayerInterface = new BPLayerInterfaceImpl();
	protected BroadPhase? mBroadPhase = null;
	protected BodyManager? mBodyManager = null;
}
