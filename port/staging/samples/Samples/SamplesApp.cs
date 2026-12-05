// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

//-----------------------------------------------------------------------------
// RTTI definitions
//-----------------------------------------------------------------------------

internal struct TestNameAndRTTI
{
	public string			mName;
	public System.Type		mRTTI;
};

internal struct TestCategory
{
	public string			mName;
	public TestNameAndRTTI[] mTests;
	public size_t			mNumTests;
};

// Application class that runs the samples
public class SamplesApp : Application
{
	private static readonly TestNameAndRTTI[] sGeneralTests =
	[
		new TestNameAndRTTI { mName = "Simple", mRTTI = typeof(SimpleTest) },
		new TestNameAndRTTI { mName = "Stack", mRTTI = typeof(StackTest) },
		new TestNameAndRTTI { mName = "Wall", mRTTI = typeof(WallTest) },
		new TestNameAndRTTI { mName = "Pyramid", mRTTI = typeof(PyramidTest) },
		new TestNameAndRTTI { mName = "Island", mRTTI = typeof(IslandTest) },
		new TestNameAndRTTI { mName = "Funnel", mRTTI = typeof(FunnelTest) },
		new TestNameAndRTTI { mName = "2D Funnel", mRTTI = typeof(TwoDFunnelTest) },
		new TestNameAndRTTI { mName = "Friction", mRTTI = typeof(FrictionTest) },
		new TestNameAndRTTI { mName = "Friction (Per Triangle)", mRTTI = typeof(FrictionPerTriangleTest) },
		new TestNameAndRTTI { mName = "Conveyor Belt", mRTTI = typeof(ConveyorBeltTest) },
		new TestNameAndRTTI { mName = "Gravity Factor", mRTTI = typeof(GravityFactorTest) },
		new TestNameAndRTTI { mName = "Restitution", mRTTI = typeof(RestitutionTest) },
		new TestNameAndRTTI { mName = "Damping", mRTTI = typeof(DampingTest) },
		new TestNameAndRTTI { mName = "Kinematic", mRTTI = typeof(KinematicTest) },
		new TestNameAndRTTI { mName = "Contact Manifold", mRTTI = typeof(ContactManifoldTest) },
		new TestNameAndRTTI { mName = "Manifold Reduction", mRTTI = typeof(ManifoldReductionTest) },
		new TestNameAndRTTI { mName = "Center Of Mass", mRTTI = typeof(CenterOfMassTest) },
		new TestNameAndRTTI { mName = "Heavy On Light", mRTTI = typeof(HeavyOnLightTest) },
		new TestNameAndRTTI { mName = "High Speed", mRTTI = typeof(HighSpeedTest) },
		new TestNameAndRTTI { mName = "Change Motion Quality", mRTTI = typeof(ChangeMotionQualityTest) },
		new TestNameAndRTTI { mName = "Change Motion Type", mRTTI = typeof(ChangeMotionTypeTest) },
		new TestNameAndRTTI { mName = "Change Shape", mRTTI = typeof(ChangeShapeTest) },
		new TestNameAndRTTI { mName = "Change Object Layer", mRTTI = typeof(ChangeObjectLayerTest) },
		new TestNameAndRTTI { mName = "Load/Save Scene", mRTTI = typeof(LoadSaveSceneTest) },
		new TestNameAndRTTI { mName = "Load/Save Binary", mRTTI = typeof(LoadSaveBinaryTest) },
		new TestNameAndRTTI { mName = "Big vs Small", mRTTI = typeof(BigVsSmallTest) },
		new TestNameAndRTTI { mName = "Active Edges", mRTTI = typeof(ActiveEdgesTest) },
		new TestNameAndRTTI { mName = "Enhanced Internal Edge Removal", mRTTI = typeof(EnhancedInternalEdgeRemovalTest) },
		new TestNameAndRTTI { mName = "Multithreaded", mRTTI = typeof(MultithreadedTest) },
		new TestNameAndRTTI { mName = "Contact Listener", mRTTI = typeof(ContactListenerTest) },
		new TestNameAndRTTI { mName = "Modify Mass", mRTTI = typeof(ModifyMassTest) },
		new TestNameAndRTTI { mName = "Activate During Update", mRTTI = typeof(ActivateDuringUpdateTest) },
		new TestNameAndRTTI { mName = "Sensor", mRTTI = typeof(SensorTest) },
		new TestNameAndRTTI { mName = "Override Body Vs Body Collision", mRTTI = typeof(SimCollideBodyVsBodyTest) },
		new TestNameAndRTTI { mName = "Dynamic Mesh", mRTTI = typeof(DynamicMeshTest) },
		new TestNameAndRTTI { mName = "Allowed Degrees of Freedom", mRTTI = typeof(AllowedDOFsTest) },
		new TestNameAndRTTI { mName = "Shape Filter (Collision Detection)", mRTTI = typeof(ShapeFilterTest) },
		new TestNameAndRTTI { mName = "Shape Filter (Simulation)", mRTTI = typeof(SimShapeFilterTest) },
		new TestNameAndRTTI { mName = "Gyroscopic Force", mRTTI = typeof(GyroscopicForceTest) },
	];


	private static readonly TestNameAndRTTI[] sConstraintTests =
	[
		new TestNameAndRTTI { mName = "Point Constraint", mRTTI = typeof(PointConstraintTest) },
		new TestNameAndRTTI { mName = "Distance Constraint", mRTTI = typeof(DistanceConstraintTest) },
		new TestNameAndRTTI { mName = "Hinge Constraint", mRTTI = typeof(HingeConstraintTest) },
		new TestNameAndRTTI { mName = "Powered Hinge Constraint", mRTTI = typeof(PoweredHingeConstraintTest) },
		new TestNameAndRTTI { mName = "Slider Constraint", mRTTI = typeof(SliderConstraintTest) },
		new TestNameAndRTTI { mName = "Powered Slider Constraint", mRTTI = typeof(PoweredSliderConstraintTest) },
		new TestNameAndRTTI { mName = "Fixed Constraint", mRTTI = typeof(FixedConstraintTest) },
		new TestNameAndRTTI { mName = "Cone Constraint", mRTTI = typeof(ConeConstraintTest) },
		new TestNameAndRTTI { mName = "Swing Twist Constraint", mRTTI = typeof(SwingTwistConstraintTest) },
		new TestNameAndRTTI { mName = "Powered Swing Twist Constraint", mRTTI = typeof(PoweredSwingTwistConstraintTest) },
		new TestNameAndRTTI { mName = "Swing Twist Constraint Friction", mRTTI = typeof(SwingTwistConstraintFrictionTest) },
		new TestNameAndRTTI { mName = "Six DOF Constraint", mRTTI = typeof(SixDOFConstraintTest) },
		new TestNameAndRTTI { mName = "Path Constraint", mRTTI = typeof(PathConstraintTest) },
		new TestNameAndRTTI { mName = "Rack And Pinion Constraint", mRTTI = typeof(RackAndPinionConstraintTest) },
		new TestNameAndRTTI { mName = "Gear Constraint", mRTTI = typeof(GearConstraintTest) },
		new TestNameAndRTTI { mName = "Pulley Constraint", mRTTI = typeof(PulleyConstraintTest) },
		new TestNameAndRTTI { mName = "Spring", mRTTI = typeof(SpringTest) },
		new TestNameAndRTTI { mName = "Constraint Singularity", mRTTI = typeof(ConstraintSingularityTest) },
		new TestNameAndRTTI { mName = "Constraint vs Center Of Mass Change", mRTTI = typeof(ConstraintVsCOMChangeTest) },
		new TestNameAndRTTI { mName = "Constraint Priority", mRTTI = typeof(ConstraintPriorityTest) },
	];


	private static readonly TestNameAndRTTI[] sShapeTests =
	[
		new TestNameAndRTTI { mName = "Sphere Shape", mRTTI = typeof(SphereShapeTest) },
		new TestNameAndRTTI { mName = "Box Shape", mRTTI = typeof(BoxShapeTest) },
		new TestNameAndRTTI { mName = "Capsule Shape", mRTTI = typeof(CapsuleShapeTest) },
		new TestNameAndRTTI { mName = "Tapered Capsule Shape", mRTTI = typeof(TaperedCapsuleShapeTest) },
		new TestNameAndRTTI { mName = "Cylinder Shape", mRTTI = typeof(CylinderShapeTest) },
		new TestNameAndRTTI { mName = "Tapered Cylinder Shape", mRTTI = typeof(TaperedCylinderShapeTest) },
		new TestNameAndRTTI { mName = "Convex Hull Shape", mRTTI = typeof(ConvexHullShapeTest) },
		new TestNameAndRTTI { mName = "Mesh Shape", mRTTI = typeof(MeshShapeTest) },
		new TestNameAndRTTI { mName = "Mesh Shape Per Triangle User Data", mRTTI = typeof(MeshShapeUserDataTest) },
		new TestNameAndRTTI { mName = "Height Field Shape", mRTTI = typeof(HeightFieldShapeTest) },
		new TestNameAndRTTI { mName = "Deformed Height Field Shape", mRTTI = typeof(DeformedHeightFieldShapeTest) },
		new TestNameAndRTTI { mName = "Static Compound Shape", mRTTI = typeof(StaticCompoundShapeTest) },
		new TestNameAndRTTI { mName = "Mutable Compound Shape", mRTTI = typeof(MutableCompoundShapeTest) },
		new TestNameAndRTTI { mName = "Triangle Shape", mRTTI = typeof(TriangleShapeTest) },
		new TestNameAndRTTI { mName = "Plane Shape", mRTTI = typeof(PlaneShapeTest) },
		new TestNameAndRTTI { mName = "Rotated Translated Shape", mRTTI = typeof(RotatedTranslatedShapeTest) },
		new TestNameAndRTTI { mName = "Offset Center Of Mass Shape", mRTTI = typeof(OffsetCenterOfMassShapeTest) },
		new TestNameAndRTTI { mName = "Empty Shape", mRTTI = typeof(EmptyShapeTest) }
	];


	private static readonly TestNameAndRTTI[] sScaledShapeTests =
	[
		new TestNameAndRTTI { mName = "Sphere Shape", mRTTI = typeof(ScaledSphereShapeTest) },
		new TestNameAndRTTI { mName = "Box Shape", mRTTI = typeof(ScaledBoxShapeTest) },
		new TestNameAndRTTI { mName = "Capsule Shape", mRTTI = typeof(ScaledCapsuleShapeTest) },
		new TestNameAndRTTI { mName = "Tapered Capsule Shape", mRTTI = typeof(ScaledTaperedCapsuleShapeTest) },
		new TestNameAndRTTI { mName = "Cylinder Shape", mRTTI = typeof(ScaledCylinderShapeTest) },
		new TestNameAndRTTI { mName = "Tapered Cylinder Shape", mRTTI = typeof(ScaledTaperedCylinderShapeTest) },
		new TestNameAndRTTI { mName = "Convex Hull Shape", mRTTI = typeof(ScaledConvexHullShapeTest) },
		new TestNameAndRTTI { mName = "Mesh Shape", mRTTI = typeof(ScaledMeshShapeTest) },
		new TestNameAndRTTI { mName = "Height Field Shape", mRTTI = typeof(ScaledHeightFieldShapeTest) },
		new TestNameAndRTTI { mName = "Static Compound Shape", mRTTI = typeof(ScaledStaticCompoundShapeTest) },
		new TestNameAndRTTI { mName = "Mutable Compound Shape", mRTTI = typeof(ScaledMutableCompoundShapeTest) },
		new TestNameAndRTTI { mName = "Triangle Shape", mRTTI = typeof(ScaledTriangleShapeTest) },
		new TestNameAndRTTI { mName = "Plane Shape", mRTTI = typeof(ScaledPlaneShapeTest) },
		new TestNameAndRTTI { mName = "Offset Center Of Mass Shape", mRTTI = typeof(ScaledOffsetCenterOfMassShapeTest) },
		new TestNameAndRTTI { mName = "Dynamic Scaled Shape", mRTTI = typeof(DynamicScaledShape) }
	];


	private static readonly TestNameAndRTTI[] sRigTests =
	[
		new TestNameAndRTTI { mName = "Create Rig", mRTTI = typeof(CreateRigTest) },
		new TestNameAndRTTI { mName = "Load Rig", mRTTI = typeof(LoadRigTest) },
		new TestNameAndRTTI { mName = "Load / Save Rig", mRTTI = typeof(LoadSaveRigTest) },
		new TestNameAndRTTI { mName = "Load / Save Binary Rig", mRTTI = typeof(LoadSaveBinaryRigTest) },
		new TestNameAndRTTI { mName = "Kinematic Rig", mRTTI = typeof(KinematicRigTest) },
		new TestNameAndRTTI { mName = "Soft Keyframed Rig", mRTTI = typeof(SoftKeyframedRigTest) },
		new TestNameAndRTTI { mName = "Powered Rig", mRTTI = typeof(PoweredRigTest) },
		new TestNameAndRTTI { mName = "Skeleton Mapper", mRTTI = typeof(SkeletonMapperTest) },
		new TestNameAndRTTI { mName = "Rig Pile", mRTTI = typeof(RigPileTest) },
		new TestNameAndRTTI { mName = "Big World", mRTTI = typeof(BigWorldTest) }
	];


	private static readonly TestNameAndRTTI[] sCharacterTests =
	[
		new TestNameAndRTTI { mName = "Character", mRTTI = typeof(CharacterTest) },
		new TestNameAndRTTI { mName = "Character Virtual", mRTTI = typeof(CharacterVirtualTest) },
		new TestNameAndRTTI { mName = "Character Virtual vs Space Ship", mRTTI = typeof(CharacterSpaceShipTest) },
		new TestNameAndRTTI { mName = "Character Virtual vs Planet", mRTTI = typeof(CharacterPlanetTest) },
		new TestNameAndRTTI { mName = "Character Gathering", mRTTI = typeof(CharacterGatheringTest) },
	];


	private static readonly TestNameAndRTTI[] sWaterTests =
	[
		new TestNameAndRTTI { mName = "Shapes", mRTTI = typeof(WaterShapeTest) },
		new TestNameAndRTTI { mName = "Boat", mRTTI = typeof(BoatTest) },
	];


	private static readonly TestNameAndRTTI[] sVehicleTests =
	[
		new TestNameAndRTTI { mName = "Car (VehicleConstraint)", mRTTI = typeof(VehicleConstraintTest) },
		new TestNameAndRTTI { mName = "Motorcycle (VehicleConstraint)", mRTTI = typeof(MotorcycleTest) },
		new TestNameAndRTTI { mName = "Tank (VehicleConstraint)", mRTTI = typeof(TankTest) },
		new TestNameAndRTTI { mName = "Car (SixDOFConstraint)", mRTTI = typeof(VehicleSixDOFTest) },
		new TestNameAndRTTI { mName = "Vehicle Stress Test", mRTTI = typeof(VehicleStressTest) },
	];


	private static readonly TestNameAndRTTI[] sSoftBodyTests =
	[
		new TestNameAndRTTI { mName = "Soft Body vs Shapes", mRTTI = typeof(SoftBodyShapesTest) },
		new TestNameAndRTTI { mName = "Soft Body vs Fast Moving", mRTTI = typeof(SoftBodyVsFastMovingTest) },
		new TestNameAndRTTI { mName = "Soft Body Friction", mRTTI = typeof(SoftBodyFrictionTest) },
		new TestNameAndRTTI { mName = "Soft Body Restitution", mRTTI = typeof(SoftBodyRestitutionTest) },
		new TestNameAndRTTI { mName = "Soft Body Pressure", mRTTI = typeof(SoftBodyPressureTest) },
		new TestNameAndRTTI { mName = "Soft Body Gravity Factor", mRTTI = typeof(SoftBodyGravityFactorTest) },
		new TestNameAndRTTI { mName = "Soft Body Force", mRTTI = typeof(SoftBodyForceTest) },
		new TestNameAndRTTI { mName = "Soft Body Kinematic", mRTTI = typeof(SoftBodyKinematicTest) },
		new TestNameAndRTTI { mName = "Soft Body Update Position", mRTTI = typeof(SoftBodyUpdatePositionTest) },
		new TestNameAndRTTI { mName = "Soft Body Stress Test", mRTTI = typeof(SoftBodyStressTest) },
		new TestNameAndRTTI { mName = "Soft Body Vertex Radius Test", mRTTI = typeof(SoftBodyVertexRadiusTest) },
		new TestNameAndRTTI { mName = "Soft Body Contact Listener", mRTTI = typeof(SoftBodyContactListenerTest) },
		new TestNameAndRTTI { mName = "Soft Body Custom Update", mRTTI = typeof(SoftBodyCustomUpdateTest) },
		new TestNameAndRTTI { mName = "Soft Body LRA Constraint", mRTTI = typeof(SoftBodyLRAConstraintTest) },
		new TestNameAndRTTI { mName = "Soft Body Bend Constraint", mRTTI = typeof(SoftBodyBendConstraintTest) },
		new TestNameAndRTTI { mName = "Soft Body Skinned Constraint", mRTTI = typeof(SoftBodySkinnedConstraintTest) },
		new TestNameAndRTTI { mName = "Soft Body Cosserat Rod Constraint", mRTTI = typeof(SoftBodyCosseratRodConstraintTest) },
		new TestNameAndRTTI { mName = "Soft Body vs Sensor", mRTTI = typeof(SoftBodySensorTest) }
	];


	// PORT-TODO(other): the Hair samples are out of scope (known difference); the Hair tests and their category are kept as comments
	// static TestNameAndRTTI sHairTests[] =
	// {
	// 	new TestNameAndRTTI { mName = "Hair", mRTTI = typeof(HairTest) },
	// 	new TestNameAndRTTI { mName = "Hair Collision", mRTTI = typeof(HairCollisionTest) },
	// 	new TestNameAndRTTI { mName = "Hair Gravity Preload", mRTTI = typeof(HairGravityPreloadTest) },
	// };


	private static readonly TestNameAndRTTI[] sBroadPhaseTests =
	[
		new TestNameAndRTTI { mName = "Cast Ray", mRTTI = typeof(BroadPhaseCastRayTest) },
		new TestNameAndRTTI { mName = "Insertion", mRTTI = typeof(BroadPhaseInsertionTest) }
	];


	private static readonly TestNameAndRTTI[] sConvexCollisionTests =
	[
		new TestNameAndRTTI { mName = "Interactive Pairs", mRTTI = typeof(InteractivePairsTest) },
		new TestNameAndRTTI { mName = "EPA Test", mRTTI = typeof(EPATest) },
		new TestNameAndRTTI { mName = "Closest Point", mRTTI = typeof(ClosestPointTest) },
		new TestNameAndRTTI { mName = "Convex Hull", mRTTI = typeof(ConvexHullTest) },
		new TestNameAndRTTI { mName = "Convex Hull Shrink", mRTTI = typeof(ConvexHullShrinkTest) },
		new TestNameAndRTTI { mName = "Random Ray", mRTTI = typeof(RandomRayTest) },
		new TestNameAndRTTI { mName = "Capsule Vs Box", mRTTI = typeof(CapsuleVsBoxTest) }
	];


	private static readonly TestNameAndRTTI[] sTools =
	[
		new TestNameAndRTTI { mName = "Load Snapshot", mRTTI = typeof(LoadSnapshotTest) },
	];

	private static readonly TestCategory[] sAllCategories =
	[
		new TestCategory { mName = "General", mTests = sGeneralTests, mNumTests = (size_t)sGeneralTests.Length },
		new TestCategory { mName = "Shapes", mTests = sShapeTests, mNumTests = (size_t)sShapeTests.Length },
		new TestCategory { mName = "Scaled Shapes", mTests = sScaledShapeTests, mNumTests = (size_t)sScaledShapeTests.Length },
		new TestCategory { mName = "Constraints", mTests = sConstraintTests, mNumTests = (size_t)sConstraintTests.Length },
		new TestCategory { mName = "Rig", mTests = sRigTests, mNumTests = (size_t)sRigTests.Length },
		new TestCategory { mName = "Character", mTests = sCharacterTests, mNumTests = (size_t)sCharacterTests.Length },
		new TestCategory { mName = "Water", mTests = sWaterTests, mNumTests = (size_t)sWaterTests.Length },
		new TestCategory { mName = "Vehicle", mTests = sVehicleTests, mNumTests = (size_t)sVehicleTests.Length },
		new TestCategory { mName = "Soft Body", mTests = sSoftBodyTests, mNumTests = (size_t)sSoftBodyTests.Length },
		// new TestCategory { mName = "Hair", mTests = sHairTests, mNumTests = (size_t)sHairTests.Length },
		new TestCategory { mName = "Broad Phase", mTests = sBroadPhaseTests, mNumTests = (size_t)sBroadPhaseTests.Length },
		new TestCategory { mName = "Convex Collision", mTests = sConvexCollisionTests, mNumTests = (size_t)sConvexCollisionTests.Length },
		new TestCategory { mName = "Tools", mTests = sTools, mNumTests = (size_t)sTools.Length }
	];

	//-----------------------------------------------------------------------------
	// Configuration
	//-----------------------------------------------------------------------------
	private const uint cNumBodies = 10240;
	private const uint cNumBodyMutexes = 0; // Autodetect
	private const uint cMaxBodyPairs = 65536;
	private const uint cMaxContactConstraints = 20480;


	// Constructor / destructor
	public SamplesApp(string inCommandLine) :
		base("Jolt Physics Samples", inCommandLine)
	{
		// Limit the render frequency to our simulation frequency so we don't play back the simulation too fast
		// Note that if the simulation frequency > vsync frequency the simulation will slow down as we want
		// to visualize every simulation step. When the simulation frequency is lower than the vsync frequency
		// we will not render a new frame every frame as we want to show the result of the sim and not an interpolated version.
		SetRenderFrequency(mUpdateFrequency);

		// Allocate temp memory
		mTempAllocator = new TempAllocatorImpl(32 * 1024 * 1024);

		// Create job system
		mJobSystem = new JobSystemThreadPool(cMaxPhysicsJobs, cMaxPhysicsBarriers, mMaxConcurrentJobs - 1);

		// Create single threaded job system for validating
		mJobSystemValidating = new JobSystemSingleThreaded(cMaxPhysicsJobs);

		// Set shader loader
		mComputeSystem = mRenderer.GetComputeSystem();
		// PORT-TODO(other): the delegate type of mShaderLoader is not known here, and outData was copy assigned in the source
		mComputeSystem.mShaderLoader = (string inName, List<uint8> outData, out string outError) => {
			outError = default;

			// On other platforms they are in the Jolt source folder
			String base_path = "../Jolt/Shaders/";
			outData.Clear();
			outData.AddRange(ReadData(base_path + inName));
			return true;
		};

		// Create compute queue
		ComputeQueueResult queue_result = mComputeSystem.CreateComputeQueue();
		if (queue_result.HasError())
			FatalError(queue_result.GetError());
		mComputeQueue = queue_result.Get();


		{
			// Disable allocation checking
			using var dcmh = new DisableCustomMemoryHook();

			// Create UI
			UIElement main_menu = mDebugUI.CreateMenu();
			mDebugUI.CreateTextButton(main_menu, "Select Test", () => {
				UIElement tests = mDebugUI.CreateMenu();
				foreach (TestCategory c in sAllCategories)
				{
					mDebugUI.CreateTextButton(tests, c.mName, () => {
						UIElement category = mDebugUI.CreateMenu();
						for (uint j = 0; j < c.mNumTests; ++j)
						{
							uint j_captured = j; // The source captures j by value
							mDebugUI.CreateTextButton(category, c.mTests[j].mName, () => { StartTest(c.mTests[j_captured].mRTTI); });
						}
						mDebugUI.ShowMenu(category);
					});
				}
				mDebugUI.ShowMenu(tests);
			});
			mTestSettingsButton = mDebugUI.CreateTextButton(main_menu, "Test Settings", () => {
				UIElement test_settings = mDebugUI.CreateMenu();
				mTest.CreateSettingsMenu(mDebugUI, test_settings);
				mDebugUI.ShowMenu(test_settings);
			});
			mDebugUI.CreateTextButton(main_menu, "Restart Test (R)", () => { StartTest(mTestClass); });
			mDebugUI.CreateTextButton(main_menu, "Pause / Unpause (P)", () => { Pause(!IsPaused()); });
			mDebugUI.CreateTextButton(main_menu, "Run All Tests", () => { RunAllTests(); });
			mDebugUI.CreateTextButton(main_menu, "Next Test (N)", () => { NextTest(); });
			mDebugUI.CreateTextButton(main_menu, "Take Snapshot", () => { TakeSnapshot(); });
			mDebugUI.CreateTextButton(main_menu, "Take And Reload Snapshot", () => { TakeAndReloadSnapshot(); });
			mDebugUI.CreateTextButton(main_menu, "Physics Settings", () => {
				UIElement phys_settings = mDebugUI.CreateMenu();
				mDebugUI.CreateSlider(phys_settings, "Max Concurrent Jobs", (float)mMaxConcurrentJobs, 1, (float)Environment.ProcessorCount, 1, (float inValue) => { mMaxConcurrentJobs = (int)inValue; });
				mDebugUI.CreateSlider(phys_settings, "Gravity (m/s^2)", -mPhysicsSystem.GetGravity().GetY(), 0.0f, 20.0f, 1.0f, (float inValue) => { mPhysicsSystem.SetGravity(new Vec3(0, -inValue, 0)); });
				mDebugUI.CreateSlider(phys_settings, "Update Frequency (Hz)", mUpdateFrequency, 7.5f, 300.0f, 2.5f, (float inValue) => { mUpdateFrequency = inValue; SetRenderFrequency(mUpdateFrequency); });
				mDebugUI.CreateSlider(phys_settings, "Num Collision Steps", (float)mCollisionSteps, 1.0f, 4.0f, 1.0f, (float inValue) => { mCollisionSteps = (int)inValue; });
				mDebugUI.CreateSlider(phys_settings, "Num Velocity Steps", (float)mPhysicsSettings.mNumVelocitySteps, 0, 30, 1, (float inValue) => { mPhysicsSettings.mNumVelocitySteps = (uint)(int)MathF.Round(inValue, MidpointRounding.AwayFromZero); mPhysicsSystem.SetPhysicsSettings(mPhysicsSettings); });
				mDebugUI.CreateSlider(phys_settings, "Num Position Steps", (float)mPhysicsSettings.mNumPositionSteps, 0, 30, 1, (float inValue) => { mPhysicsSettings.mNumPositionSteps = (uint)(int)MathF.Round(inValue, MidpointRounding.AwayFromZero); mPhysicsSystem.SetPhysicsSettings(mPhysicsSettings); });
				mDebugUI.CreateSlider(phys_settings, "Baumgarte Stabilization Factor", mPhysicsSettings.mBaumgarte, 0.01f, 1.0f, 0.05f, (float inValue) => { mPhysicsSettings.mBaumgarte = inValue; mPhysicsSystem.SetPhysicsSettings(mPhysicsSettings); });
				mDebugUI.CreateSlider(phys_settings, "Speculative Contact Distance (m)", mPhysicsSettings.mSpeculativeContactDistance, 0.0f, 0.1f, 0.005f, (float inValue) => { mPhysicsSettings.mSpeculativeContactDistance = inValue; });
				mDebugUI.CreateSlider(phys_settings, "Penetration Slop (m)", mPhysicsSettings.mPenetrationSlop, 0.0f, 0.1f, 0.005f, (float inValue) => { mPhysicsSettings.mPenetrationSlop = inValue; });
				mDebugUI.CreateSlider(phys_settings, "Linear Cast Threshold", mPhysicsSettings.mLinearCastThreshold, 0.0f, 1.0f, 0.05f, (float inValue) => { mPhysicsSettings.mLinearCastThreshold = inValue; });
				mDebugUI.CreateSlider(phys_settings, "Min Velocity For Restitution (m/s)", mPhysicsSettings.mMinVelocityForRestitution, 0.0f, 10.0f, 0.1f, (float inValue) => { mPhysicsSettings.mMinVelocityForRestitution = inValue; mPhysicsSystem.SetPhysicsSettings(mPhysicsSettings); });
				mDebugUI.CreateSlider(phys_settings, "Time Before Sleep (s)", mPhysicsSettings.mTimeBeforeSleep, 0.1f, 1.0f, 0.1f, (float inValue) => { mPhysicsSettings.mTimeBeforeSleep = inValue; mPhysicsSystem.SetPhysicsSettings(mPhysicsSettings); });
				mDebugUI.CreateSlider(phys_settings, "Point Velocity Sleep Threshold (m/s)", mPhysicsSettings.mPointVelocitySleepThreshold, 0.01f, 1.0f, 0.01f, (float inValue) => { mPhysicsSettings.mPointVelocitySleepThreshold = inValue; mPhysicsSystem.SetPhysicsSettings(mPhysicsSettings); });
				mDebugUI.CreateCheckBox(phys_settings, "Constraint Warm Starting", mPhysicsSettings.mConstraintWarmStart, (UICheckBox.EState inState) => { mPhysicsSettings.mConstraintWarmStart = inState == UICheckBox.STATE_CHECKED; mPhysicsSystem.SetPhysicsSettings(mPhysicsSettings); });
				mDebugUI.CreateCheckBox(phys_settings, "Use Body Pair Contact Cache", mPhysicsSettings.mUseBodyPairContactCache, (UICheckBox.EState inState) => { mPhysicsSettings.mUseBodyPairContactCache = inState == UICheckBox.STATE_CHECKED; mPhysicsSystem.SetPhysicsSettings(mPhysicsSettings); });
				mDebugUI.CreateCheckBox(phys_settings, "Contact Manifold Reduction", mPhysicsSettings.mUseManifoldReduction, (UICheckBox.EState inState) => { mPhysicsSettings.mUseManifoldReduction = inState == UICheckBox.STATE_CHECKED; mPhysicsSystem.SetPhysicsSettings(mPhysicsSettings); });
				mDebugUI.CreateCheckBox(phys_settings, "Use Large Island Splitter", mPhysicsSettings.mUseLargeIslandSplitter, (UICheckBox.EState inState) => { mPhysicsSettings.mUseLargeIslandSplitter = inState == UICheckBox.STATE_CHECKED; mPhysicsSystem.SetPhysicsSettings(mPhysicsSettings); });
				mDebugUI.CreateCheckBox(phys_settings, "Allow Sleeping", mPhysicsSettings.mAllowSleeping, (UICheckBox.EState inState) => { mPhysicsSettings.mAllowSleeping = inState == UICheckBox.STATE_CHECKED; mPhysicsSystem.SetPhysicsSettings(mPhysicsSettings); });
				mDebugUI.CreateCheckBox(phys_settings, "Check Active Triangle Edges", mPhysicsSettings.mCheckActiveEdges, (UICheckBox.EState inState) => { mPhysicsSettings.mCheckActiveEdges = inState == UICheckBox.STATE_CHECKED; mPhysicsSystem.SetPhysicsSettings(mPhysicsSettings); });
				mDebugUI.CreateCheckBox(phys_settings, "Record State For Playback", mRecordState, (UICheckBox.EState inState) => { mRecordState = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(phys_settings, "Check Determinism", mCheckDeterminism, (UICheckBox.EState inState) => { mCheckDeterminism = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(phys_settings, "Install Contact Listener", mInstallContactListener, (UICheckBox.EState inState) => { mInstallContactListener = inState == UICheckBox.STATE_CHECKED; StartTest(mTestClass); });
				mDebugUI.ShowMenu(phys_settings);
			});
		#if JPH_DEBUG_RENDERER
			mDebugUI.CreateTextButton(main_menu, "Drawing Options", () => {
				UIElement drawing_options = mDebugUI.CreateMenu();
				mDebugUI.CreateCheckBox(drawing_options, "Draw Shapes (H)", mBodyDrawSettings.mDrawShape, (UICheckBox.EState inState) => { mBodyDrawSettings.mDrawShape = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Shapes Wireframe (Alt+W)", mBodyDrawSettings.mDrawShapeWireframe, (UICheckBox.EState inState) => { mBodyDrawSettings.mDrawShapeWireframe = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateComboBox(drawing_options, "Draw Shape Color", ["Instance", "Shape Type", "Motion Type", "Sleep", "Island", "Material"], (int)mBodyDrawSettings.mDrawShapeColor, (int inItem) => { mBodyDrawSettings.mDrawShapeColor = (BodyManager.EShapeColor)inItem; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw GetSupport + Cvx Radius (Shift+H)", mBodyDrawSettings.mDrawGetSupportFunction, (UICheckBox.EState inState) => { mBodyDrawSettings.mDrawGetSupportFunction = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Shapes Using GetTrianglesStart/Next (Alt+H)", mDrawGetTriangles, (UICheckBox.EState inState) => { mDrawGetTriangles = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw GetSupport Direction", mBodyDrawSettings.mDrawSupportDirection, (UICheckBox.EState inState) => { mBodyDrawSettings.mDrawSupportDirection = inState == UICheckBox.STATE_CHECKED; mBodyDrawSettings.mDrawGetSupportFunction |= mBodyDrawSettings.mDrawSupportDirection; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw GetSupportingFace (Shift+F)", mBodyDrawSettings.mDrawGetSupportingFace, (UICheckBox.EState inState) => { mBodyDrawSettings.mDrawGetSupportingFace = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Constraints (C)", mDrawConstraints, (UICheckBox.EState inState) => { mDrawConstraints = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Constraint Limits (L)", mDrawConstraintLimits, (UICheckBox.EState inState) => { mDrawConstraintLimits = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Constraint Reference Frame", mDrawConstraintReferenceFrame, (UICheckBox.EState inState) => { mDrawConstraintReferenceFrame = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Contact Point (1)", ContactConstraintManager.sDrawContactPoint, (UICheckBox.EState inState) => { ContactConstraintManager.sDrawContactPoint = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Supporting Faces (2)", ContactConstraintManager.sDrawSupportingFaces, (UICheckBox.EState inState) => { ContactConstraintManager.sDrawSupportingFaces = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Contact Point Reduction (3)", ContactConstraintManager.sDrawContactPointReduction, (UICheckBox.EState inState) => { ContactConstraintManager.sDrawContactPointReduction = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Contact Manifolds (M)", ContactConstraintManager.sDrawContactManifolds, (UICheckBox.EState inState) => { ContactConstraintManager.sDrawContactManifolds = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Motion Quality Linear Cast", PhysicsSystem.sDrawMotionQualityLinearCast, (UICheckBox.EState inState) => { PhysicsSystem.sDrawMotionQualityLinearCast = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Bounding Boxes", mBodyDrawSettings.mDrawBoundingBox, (UICheckBox.EState inState) => { mBodyDrawSettings.mDrawBoundingBox = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Broadphase Bounds", mDrawBroadPhaseBounds, (UICheckBox.EState inState) => { mDrawBroadPhaseBounds = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Center of Mass Transforms", mBodyDrawSettings.mDrawCenterOfMassTransform, (UICheckBox.EState inState) => { mBodyDrawSettings.mDrawCenterOfMassTransform = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw World Transforms", mBodyDrawSettings.mDrawWorldTransform, (UICheckBox.EState inState) => { mBodyDrawSettings.mDrawWorldTransform = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Velocity", mBodyDrawSettings.mDrawVelocity, (UICheckBox.EState inState) => { mBodyDrawSettings.mDrawVelocity = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Sleep Stats", mBodyDrawSettings.mDrawSleepStats, (UICheckBox.EState inState) => { mBodyDrawSettings.mDrawSleepStats = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Mass and Inertia (I)", mBodyDrawSettings.mDrawMassAndInertia, (UICheckBox.EState inState) => { mBodyDrawSettings.mDrawMassAndInertia = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Joints", mPoseDrawSettings.mDrawJoints, (UICheckBox.EState inState) => { mPoseDrawSettings.mDrawJoints = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Joint Orientations", mPoseDrawSettings.mDrawJointOrientations, (UICheckBox.EState inState) => { mPoseDrawSettings.mDrawJointOrientations = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Joint Names", mPoseDrawSettings.mDrawJointNames, (UICheckBox.EState inState) => { mPoseDrawSettings.mDrawJointNames = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Convex Hull Shape Face Outlines", ConvexHullShape.sDrawFaceOutlines, (UICheckBox.EState inState) => { ConvexHullShape.sDrawFaceOutlines = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Mesh Shape Triangle Groups", MeshShape.sDrawTriangleGroups, (UICheckBox.EState inState) => { MeshShape.sDrawTriangleGroups = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Mesh Shape Triangle Outlines", MeshShape.sDrawTriangleOutlines, (UICheckBox.EState inState) => { MeshShape.sDrawTriangleOutlines = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Height Field Shape Triangle Outlines", HeightFieldShape.sDrawTriangleOutlines, (UICheckBox.EState inState) => { HeightFieldShape.sDrawTriangleOutlines = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(drawing_options, "Draw Submerged Volumes", Shape.sDrawSubmergedVolumes, (UICheckBox.EState inState) => { Shape.sDrawSubmergedVolumes = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateTextButton(drawing_options, "Draw Character Virtual", () => {
					UIElement draw_character = mDebugUI.CreateMenu();
					mDebugUI.CreateCheckBox(draw_character, "Draw Character Virtual Constraints", CharacterVirtual.sDrawConstraints, (UICheckBox.EState inState) => { CharacterVirtual.sDrawConstraints = inState == UICheckBox.STATE_CHECKED; });
					mDebugUI.CreateCheckBox(draw_character, "Draw Character Virtual Walk Stairs", CharacterVirtual.sDrawWalkStairs, (UICheckBox.EState inState) => { CharacterVirtual.sDrawWalkStairs = inState == UICheckBox.STATE_CHECKED; });
					mDebugUI.CreateCheckBox(draw_character, "Draw Character Virtual Stick To Floor", CharacterVirtual.sDrawStickToFloor, (UICheckBox.EState inState) => { CharacterVirtual.sDrawStickToFloor = inState == UICheckBox.STATE_CHECKED; });
					mDebugUI.CreateCheckBox(draw_character, "Draw Character Supporting Volume", CharacterVirtual.sDrawSupportingVolume, (UICheckBox.EState inState) => { CharacterVirtual.sDrawSupportingVolume = inState == UICheckBox.STATE_CHECKED; });
					mDebugUI.ShowMenu(draw_character);
				});
				mDebugUI.CreateTextButton(drawing_options, "Draw Soft Body", () => {
					UIElement draw_soft_body = mDebugUI.CreateMenu();
					mDebugUI.CreateCheckBox(draw_soft_body, "Draw Vertices", mBodyDrawSettings.mDrawSoftBodyVertices, (UICheckBox.EState inState) => { mBodyDrawSettings.mDrawSoftBodyVertices = inState == UICheckBox.STATE_CHECKED; });
					mDebugUI.CreateCheckBox(draw_soft_body, "Draw Vertex Velocities", mBodyDrawSettings.mDrawSoftBodyVertexVelocities, (UICheckBox.EState inState) => { mBodyDrawSettings.mDrawSoftBodyVertexVelocities = inState == UICheckBox.STATE_CHECKED; });
					mDebugUI.CreateCheckBox(draw_soft_body, "Draw Edge Constraints", mBodyDrawSettings.mDrawSoftBodyEdgeConstraints, (UICheckBox.EState inState) => { mBodyDrawSettings.mDrawSoftBodyEdgeConstraints = inState == UICheckBox.STATE_CHECKED; });
					mDebugUI.CreateCheckBox(draw_soft_body, "Draw Bend Constraints", mBodyDrawSettings.mDrawSoftBodyBendConstraints, (UICheckBox.EState inState) => { mBodyDrawSettings.mDrawSoftBodyBendConstraints = inState == UICheckBox.STATE_CHECKED; });
					mDebugUI.CreateCheckBox(draw_soft_body, "Draw Volume Constraints", mBodyDrawSettings.mDrawSoftBodyVolumeConstraints, (UICheckBox.EState inState) => { mBodyDrawSettings.mDrawSoftBodyVolumeConstraints = inState == UICheckBox.STATE_CHECKED; });
					mDebugUI.CreateCheckBox(draw_soft_body, "Draw Skin Constraints", mBodyDrawSettings.mDrawSoftBodySkinConstraints, (UICheckBox.EState inState) => { mBodyDrawSettings.mDrawSoftBodySkinConstraints = inState == UICheckBox.STATE_CHECKED; });
					mDebugUI.CreateCheckBox(draw_soft_body, "Draw LRA Constraints", mBodyDrawSettings.mDrawSoftBodyLRAConstraints, (UICheckBox.EState inState) => { mBodyDrawSettings.mDrawSoftBodyLRAConstraints = inState == UICheckBox.STATE_CHECKED; });
					mDebugUI.CreateCheckBox(draw_soft_body, "Draw Rods", mBodyDrawSettings.mDrawSoftBodyRods, (UICheckBox.EState inState) => { mBodyDrawSettings.mDrawSoftBodyRods = inState == UICheckBox.STATE_CHECKED; });
					mDebugUI.CreateCheckBox(draw_soft_body, "Draw Rod States", mBodyDrawSettings.mDrawSoftBodyRodStates, (UICheckBox.EState inState) => { mBodyDrawSettings.mDrawSoftBodyRodStates = inState == UICheckBox.STATE_CHECKED; });
					mDebugUI.CreateCheckBox(draw_soft_body, "Draw Rod Bend Twist Constraints", mBodyDrawSettings.mDrawSoftBodyRodBendTwistConstraints, (UICheckBox.EState inState) => { mBodyDrawSettings.mDrawSoftBodyRodBendTwistConstraints = inState == UICheckBox.STATE_CHECKED; });
					mDebugUI.CreateCheckBox(draw_soft_body, "Draw Predicted Bounds", mBodyDrawSettings.mDrawSoftBodyPredictedBounds, (UICheckBox.EState inState) => { mBodyDrawSettings.mDrawSoftBodyPredictedBounds = inState == UICheckBox.STATE_CHECKED; });
					mDebugUI.CreateComboBox(draw_soft_body, "Draw Constraint Color", ["Constraint Type", "Constraint Group", "Constraint Order"], (int)mBodyDrawSettings.mDrawSoftBodyConstraintColor, (int inItem) => { mBodyDrawSettings.mDrawSoftBodyConstraintColor = (ESoftBodyConstraintColor)inItem; });
					mDebugUI.ShowMenu(draw_soft_body);
				});
				mDebugUI.ShowMenu(drawing_options);
			});
		#endif // JPH_DEBUG_RENDERER
			mDebugUI.CreateTextButton(main_menu, "Mouse Probe", () => {
				UIElement probe_options = mDebugUI.CreateMenu();
				mDebugUI.CreateComboBox(probe_options, "Mode", ["Pick", "Ray", "RayCollector", "CollidePoint", "CollideShape", "CollideShapeEdgRem", "CastShape", "CollideSoftBody", "TransfShape", "GetTriangles", "BP Ray", "BP Box", "BP Sphere", "BP Point", "BP OBox", "BP Cast Box"], (int)mProbeMode, (int inItem) => { mProbeMode = (EProbeMode)inItem; });
				mDebugUI.CreateComboBox(probe_options, "Shape", ["Sphere", "Box", "ConvexHull", "Capsule", "TaperedCapsule", "Cylinder", "Triangle", "RotatedTranslated", "StaticCompound", "StaticCompound2", "MutableCompound", "Mesh"], (int)mProbeShape, (int inItem) => { mProbeShape = (EProbeShape)inItem; });
				mDebugUI.CreateCheckBox(probe_options, "Scale Shape", mScaleShape, (UICheckBox.EState inState) => { mScaleShape = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateSlider(probe_options, "Scale X", mShapeScale.GetX(), -5.0f, 5.0f, 0.1f, (float inValue) => { mShapeScale.SetX(inValue); });
				mDebugUI.CreateSlider(probe_options, "Scale Y", mShapeScale.GetY(), -5.0f, 5.0f, 0.1f, (float inValue) => { mShapeScale.SetY(inValue); });
				mDebugUI.CreateSlider(probe_options, "Scale Z", mShapeScale.GetZ(), -5.0f, 5.0f, 0.1f, (float inValue) => { mShapeScale.SetZ(inValue); });
				mDebugUI.CreateComboBox(probe_options, "Back Face Cull Triangles", ["On", "Off"], (int)mBackFaceModeTriangles, (int inItem) => { mBackFaceModeTriangles = (EBackFaceMode)inItem; });
				mDebugUI.CreateComboBox(probe_options, "Back Face Cull Convex", ["On", "Off"], (int)mBackFaceModeConvex, (int inItem) => { mBackFaceModeConvex = (EBackFaceMode)inItem; });
				mDebugUI.CreateComboBox(probe_options, "Active Edge Mode", ["Only Active", "All"], (int)mActiveEdgeMode, (int inItem) => { mActiveEdgeMode = (EActiveEdgeMode)inItem; });
				mDebugUI.CreateComboBox(probe_options, "Collect Faces Mode", ["Collect Faces", "No Faces"], (int)mCollectFacesMode, (int inItem) => { mCollectFacesMode = (ECollectFacesMode)inItem; });
				mDebugUI.CreateSlider(probe_options, "Max Separation Distance", mMaxSeparationDistance, 0.0f, 5.0f, 0.1f, (float inValue) => { mMaxSeparationDistance = inValue; });
				mDebugUI.CreateSlider(probe_options, "Extra Convex Radius", mExtraConvexRadius, 0.0f, 5.0f, 0.1f, (float inValue) => { mExtraConvexRadius = inValue; });
				mDebugUI.CreateCheckBox(probe_options, "Treat Convex As Solid", mTreatConvexAsSolid, (UICheckBox.EState inState) => { mTreatConvexAsSolid = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(probe_options, "Return Deepest Point", mReturnDeepestPoint, (UICheckBox.EState inState) => { mReturnDeepestPoint = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(probe_options, "Shrunken Shape + Convex Radius", mUseShrunkenShapeAndConvexRadius, (UICheckBox.EState inState) => { mUseShrunkenShapeAndConvexRadius = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateCheckBox(probe_options, "Draw Supporting Face", mDrawSupportingFace, (UICheckBox.EState inState) => { mDrawSupportingFace = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateSlider(probe_options, "Max Hits", (float)mMaxHits, 0, 10, 1, (float inValue) => { mMaxHits = (int)inValue; });
				mDebugUI.CreateCheckBox(probe_options, "Closest Hit Per Body", mClosestHitPerBody, (UICheckBox.EState inState) => { mClosestHitPerBody = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.ShowMenu(probe_options);
			});
			mDebugUI.CreateTextButton(main_menu, "Shoot Object", () => {
				UIElement shoot_options = mDebugUI.CreateMenu();
				mDebugUI.CreateTextButton(shoot_options, "Shoot Object (B)", () => { ShootObject(); });
				mDebugUI.CreateSlider(shoot_options, "Initial Velocity", mShootObjectVelocity, 0.0f, 500.0f, 10.0f, (float inValue) => { mShootObjectVelocity = inValue; });
				mDebugUI.CreateComboBox(shoot_options, "Shape", ["Sphere", "ConvexHull", "Thin Bar", "Soft Body Cube"], (int)mShootObjectShape, (int inItem) => { mShootObjectShape = (EShootObjectShape)inItem; });
				mDebugUI.CreateComboBox(shoot_options, "Motion Quality", ["Discrete", "LinearCast"], (int)mShootObjectMotionQuality, (int inItem) => { mShootObjectMotionQuality = (EMotionQuality)inItem; });
				mDebugUI.CreateSlider(shoot_options, "Friction", mShootObjectFriction, 0.0f, 1.0f, 0.05f, (float inValue) => { mShootObjectFriction = inValue; });
				mDebugUI.CreateSlider(shoot_options, "Restitution", mShootObjectRestitution, 0.0f, 1.0f, 0.05f, (float inValue) => { mShootObjectRestitution = inValue; });
				mDebugUI.CreateCheckBox(shoot_options, "Scale Shape", mShootObjectScaleShape, (UICheckBox.EState inState) => { mShootObjectScaleShape = inState == UICheckBox.STATE_CHECKED; });
				mDebugUI.CreateSlider(shoot_options, "Scale X", mShootObjectShapeScale.GetX(), -5.0f, 5.0f, 0.1f, (float inValue) => { mShootObjectShapeScale.SetX(inValue); });
				mDebugUI.CreateSlider(shoot_options, "Scale Y", mShootObjectShapeScale.GetY(), -5.0f, 5.0f, 0.1f, (float inValue) => { mShootObjectShapeScale.SetY(inValue); });
				mDebugUI.CreateSlider(shoot_options, "Scale Z", mShootObjectShapeScale.GetZ(), -5.0f, 5.0f, 0.1f, (float inValue) => { mShootObjectShapeScale.SetZ(inValue); });
				mDebugUI.ShowMenu(shoot_options);
			});
			mDebugUI.CreateTextButton(main_menu, "Help", () => {
				UIElement help = mDebugUI.CreateMenu();
				mDebugUI.CreateStaticText(help,
					"ESC: Back to previous menu.\n" +
					"WASD + Mouse: Fly around. Hold Shift to speed up, Ctrl to slow down.\n" +
					"Space: Hold to pick up and drag a physics object under the crosshair.\n" +
					"P: Pause / unpause simulation.\n" +
					"O: Single step the simulation.\n" +
					",: Step back (only when Physics Settings / Record State for Playback is on).\n" +
					".: Step forward (only when Physics Settings / Record State for Playback is on).\n" +
					"Shift + ,: Play reverse (only when Physics Settings / Record State for Playback is on).\n" +
					"Shift + .: Replay forward (only when Physics Settings / Record State for Playback is on).\n" +
					"T: Dump frame timing information to profile_*.html (when JPH_PROFILE_ENABLED defined)."
				);
				mDebugUI.ShowMenu(help);
			});
			mDebugUI.ShowMenu(main_menu);
		}

		// Explode command line into separate arguments
		List<String> args = new List<String>();
		StringToVector(ToLower(inCommandLine), args, " ");

		// Remove empty entries (e.g. due to a trailing space) and entries starting with `-`
		for (int i = (int)args.Count - 1; i >= 0; --i)
			if (args[i].Length == 0 || args[i][0] == '-')
				args.RemoveAt(i);

		// Get test name from command line
		if (args.Count == 2)
		{
			String cmd = args[1];
			if (cmd == "alltests")
			{
				// Run all tests
				mCheckDeterminism = true;
				mExitAfterRunningTests = true;
				RunAllTests();
			}
			else
			{
				// Search for the test
				System.Type test = typeof(CreateRigTest);
				foreach (TestCategory c in sAllCategories)
					for (uint i = 0; i < c.mNumTests; ++i)
					{
						ref TestNameAndRTTI t = ref c.mTests[i];
						String test_name = ToLower(PortRTTI.GetName(t.mRTTI));
						if (test_name == cmd)
						{
							test = t.mRTTI;
							break;
						}
					}

				// Construct test
				StartTest(test);
			}
		}
		else
		{
			// Otherwise start default test
			StartTest(typeof(CreateRigTest));
		}
	}

	// Required by C#: a non-explicit single argument constructor is also an implicit conversion
	public static implicit operator SamplesApp(string inCommandLine) => new SamplesApp(inCommandLine);

	// PORT-TODO(destructor): the base destructor runs after this body in the source; chain base.Dispose() if the translation of Application needs it
	public override void Dispose()
	{
		// Clean up
		// delete mTest;
		// delete mContactListener;
		// delete mPhysicsSystem;
		mComputeQueue = null;
		mComputeSystem = null;
		// delete mJobSystemValidating;
		// delete mJobSystem;
		// delete mTempAllocator;
	}

	// Update the application
	public override bool UpdateFrame(float inDeltaTime)
	{
		// Reinitialize the job system if the concurrency setting changed
		if (mMaxConcurrentJobs != mJobSystem.GetMaxConcurrency())
			((JobSystemThreadPool)mJobSystem).SetNumThreads(mMaxConcurrentJobs - 1);

		// Decrement number of frames to show the description
		if (inDeltaTime > 0.0f && mShowDescription > 0)
			--mShowDescription;

		// Restart the test if the test requests this
		if (mTest.NeedsRestart())
		{
			StartTest(mTestClass);
			return true;
		}

		// Get the status string
		string description = mShowDescription > 0? mTest.GetDescription() : null;
		if (description != null)
			mStatusString = description + "\n" + mTest.GetStatusString();
		else
			mStatusString = mTest.GetStatusString();

		// Select the next test if automatic testing times out
		if (!CheckNextTest())
			return false;

		// Handle keyboard input
		bool shift = mKeyboard.IsKeyPressed(EKey.LShift) || mKeyboard.IsKeyPressed(EKey.RShift);
	#if JPH_DEBUG_RENDERER
		bool alt = mKeyboard.IsKeyPressed(EKey.LAlt) || mKeyboard.IsKeyPressed(EKey.RAlt);
	#endif // JPH_DEBUG_RENDERER
		for (EKey key = mKeyboard.GetFirstKey(); key != EKey.Invalid; key = mKeyboard.GetNextKey())
			switch (key)
			{
			case EKey.R:
				StartTest(mTestClass);
				return true;

			case EKey.N:
				NextTest();
				return true;

		#if JPH_DEBUG_RENDERER
			case EKey.H:
				if (shift)
					mBodyDrawSettings.mDrawGetSupportFunction = !mBodyDrawSettings.mDrawGetSupportFunction;
				else if (alt)
					mDrawGetTriangles = !mDrawGetTriangles;
				else
					mBodyDrawSettings.mDrawShape = !mBodyDrawSettings.mDrawShape;
				break;

			case EKey.F:
				if (shift)
					mBodyDrawSettings.mDrawGetSupportingFace = !mBodyDrawSettings.mDrawGetSupportingFace;
				break;

			case EKey.I:
				mBodyDrawSettings.mDrawMassAndInertia = !mBodyDrawSettings.mDrawMassAndInertia;
				break;

			case EKey.Num1:
				ContactConstraintManager.sDrawContactPoint = !ContactConstraintManager.sDrawContactPoint;
				break;

			case EKey.Num2:
				ContactConstraintManager.sDrawSupportingFaces = !ContactConstraintManager.sDrawSupportingFaces;
				break;

			case EKey.Num3:
				ContactConstraintManager.sDrawContactPointReduction = !ContactConstraintManager.sDrawContactPointReduction;
				break;

			case EKey.C:
				mDrawConstraints = !mDrawConstraints;
				break;

			case EKey.L:
				mDrawConstraintLimits = !mDrawConstraintLimits;
				break;

			case EKey.M:
				ContactConstraintManager.sDrawContactManifolds = !ContactConstraintManager.sDrawContactManifolds;
				break;

			case EKey.W:
				if (alt)
					mBodyDrawSettings.mDrawShapeWireframe = !mBodyDrawSettings.mDrawShapeWireframe;
				break;
		#endif // JPH_DEBUG_RENDERER

			case EKey.Comma:
				// Back stepping
				if (mPlaybackFrames.Count > 1)
				{
					if (mPlaybackMode == EPlaybackMode.Play)
					{
						JPH.Assert(mCurrentPlaybackFrame == -1);
						mCurrentPlaybackFrame = (int)mPlaybackFrames.Count - 1;
					}
					mPlaybackMode = shift? EPlaybackMode.Rewind : EPlaybackMode.StepBack;
				}
				break;

			case EKey.Period:
				// Forward stepping
				if (mPlaybackMode != EPlaybackMode.Play)
				{
					JPH.Assert(mCurrentPlaybackFrame >= 0);
					mPlaybackMode = shift? EPlaybackMode.FastForward : EPlaybackMode.StepForward;
				}
				break;

			}

		// Stop recording if record state is turned off
		if (!mRecordState)
		{
			mPlaybackFrames.Clear();
			mPlaybackMode = EPlaybackMode.Play;
			mCurrentPlaybackFrame = -1;
		}

		// Determine if we need to check deterministic simulation
		bool check_determinism = mCheckDeterminism && mTest.IsDeterministic();

		// Check if we've in replay mode
		if (mPlaybackMode != EPlaybackMode.Play)
		{
			// We're in replay mode
			JPH.Assert(mCurrentPlaybackFrame >= 0);

			// Ensure the simulation is paused
			Pause(true);

			// Always restore state when not paused, the debug drawing will be cleared
			bool restore_state = inDeltaTime > 0.0f;

			// Advance to the next frame when single stepping or unpausing
			switch (mPlaybackMode)
			{
			case EPlaybackMode.StepBack:
				mPlaybackMode = EPlaybackMode.Stop;
				goto case EPlaybackMode.Rewind; // [[fallthrough]]

			case EPlaybackMode.Rewind:
				if (mCurrentPlaybackFrame > 0)
				{
					mCurrentPlaybackFrame--;
					restore_state = true;
				}
				break;

			case EPlaybackMode.StepForward:
				mPlaybackMode = EPlaybackMode.Stop;
				goto case EPlaybackMode.FastForward; // [[fallthrough]]

			case EPlaybackMode.FastForward:
				if (mCurrentPlaybackFrame < (int)mPlaybackFrames.Count - 1)
				{
					mCurrentPlaybackFrame++;
					restore_state = true;
				}
				break;

			case EPlaybackMode.Stop:
			case EPlaybackMode.Play:
				// Satisfy compiler
				break;
			}

			// If the replay frame changed we need to update state
			if (restore_state)
			{
				// Clear existing debug stuff so we can render this restored frame
				// (if we're paused, we will otherwise not clear the debugging stuff)
				ClearDebugRenderer();

				// Restore state to what it was during that time
				ref PlayBackFrame frame = ref CollectionsMarshal.AsSpan(mPlaybackFrames)[mCurrentPlaybackFrame];
				RestoreState(frame.mState);

				// Also restore input back to what it was at the time
				frame.mInputState.Rewind();
				mTest.RestoreInputState(frame.mInputState);

				// Physics world is drawn using debug lines, when not paused
				// Draw state prior to step so that debug lines are created from the same state
				// (the constraints are solved on the current state and then the world is stepped)
				DrawPhysics();

				// Step the world (with fixed frequency)
				StepPhysics(mJobSystem);

			#if JPH_DEBUG_RENDERER
				// Draw any contacts that were collected through the contact listener
				if (mContactListener != null)
					mContactListener.DrawState();
			#endif // JPH_DEBUG_RENDERER

				// Validate that update result is the same as the previously recorded state
				if (check_determinism && mCurrentPlaybackFrame < (int)mPlaybackFrames.Count - 1)
					ValidateState(mPlaybackFrames[mCurrentPlaybackFrame + 1].mState);
			}

			// On the last frame go back to play mode
			if (mCurrentPlaybackFrame >= (int)mPlaybackFrames.Count - 1)
			{
				mPlaybackMode = EPlaybackMode.Play;
				mCurrentPlaybackFrame = -1;
			}

			// On the first frame go to stop mode
			if (mCurrentPlaybackFrame == 0)
				mPlaybackMode = EPlaybackMode.Stop;
		}
		else
		{
			// Normal update
			JPH.Assert(mCurrentPlaybackFrame == -1);

			if (inDeltaTime > 0.0f)
			{
				// Debugging functionality like shooting a ball and dragging objects
				UpdateDebug(inDeltaTime);

				{
					// Process input, this is done once and before we save the state so that we can save the input state
					Test.ProcessInputParams handle_input = new Test.ProcessInputParams();
					handle_input.mDeltaTime = 1.0f / mUpdateFrequency;
					handle_input.mKeyboard = mKeyboard;
					handle_input.mCameraState = GetCamera();
					mTest.ProcessInput(handle_input);
				}

				if (mRecordState || check_determinism)
				{
					// Record the state prior to the step
					mPlaybackFrames.Add(new PlayBackFrame());
					SaveState(mPlaybackFrames[^1].mState);

					// Save input too
					mTest.SaveInputState(mPlaybackFrames[^1].mInputState);
				}

				// Physics world is drawn using debug lines, when not paused
				// Draw state prior to step so that debug lines are created from the same state
				// (the constraints are solved on the current state and then the world is stepped)
				DrawPhysics();

				// Update the physics world
				StepPhysics(mJobSystem);

			#if JPH_DEBUG_RENDERER
				// Draw any contacts that were collected through the contact listener
				if (mContactListener != null)
					mContactListener.DrawState();
			#endif // JPH_DEBUG_RENDERER

				if (check_determinism)
				{
					// Save the current state
					StateRecorderImpl post_step_state = new StateRecorderImpl();
					SaveState(post_step_state);

					// Restore to the previous state
					ref PlayBackFrame frame = ref CollectionsMarshal.AsSpan(mPlaybackFrames)[^1];
					RestoreState(frame.mState);

					// Also restore input back to what it was at the time
					frame.mInputState.Rewind();
					mTest.RestoreInputState(frame.mInputState);

					// Step again
					StepPhysics(mJobSystemValidating);

					// Validate that the result is the same
					ValidateState(post_step_state);
				}
			}
		}

		return true;
	}

	// Override to specify the initial camera state (local to GetCameraPivot)
	public override void GetInitialCamera(ref CameraState ioState)
	{
		// Default if the test doesn't override it
		ioState.mPos = GetWorldScale() * new RVec3(30, 10, 30);
		ioState.mForward = -((Vec3)ioState.mPos).Normalized();

		mTest.GetInitialCamera(ref ioState);
	}

	// Override to specify a camera pivot point and orientation (world space)
	public override RMat44 GetCameraPivot(float inCameraHeading, float inCameraPitch)
	{
		return mTest.GetCameraPivot(inCameraHeading, inCameraPitch);
	}

	// Get scale factor for this world, used to boost camera speed and to scale detail of the shadows
	public override float GetWorldScale()
	{
		return mTest != null? mTest.GetWorldScale() : 1.0f;
	}

	// Start running a new test
	private void StartTest(System.Type inRTTI)
	{
		// Clear anything that is being rendered right now to avoid showing the previous test while initializing the new one
		ClearDebugRenderer();

		// Pop active menus, we might be in the settings menu for the test which will be dangling after restarting the test
		mDebugUI.BackToMain();

		// Store old gravity
		Vec3 old_gravity = mPhysicsSystem != null? mPhysicsSystem.GetGravity() : new Vec3(0, -9.81f, 0);

		// Discard old test
		// delete mTest;
		// delete mContactListener;
		// delete mPhysicsSystem;

		// Create physics system
		mPhysicsSystem = new PhysicsSystem();
		mPhysicsSystem.Init(cNumBodies, cNumBodyMutexes, cMaxBodyPairs, cMaxContactConstraints, mBroadPhaseLayerInterface, mObjectVsBroadPhaseLayerFilter, mObjectVsObjectLayerFilter);
		mPhysicsSystem.SetPhysicsSettings(mPhysicsSettings);

		// Restore gravity
		mPhysicsSystem.SetGravity(old_gravity);

		// Reset dragging
		mDragAnchor = null;
		mDragBody = new BodyID();
		mDragConstraint = null;
		mDragVertexIndex = ~(uint)0;
		mDragVertexPreviousInvMass = 0.0f;
		mDragFraction = 0.0f;

		// Reset playback state
		mPlaybackFrames.Clear();
		mPlaybackMode = EPlaybackMode.Play;
		mCurrentPlaybackFrame = -1;

		// Set new test
		mTestClass = inRTTI;
		mTest = (Test)PortRTTI.CreateObject(inRTTI);
		mTest.SetPhysicsSystem(mPhysicsSystem);
		mTest.SetJobSystem(mJobSystem);
		mTest.SetComputeSystem(mComputeSystem, mComputeQueue);
		mTest.SetDebugRenderer(mDebugRenderer);
		mTest.SetTempAllocator(mTempAllocator);
		if (mInstallContactListener)
		{
			mContactListener = new ContactListenerImpl();
			mContactListener.SetNextListener(mTest.GetContactListener());
			mPhysicsSystem.SetContactListener(mContactListener);
		}
		else
		{
			mContactListener = null;
			mPhysicsSystem.SetContactListener(mTest.GetContactListener());
		}
		mTest.Initialize();

		// Optimize the broadphase to make the first update fast
		mPhysicsSystem.OptimizeBroadPhase();

		// Make the world render relative to offset specified by test
		mRenderer.SetBaseOffset(mTest.GetDrawOffset());

		// Reset the camera to the original position
		ResetCamera();

		if (mIsRunningAllTests)
		{
			// Unpause and start the count down
			Pause(false);
			mTestTimeLeft = 10.0f;
		}
		else
		{
			// Start paused
			Pause(true);
			SingleStep();
		}

		// Check if test has settings menu
		mTestSettingsButton.SetDisabled(!mTest.HasSettingsMenu());

		// We're immediately doing a step, we want to display the description for the first 2 steps
		mShowDescription = 2;
	}

	// Run all tests one by one
	private void RunAllTests()
	{
		mIsRunningAllTests = true;
		StartTest(sAllCategories[0].mTests[0].mRTTI);
	}

	// Run the next test. Returns false when the application should exit.
	private bool NextTest()
	{
		// Find the next test to run based on the RTTI of the current test
		System.Type next_test = null;
		bool cur_test_found = false;
		foreach (TestCategory c in sAllCategories)
		{
			for (uint j = 0; j < c.mNumTests; ++j)
			{
				TestNameAndRTTI test = c.mTests[j];
				if (cur_test_found)
				{
					// We already found the current test so this test is the next test to run
					next_test = test.mRTTI;
					break;
				}
				else if (test.mRTTI == mTestClass)
				{
					// RTTI matches, the next test we encounter is the next test to run
					cur_test_found = true;
				}
			}

			if (next_test != null)
				break;
		}

		if (next_test == null)
		{
			mIsRunningAllTests = false;
			mTestTimeLeft = -1.0f;

			if (mExitAfterRunningTests)
				return false; // Exit the application now
			else
				Alert("Test run complete!");
		}
		else
		{
			// Start next test
			StartTest(next_test);
		}

		return true;
	}

	// Check if we've got to start the next test. Returns false when the application should exit.
	private bool CheckNextTest()
	{
		if (mTestTimeLeft >= 0.0f)
		{
			// Update status string
			if (!(mStatusString.Length == 0))
				mStatusString += "\n";
			mStatusString += string.Create(CultureInfo.InvariantCulture, $"{PortRTTI.GetName(mTestClass)}: Next test in {(double)mTestTimeLeft:F1}s");

			// Use physics time
			mTestTimeLeft -= 1.0f / mUpdateFrequency;

			// If time's up then go to the next test
			if (mTestTimeLeft < 0.0f)
				return NextTest();
		}

		return true;
	}

	// Create a snapshot of the physics system and save it to disc
	private void TakeSnapshot()
	{
		// Convert physics system to scene
		PhysicsScene scene = new PhysicsScene();
		scene.FromPhysicsSystem(mPhysicsSystem);

		// Save scene
		using Stream stream = File.Open("snapshot.bin", FileMode.Create, FileAccess.Write);
		StreamOutWrapper wrapper = new StreamOutWrapper(stream);
		if (stream != null)
			scene.SaveBinaryState(wrapper, true, true);
	}

	// Create a snapshot of the physics system, save it to disc and immediately reload it
	private void TakeAndReloadSnapshot()
	{
		TakeSnapshot();

		StartTest(typeof(LoadSnapshotTest));
	}

	// Probing the collision world
	private Shape CreateProbeShape()
	{
		Shape shape = null;
		switch (mProbeShape)
		{
		case EProbeShape.Sphere:
			shape = new SphereShape(0.2f);
			break;

		case EProbeShape.Box:
			shape = new BoxShape(new Vec3(0.1f, 0.2f, 0.3f));
			break;

		case EProbeShape.ConvexHull:
			{
				// Create tetrahedron
				List<Vec3> tetrahedron = new List<Vec3>();
				tetrahedron.Add(Vec3.sZero());
				tetrahedron.Add(new Vec3(0.2f, 0, 0.4f));
				tetrahedron.Add(new Vec3(0.4f, 0, 0));
				tetrahedron.Add(new Vec3(0.2f, -0.2f, 1.0f));
				shape = new ConvexHullShapeSettings(tetrahedron, 0.01f).Create().Get();
			}
			break;

		case EProbeShape.Capsule:
			shape = new CapsuleShape(0.2f, 0.1f);
			break;

		case EProbeShape.TaperedCapsule:
			shape = new TaperedCapsuleShapeSettings(0.2f, 0.1f, 0.2f).Create().Get();
			break;

		case EProbeShape.Cylinder:
			shape = new CylinderShape(0.2f, 0.1f);
			break;

		case EProbeShape.Triangle:
			shape = new TriangleShape(new Vec3(0.1f, 0.9f, 0.3f), new Vec3(-0.9f, -0.5f, 0.2f), new Vec3(0.7f, -0.3f, -0.1f));
			break;

		case EProbeShape.RotatedTranslated:
			shape = new RotatedTranslatedShape(new Vec3(0.1f, 0.2f, 0.3f), Quat.sRotation(Vec3.sAxisY(), 0.25f * JPH_PI), new BoxShape(new Vec3(0.1f, 0.2f, 0.3f)));
			break;

		case EProbeShape.StaticCompound:
			{
				List<Vec3> tetrahedron = new List<Vec3>();
				tetrahedron.Add(Vec3.sZero());
				tetrahedron.Add(new Vec3(-0.2f, 0, 0.4f));
				tetrahedron.Add(new Vec3(0, 0.2f, 0));
				tetrahedron.Add(new Vec3(0.2f, 0, 0.4f));
				Shape convex = new ConvexHullShapeSettings(tetrahedron, 0.01f).Create().Get();
				StaticCompoundShapeSettings compound_settings = new StaticCompoundShapeSettings();
				compound_settings.AddShape(new Vec3(-0.5f, 0, 0), Quat.sIdentity(), convex);
				compound_settings.AddShape(new Vec3(0.5f, 0, 0), Quat.sRotation(Vec3.sAxisX(), 0.5f * JPH_PI), convex);
				shape = compound_settings.Create().Get();
			}
			break;

		case EProbeShape.StaticCompound2:
			{
				StaticCompoundShapeSettings compound = new StaticCompoundShapeSettings();
				compound.AddShape(new Vec3(0, 0.5f, 0), Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI), new BoxShape(new Vec3(0.5f, 0.15f, 0.1f)));
				compound.AddShape(new Vec3(0.5f, 0, 0), Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI), new CylinderShape(0.5f, 0.1f));
				compound.AddShape(new Vec3(0, 0, 0.5f), Quat.sRotation(Vec3.sAxisX(), 0.5f * JPH_PI), new TaperedCapsuleShapeSettings(0.5f, 0.15f, 0.1f));
				StaticCompoundShapeSettings compound2 = new StaticCompoundShapeSettings();
				compound2.AddShape(new Vec3(0, 0, 0), Quat.sRotation(Vec3.sAxisX(), -0.25f * JPH_PI) * Quat.sRotation(Vec3.sAxisZ(), 0.25f * JPH_PI), compound);
				compound2.AddShape(new Vec3(0, -0.4f, 0), Quat.sRotation(Vec3.sAxisX(), 0.25f * JPH_PI) * Quat.sRotation(Vec3.sAxisZ(), -0.75f * JPH_PI), compound);
				shape = compound2.Create().Get();
			}
			break;

		case EProbeShape.MutableCompound:
			{
				List<Vec3> tetrahedron = new List<Vec3>();
				tetrahedron.Add(Vec3.sZero());
				tetrahedron.Add(new Vec3(-0.2f, 0, 0.4f));
				tetrahedron.Add(new Vec3(0, 0.2f, 0));
				tetrahedron.Add(new Vec3(0.2f, 0, 0.4f));
				Shape convex = new ConvexHullShapeSettings(tetrahedron, 0.01f).Create().Get();
				MutableCompoundShapeSettings compound_settings = new MutableCompoundShapeSettings();
				compound_settings.AddShape(new Vec3(-0.5f, 0, 0), Quat.sIdentity(), convex);
				compound_settings.AddShape(new Vec3(0.5f, 0, 0), Quat.sRotation(Vec3.sAxisX(), 0.5f * JPH_PI), convex);
				shape = compound_settings.Create().Get();
			}
			break;

		case EProbeShape.Mesh:
			shape = ShapeCreator.CreateTorusMesh(2.0f, 0.25f);
			break;
		}

		JPH.Assert(shape != null);

		// Scale the shape
		Vec3 scale = mScaleShape? shape.MakeScaleValid(mShapeScale) : Vec3.sOne();
		JPH.Assert(shape.IsValidScale(scale)); // Double check the MakeScaleValid function
		if (!ScaleHelpers.IsNotScaled(scale))
			shape = new ScaledShape(shape, scale);

		return shape;
	}

	// PORT-TODO(other): hoisted from a function local `auto` that holds a pointer to a member function with defaulted trailing arguments; the delegate signature and the default filter objects are assumed
	private delegate void CastProbe_collide_shape_function(NarrowPhaseQuery inObject, Shape inShape, Vec3 inShapeScale, RMat44 inCenterOfMassTransform, in CollideShapeSettings inCollideShapeSettings, RVec3 inBaseOffset, CollideShapeCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter, BodyFilter inBodyFilter, ShapeFilter inShapeFilter);

	[SkipLocalsInit]
	private bool CastProbe(float inProbeLength, out float outFraction, out RVec3 outPosition, out BodyID outID)
	{
		// Determine start and direction of the probe
		ref readonly CameraState camera = ref GetCamera();
		RVec3 start = camera.mPos;
		Vec3 direction = inProbeLength * camera.mForward;

		// Define a base offset that is halfway the probe to test getting the collision results relative to some offset.
		// Note that this is not necessarily the best choice for a base offset, but we want something that's not zero
		// and not the start of the collision test either to ensure that we'll see errors in the algorithm.
		RVec3 base_offset = start + 0.5f * direction;

		// Clear output
		outPosition = start + direction;
		outFraction = 1.0f;
		outID = new BodyID();

		bool had_hit = false;

		switch (mProbeMode)
		{
		case EProbeMode.Pick:
			{
				// Create ray
				RRayCast ray = new RRayCast { mOrigin = start, mDirection = direction };

				// Cast ray
				RayCastResult hit = new RayCastResult();
				had_hit = mPhysicsSystem.GetNarrowPhaseQuery().CastRay(ray, hit, new SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers.MOVING), new SpecifiedObjectLayerFilter(Layers.MOVING));

				// Fill in results
				outPosition = ray.GetPointOnRay(hit.mFraction);
				outFraction = hit.mFraction;
				outID = hit.mBodyID;

				if (had_hit)
					mDebugRenderer.DrawMarker(outPosition, Color.sYellow, 0.1f);
				else
					mDebugRenderer.DrawMarker(camera.mPos + 0.1f * camera.mForward, Color.sRed, 0.001f);
			}
			break;

		case EProbeMode.Ray:
			{
				// Create ray
				RRayCast ray = new RRayCast { mOrigin = start, mDirection = direction };

				// Cast ray
				RayCastResult hit = new RayCastResult();
				had_hit = mPhysicsSystem.GetNarrowPhaseQuery().CastRay(ray, hit);

				// Fill in results
				outPosition = ray.GetPointOnRay(hit.mFraction);
				outFraction = hit.mFraction;
				outID = hit.mBodyID;

				// Draw results
				if (had_hit)
				{
					using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterface(), hit.mBodyID);
					if (@lock.Succeeded())
					{
						Body hit_body = @lock.GetBody();

						// Draw hit
						Color color = hit_body.IsDynamic()? Color.sYellow : Color.sOrange;
						mDebugRenderer.DrawLine(start, outPosition, color);
						mDebugRenderer.DrawLine(outPosition, start + direction, Color.sRed);

						// Draw material
						PhysicsMaterial material2 = hit_body.GetShape().GetMaterial(hit.mSubShapeID2);
						mDebugRenderer.DrawText3D(outPosition, material2.GetDebugName());

						// Draw normal
						Vec3 normal = hit_body.GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, outPosition);
						mDebugRenderer.DrawArrow(outPosition, outPosition + normal, color, 0.01f);

						// Draw perpendicular axis to indicate hit position
						Vec3 perp1 = normal.GetNormalizedPerpendicular();
						Vec3 perp2 = normal.Cross(perp1);
						mDebugRenderer.DrawLine(outPosition - 0.1f * perp1, outPosition + 0.1f * perp1, color);
						mDebugRenderer.DrawLine(outPosition - 0.1f * perp2, outPosition + 0.1f * perp2, color);

						// Get and draw the result of GetSupportingFace
						if (mDrawSupportingFace)
						{
							StaticArray<Vec3, 32> face = new StaticArray<Vec3, 32>();
							hit_body.GetTransformedShape().GetSupportingFace(hit.mSubShapeID2, -normal, base_offset, ref face);
							mDebugRenderer.DrawWirePolygon(RMat44.sTranslation(base_offset), ref face, Color.sWhite, 0.01f);
						}
					}
				}
				else
				{
					mDebugRenderer.DrawMarker(outPosition, Color.sRed, 0.1f);
				}
			}
			break;

		case EProbeMode.RayCollector:
			{
				// Create ray
				RRayCast ray = new RRayCast { mOrigin = start, mDirection = direction };

				// Create settings
				RayCastSettings settings = new RayCastSettings();
				settings.mBackFaceModeTriangles = mBackFaceModeTriangles;
				settings.mBackFaceModeConvex = mBackFaceModeConvex;
				settings.mTreatConvexAsSolid = mTreatConvexAsSolid;

				// Cast ray
				List<RayCastResult> hits = new List<RayCastResult>();
				if (mMaxHits == 0)
				{
					AnyHitCollisionCollector<RayCastResult, CollisionCollectorTraitsCastRay> collector = new AnyHitCollisionCollector<RayCastResult, CollisionCollectorTraitsCastRay>();
					mPhysicsSystem.GetNarrowPhaseQuery().CastRay(ray, settings, collector);
					if (collector.HadHit())
						hits.Add(collector.mHit);
				}
				else if (mMaxHits == 1)
				{
					ClosestHitCollisionCollector<RayCastResult, CollisionCollectorTraitsCastRay> collector = new ClosestHitCollisionCollector<RayCastResult, CollisionCollectorTraitsCastRay>();
					mPhysicsSystem.GetNarrowPhaseQuery().CastRay(ray, settings, collector);
					if (collector.HadHit())
						hits.Add(collector.mHit);
				}
				else if (mClosestHitPerBody)
				{
					ClosestHitPerBodyCollisionCollector<RayCastResult, CollisionCollectorTraitsCastRay> collector = new ClosestHitPerBodyCollisionCollector<RayCastResult, CollisionCollectorTraitsCastRay>();
					mPhysicsSystem.GetNarrowPhaseQuery().CastRay(ray, settings, collector);
					collector.Sort();
					hits.InsertRange(hits.Count, collector.mHits);
					if ((int)hits.Count > mMaxHits)
						hits.Resize(mMaxHits);
				}
				else
				{
					AllHitCollisionCollector<RayCastResult, CollisionCollectorTraitsCastRay> collector = new AllHitCollisionCollector<RayCastResult, CollisionCollectorTraitsCastRay>();
					mPhysicsSystem.GetNarrowPhaseQuery().CastRay(ray, settings, collector);
					collector.Sort();
					hits.InsertRange(hits.Count, collector.mHits);
					if ((int)hits.Count > mMaxHits)
						hits.Resize(mMaxHits);
				}

				had_hit = !(hits.Count == 0);
				if (had_hit)
				{
					// Fill in results
					ref RayCastResult first_hit = ref CollectionsMarshal.AsSpan(hits)[0];
					outPosition = ray.GetPointOnRay(first_hit.mFraction);
					outFraction = first_hit.mFraction;
					outID = first_hit.mBodyID;

					// Draw results
					RVec3 prev_position = start;
					bool c = false;
					foreach (RayCastResult hit in hits)
					{
						// Draw line
						RVec3 position = ray.GetPointOnRay(hit.mFraction);
						mDebugRenderer.DrawLine(prev_position, position, c? Color.sGrey : Color.sWhite);
						c = !c;
						prev_position = position;

						using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterface(), hit.mBodyID);
						if (@lock.Succeeded())
						{
							Body hit_body = @lock.GetBody();

							// Draw material
							PhysicsMaterial material2 = hit_body.GetShape().GetMaterial(hit.mSubShapeID2);
							mDebugRenderer.DrawText3D(position, material2.GetDebugName());

							// Draw normal
							Color color = hit_body.IsDynamic()? Color.sYellow : Color.sOrange;
							Vec3 normal = hit_body.GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, position);
							mDebugRenderer.DrawArrow(position, position + normal, color, 0.01f);

							// Draw perpendicular axis to indicate hit position
							Vec3 perp1 = normal.GetNormalizedPerpendicular();
							Vec3 perp2 = normal.Cross(perp1);
							mDebugRenderer.DrawLine(position - 0.1f * perp1, position + 0.1f * perp1, color);
							mDebugRenderer.DrawLine(position - 0.1f * perp2, position + 0.1f * perp2, color);

							// Get and draw the result of GetSupportingFace
							if (mDrawSupportingFace)
							{
								StaticArray<Vec3, 32> face = new StaticArray<Vec3, 32>();
								hit_body.GetTransformedShape().GetSupportingFace(hit.mSubShapeID2, -normal, base_offset, ref face);
								mDebugRenderer.DrawWirePolygon(RMat44.sTranslation(base_offset), ref face, Color.sWhite, 0.01f);
							}
						}
					}

					// Draw remainder of line
					mDebugRenderer.DrawLine(ray.GetPointOnRay(hits[^1].mFraction), start + direction, Color.sRed);
				}
				else
				{
					// Draw 'miss'
					mDebugRenderer.DrawLine(start, start + direction, Color.sRed);
					mDebugRenderer.DrawMarker(start + direction, Color.sRed, 0.1f);
				}
			}
			break;

		case EProbeMode.CollidePoint:
			{
				// Create point
				const float fraction = 0.1f;
				RVec3 point = start + fraction * direction;

				// Collide point
				AllHitCollisionCollector<CollidePointResult, CollisionCollectorTraitsCollidePoint> collector = new AllHitCollisionCollector<CollidePointResult, CollisionCollectorTraitsCollidePoint>();
				mPhysicsSystem.GetNarrowPhaseQuery().CollidePoint(point, collector);

				had_hit = !(collector.mHits.Count == 0);
				if (had_hit)
				{
					// Draw results
					foreach (CollidePointResult hit in collector.mHits)
					{
						using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterface(), hit.mBodyID);
						if (@lock.Succeeded())
						{
							Body hit_body = @lock.GetBody();

							// Draw bounding box
							Color color = hit_body.IsDynamic()? Color.sYellow : Color.sOrange;
							mDebugRenderer.DrawWireBox(hit_body.GetCenterOfMassTransform(), hit_body.GetShape().GetLocalBounds(), color);
						}
					}
				}

				// Draw test location
				mDebugRenderer.DrawMarker(point, had_hit? Color.sGreen : Color.sRed, 0.1f);
			}
			break;

		case EProbeMode.CollideShape:
		case EProbeMode.CollideShapeWithInternalEdgeRemoval:
			{
				// Create shape cast
				Shape shape = CreateProbeShape();
				Mat44 rotation = Mat44.sRotation(Vec3.sAxisX(), 0.1f * JPH_PI) * Mat44.sRotation(Vec3.sAxisY(), 0.2f * JPH_PI);
				Mat44 com = Mat44.sTranslation(shape.GetCenterOfMass());
				RMat44 shape_transform = RMat44.sTranslation(start + 5.0f * camera.mForward) * rotation * com;

				// Create settings
				CollideShapeSettings settings = new CollideShapeSettings();
				settings.mActiveEdgeMode = mActiveEdgeMode;
				settings.mBackFaceMode = mBackFaceModeTriangles;
				settings.mCollectFacesMode = mCollectFacesMode;
				settings.mMaxSeparationDistance = mMaxSeparationDistance;

				// Select the right function
				CastProbe_collide_shape_function collide_shape_function = mProbeMode == EProbeMode.CollideShape?
					static (NarrowPhaseQuery inObject, Shape inShape, Vec3 inShapeScale, RMat44 inCenterOfMassTransform, in CollideShapeSettings inCollideShapeSettings, RVec3 inBaseOffset, CollideShapeCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter, BodyFilter inBodyFilter, ShapeFilter inShapeFilter) => inObject.CollideShape(inShape, inShapeScale, inCenterOfMassTransform, inCollideShapeSettings, inBaseOffset, ioCollector, inBroadPhaseLayerFilter, inObjectLayerFilter, inBodyFilter, inShapeFilter) :
					static (NarrowPhaseQuery inObject, Shape inShape, Vec3 inShapeScale, RMat44 inCenterOfMassTransform, in CollideShapeSettings inCollideShapeSettings, RVec3 inBaseOffset, CollideShapeCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter, BodyFilter inBodyFilter, ShapeFilter inShapeFilter) => inObject.CollideShapeWithInternalEdgeRemoval(inShape, inShapeScale, inCenterOfMassTransform, inCollideShapeSettings, inBaseOffset, ioCollector, inBroadPhaseLayerFilter, inObjectLayerFilter, inBodyFilter, inShapeFilter);

				List<CollideShapeResult> hits = new List<CollideShapeResult>();
				if (mMaxHits == 0)
				{
					AnyHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new AnyHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>();
					collide_shape_function(mPhysicsSystem.GetNarrowPhaseQuery(), shape, Vec3.sOne(), shape_transform, settings, base_offset, collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter(), new BodyFilter(), new ShapeFilter());
					if (collector.HadHit())
						hits.Add(collector.mHit);
				}
				else if (mMaxHits == 1)
				{
					ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>();
					collide_shape_function(mPhysicsSystem.GetNarrowPhaseQuery(), shape, Vec3.sOne(), shape_transform, settings, base_offset, collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter(), new BodyFilter(), new ShapeFilter());
					if (collector.HadHit())
						hits.Add(collector.mHit);
				}
				else if (mClosestHitPerBody)
				{
					ClosestHitPerBodyCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new ClosestHitPerBodyCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>();
					collide_shape_function(mPhysicsSystem.GetNarrowPhaseQuery(), shape, Vec3.sOne(), shape_transform, settings, base_offset, collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter(), new BodyFilter(), new ShapeFilter());
					collector.Sort();
					hits.InsertRange(hits.Count, collector.mHits);
					if ((int)hits.Count > mMaxHits)
						hits.Resize(mMaxHits);
				}
				else
				{
					AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>();
					collide_shape_function(mPhysicsSystem.GetNarrowPhaseQuery(), shape, Vec3.sOne(), shape_transform, settings, base_offset, collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter(), new BodyFilter(), new ShapeFilter());
					collector.Sort();
					hits.InsertRange(hits.Count, collector.mHits);
					if ((int)hits.Count > mMaxHits)
						hits.Resize(mMaxHits);
				}

				had_hit = !(hits.Count == 0);
				if (had_hit)
				{
					// Draw results
					foreach (ref CollideShapeResult hit in CollectionsMarshal.AsSpan(hits))
					{
						// Draw 'hit'
						using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterface(), hit.mBodyID2);
						if (@lock.Succeeded())
						{
							Body hit_body = @lock.GetBody();

							// Draw contact
							RVec3 contact_position1 = base_offset + hit.mContactPointOn1;
							RVec3 contact_position2 = base_offset + hit.mContactPointOn2;
							mDebugRenderer.DrawMarker(contact_position1, Color.sGreen, 0.1f);
							mDebugRenderer.DrawMarker(contact_position2, Color.sRed, 0.1f);

							Vec3 pen_axis = hit.mPenetrationAxis;
							float pen_axis_len = pen_axis.Length();
							if (pen_axis_len > 0.0f)
							{
								pen_axis /= pen_axis_len;

								// Draw penetration axis with length of the penetration
								mDebugRenderer.DrawArrow(contact_position2, contact_position2 + pen_axis * hit.mPenetrationDepth, Color.sYellow, 0.01f);

								// Draw normal (flipped so it points towards body 1)
								mDebugRenderer.DrawArrow(contact_position2, contact_position2 - pen_axis, Color.sOrange, 0.01f);
							}

							// Draw material
							PhysicsMaterial material2 = hit_body.GetShape().GetMaterial(hit.mSubShapeID2);
							mDebugRenderer.DrawText3D(contact_position2, material2.GetDebugName() + string.Create(CultureInfo.InvariantCulture, $", pen={(double)hit.mPenetrationDepth:F3}"));

							// Draw faces
							mDebugRenderer.DrawWirePolygon(RMat44.sTranslation(base_offset), ref hit.mShape1Face, Color.sYellow, 0.01f);
							mDebugRenderer.DrawWirePolygon(RMat44.sTranslation(base_offset), ref hit.mShape2Face, Color.sRed, 0.01f);
						}
					}
				}

			#if JPH_DEBUG_RENDERER
				// Draw shape
				shape.Draw(mDebugRenderer, shape_transform, Vec3.sOne(), had_hit? Color.sGreen : Color.sGrey, false, false);
			#endif // JPH_DEBUG_RENDERER
			}
			break;

		case EProbeMode.CastShape:
			{
				// Create shape cast
				Shape shape = CreateProbeShape();
				Mat44 rotation = Mat44.sRotation(Vec3.sAxisX(), 0.1f * JPH_PI) * Mat44.sRotation(Vec3.sAxisY(), 0.2f * JPH_PI);
				RShapeCast shape_cast = RShapeCast.sFromWorldTransform(shape, Vec3.sOne(), RMat44.sTranslation(start) * rotation, direction);

				// Settings
				ShapeCastSettings settings = new ShapeCastSettings();
				settings.mExtraConvexRadius = mExtraConvexRadius;
				settings.mUseShrunkenShapeAndConvexRadius = mUseShrunkenShapeAndConvexRadius;
				settings.mActiveEdgeMode = mActiveEdgeMode;
				settings.mBackFaceModeTriangles = mBackFaceModeTriangles;
				settings.mBackFaceModeConvex = mBackFaceModeConvex;
				settings.mReturnDeepestPoint = mReturnDeepestPoint;
				settings.mCollectFacesMode = mCollectFacesMode;

				// Cast shape
				List<ShapeCastResult> hits = new List<ShapeCastResult>();
				if (mMaxHits == 0)
				{
					AnyHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new AnyHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
					mPhysicsSystem.GetNarrowPhaseQuery().CastShape(shape_cast, settings, base_offset, collector);
					if (collector.HadHit())
						hits.Add(collector.mHit);
				}
				else if (mMaxHits == 1)
				{
					ClosestHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new ClosestHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
					mPhysicsSystem.GetNarrowPhaseQuery().CastShape(shape_cast, settings, base_offset, collector);
					if (collector.HadHit())
						hits.Add(collector.mHit);
				}
				else if (mClosestHitPerBody)
				{
					ClosestHitPerBodyCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new ClosestHitPerBodyCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
					mPhysicsSystem.GetNarrowPhaseQuery().CastShape(shape_cast, settings, base_offset, collector);
					collector.Sort();
					hits.InsertRange(hits.Count, collector.mHits);
					if ((int)hits.Count > mMaxHits)
						hits.Resize(mMaxHits);
				}
				else
				{
					AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
					mPhysicsSystem.GetNarrowPhaseQuery().CastShape(shape_cast, settings, base_offset, collector);
					collector.Sort();
					hits.InsertRange(hits.Count, collector.mHits);
					if ((int)hits.Count > mMaxHits)
						hits.Resize(mMaxHits);
				}

				had_hit = !(hits.Count == 0);
				if (had_hit)
				{
					// Fill in results
					ref ShapeCastResult first_hit = ref CollectionsMarshal.AsSpan(hits)[0];
					outPosition = shape_cast.GetPointOnRay(first_hit.mFraction);
					outFraction = first_hit.mFraction;
					outID = first_hit.mBodyID2;

					// Draw results
					RVec3 prev_position = start;
					bool c = false;
					foreach (ref ShapeCastResult hit in CollectionsMarshal.AsSpan(hits))
					{
						// Draw line
						RVec3 position = shape_cast.GetPointOnRay(hit.mFraction);
						mDebugRenderer.DrawLine(prev_position, position, c? Color.sGrey : Color.sWhite);
						c = !c;
						prev_position = position;

						using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterface(), hit.mBodyID2);
						if (@lock.Succeeded())
						{
							Body hit_body = @lock.GetBody();

							// Draw shape
							Color color = hit_body.IsDynamic()? Color.sYellow : Color.sOrange;
						#if JPH_DEBUG_RENDERER
							shape_cast.mShape.Draw(mDebugRenderer, shape_cast.mCenterOfMassStart.PostTranslated(hit.mFraction * shape_cast.mDirection), Vec3.sOne(), color, false, false);
						#endif // JPH_DEBUG_RENDERER

							// Draw normal
							RVec3 contact_position1 = base_offset + hit.mContactPointOn1;
							RVec3 contact_position2 = base_offset + hit.mContactPointOn2;
							Vec3 normal = hit.mPenetrationAxis.Normalized();
							mDebugRenderer.DrawArrow(contact_position2, contact_position2 - normal, color, 0.01f); // Flip to make it point towards the cast body

							// Contact position 1
							mDebugRenderer.DrawMarker(contact_position1, Color.sGreen, 0.1f);

							// Draw perpendicular axis to indicate contact position 2
							Vec3 perp1 = normal.GetNormalizedPerpendicular();
							Vec3 perp2 = normal.Cross(perp1);
							mDebugRenderer.DrawLine(contact_position2 - 0.1f * perp1, contact_position2 + 0.1f * perp1, color);
							mDebugRenderer.DrawLine(contact_position2 - 0.1f * perp2, contact_position2 + 0.1f * perp2, color);

							// Draw material
							PhysicsMaterial material2 = hit_body.GetShape().GetMaterial(hit.mSubShapeID2);
							mDebugRenderer.DrawText3D(position, material2.GetDebugName() + string.Create(CultureInfo.InvariantCulture, $", pen={(double)hit.mPenetrationDepth:F3}"));

							// Draw faces
							mDebugRenderer.DrawWirePolygon(RMat44.sTranslation(base_offset), ref hit.mShape1Face, Color.sYellow, 0.01f);
							mDebugRenderer.DrawWirePolygon(RMat44.sTranslation(base_offset), ref hit.mShape2Face, Color.sRed, 0.01f);
						}
					}

					// Draw remainder of line
					mDebugRenderer.DrawLine(shape_cast.GetPointOnRay(hits[^1].mFraction), start + direction, Color.sRed);
				}
				else
				{
					// Draw 'miss'
					mDebugRenderer.DrawLine(start, start + direction, Color.sRed);
				#if JPH_DEBUG_RENDERER
					shape_cast.mShape.Draw(mDebugRenderer, shape_cast.mCenterOfMassStart.PostTranslated(shape_cast.mDirection), Vec3.sOne(), Color.sRed, false, false);
				#endif // JPH_DEBUG_RENDERER
				}
			}
			break;

		case EProbeMode.CollideSoftBody:
			{
				const float fraction = 0.2f;
				const float max_distance = 10.0f;

				// Create a soft body vertex iterator
				const float inv_mass = 1.0f;
				Vec3 position = fraction * direction;
				Plane largest_penetration_collision_plane;
				Unsafe.SkipInit(out largest_penetration_collision_plane);
				float largest_penetration = -FLT_MAX;
				int largest_penetration_colliding_shape_idx = -1;
				// PORT-TODO(type): the iterator holds pointers to these locals; the C# constructor's parameter modes are not known here
				CollideSoftBodyVertexIterator vertex_iterator = new CollideSoftBodyVertexIterator(position, inv_mass, ref largest_penetration_collision_plane, ref largest_penetration, ref largest_penetration_colliding_shape_idx);

				// Get shapes in a large radius around the start position
				AABox box = new AABox((Vec3)(start + position), max_distance);
				AllHitCollisionCollector<TransformedShape, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<TransformedShape, CollisionCollectorTraitsCollideShape>();
				mPhysicsSystem.GetNarrowPhaseQuery().CollectTransformedShapes(box, collector);

				// Closest point found using CollideShape, position relative to 'start'
				Vec3 closest_point = position;
				float closest_point_penetration = 0;

				// Test against each shape
				for (int colliding_shape_index = 0; colliding_shape_index < collector.mHits.Count; ++colliding_shape_index)
				{
					ref TransformedShape ts = ref CollectionsMarshal.AsSpan(collector.mHits)[colliding_shape_index];
					// int colliding_shape_index = int(&ts - collector.mHits.data());
					ts.mShape.CollideSoftBodyVertices((RMat44.sTranslation(-start) * ts.GetCenterOfMassTransform()).ToMat44(), ts.GetShapeScale(), vertex_iterator, 1, colliding_shape_index);
					if (largest_penetration_colliding_shape_idx == colliding_shape_index)
					{
						// To draw a plane, we need a point but CollideSoftBodyVertices doesn't provide one, so we use CollideShape with a tiny sphere to get the closest point and then project that onto the plane to draw the plane
						SphereShape point_sphere = new SphereShape(1.0e-6f);
						// point_sphere.SetEmbedded();
						CollideShapeSettings settings = new CollideShapeSettings();
						settings.mMaxSeparationDistance = Sqrt(3.0f) * max_distance; // Box is extended in all directions by max_distance
						ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collide_shape_collector = new ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>();
						ts.CollideShape(point_sphere, Vec3.sOne(), RMat44.sTranslation(start + position), settings, start, collide_shape_collector);
						if (collide_shape_collector.HadHit())
						{
							closest_point = collide_shape_collector.mHit.mContactPointOn2;
							closest_point_penetration = collide_shape_collector.mHit.mPenetrationDepth;
						}
					}
				}

				// Draw test point
				mDebugRenderer.DrawMarker(start + position, Color.sYellow, 0.1f);
				mDebugRenderer.DrawMarker(start + closest_point, Color.sRed, 0.1f);

				// Draw collision plane
				if (largest_penetration_colliding_shape_idx != -1)
				{
					RVec3 plane_point = start + position - largest_penetration_collision_plane.GetNormal() * largest_penetration_collision_plane.SignedDistance(position);
					mDebugRenderer.DrawPlane(plane_point, largest_penetration_collision_plane.GetNormal(), Color.sGreen, 2.0f);

					if (MathF.Abs(closest_point_penetration - largest_penetration) > 0.001f)
						mDebugRenderer.DrawText3D(plane_point, string.Create(CultureInfo.InvariantCulture, $"Pen {(double)largest_penetration:F6} (exp {(double)closest_point_penetration:F6})"));
					else
						mDebugRenderer.DrawText3D(plane_point, string.Create(CultureInfo.InvariantCulture, $"Pen {(double)largest_penetration:F6}"));
				}
			}
			break;

		case EProbeMode.TransformedShape:
			{
				// Create box
				const float fraction = 0.2f;
				RVec3 center = start + fraction * direction;
				Vec3 half_extent = 0.5f * mShapeScale;
				AABox box = new AABox(center - half_extent, center + half_extent);

				// Get shapes
				AllHitCollisionCollector<TransformedShape, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<TransformedShape, CollisionCollectorTraitsCollideShape>();
				mPhysicsSystem.GetNarrowPhaseQuery().CollectTransformedShapes(box, collector);

				// Draw results
				foreach (TransformedShape ts in collector.mHits)
					mDebugRenderer.DrawWireBox(RMat44.sRotationTranslation(ts.mShapeRotation, ts.mShapePositionCOM) * Mat44.sScale(ts.GetShapeScale()), ts.mShape.GetLocalBounds(), Color.sYellow);

				// Draw test location
				mDebugRenderer.DrawWireBox(box, !(collector.mHits.Count == 0)? Color.sGreen : Color.sRed);
			}
			break;

		case EProbeMode.GetTriangles:
			{
				// Create box
				const float fraction = 0.2f;
				RVec3 center = start + fraction * direction;
				Vec3 half_extent = 2.0f * mShapeScale;
				AABox box = new AABox(center - half_extent, center + half_extent);

				// Get shapes
				AllHitCollisionCollector<TransformedShape, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<TransformedShape, CollisionCollectorTraitsCollideShape>();
				mPhysicsSystem.GetNarrowPhaseQuery().CollectTransformedShapes(box, collector);

				// Hoisted out of the loop over shapes: a stackalloc inside a loop grows the stack on every iteration
				const int cMaxTriangles = 32;
				Span<Float3> vertices = stackalloc Float3[cMaxTriangles * 3];
				PhysicsMaterial[] materials = new PhysicsMaterial[cMaxTriangles];

				// Loop over shapes
				had_hit = false;
				foreach (TransformedShape ts in collector.mHits)
				{
					// Start iterating triangles
					Shape.GetTrianglesContext ctx = new Shape.GetTrianglesContext();
					ts.GetTrianglesStart(ctx, box, base_offset);
					for (;;)
					{
						// Fetch next triangles
						int count = ts.GetTrianglesNext(ctx, cMaxTriangles, vertices, materials);
						if (count == 0)
							break;

						// Draw triangles
						int m = 0;
						for (int v = 0, v_end = 3 * count; v < v_end; v += 3, ++m)
						{
							RVec3 v1 = base_offset + new Vec3(vertices[v]), v2 = base_offset + new Vec3(vertices[v + 1]), v3 = base_offset + new Vec3(vertices[v + 2]);
							RVec3 triangle_center = (v1 + v2 + v3) / 3.0f;
							Vec3 triangle_normal = ((Vec3)(v2 - v1)).Cross((Vec3)(v3 - v1)).Normalized();
							mDebugRenderer.DrawWireTriangle(v1, v2, v3, materials[m].GetDebugColor());
							mDebugRenderer.DrawArrow(triangle_center, triangle_center + triangle_normal, Color.sGreen, 0.01f);
						}

						had_hit = true;
					}
				}

				// Draw test location
				mDebugRenderer.DrawWireBox(box, had_hit? Color.sGreen : Color.sRed);
			}
			break;

		case EProbeMode.BroadPhaseRay:
			{
				// Create ray
				RayCast ray = new RayCast { mOrigin = (Vec3)start, mDirection = direction };

				// Cast ray
				AllHitCollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastRay> collector = new AllHitCollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastRay>();
				mPhysicsSystem.GetBroadPhaseQuery().CastRay(ray, collector);
				collector.Sort();

				had_hit = !(collector.mHits.Count == 0);
				if (had_hit)
				{
					// Draw results
					RVec3 prev_position = start;
					bool c = false;
					foreach (BroadPhaseCastResult hit in collector.mHits)
					{
						// Draw line
						RVec3 position = start + hit.mFraction * direction;
						Color cast_color = c? Color.sGrey : Color.sWhite;
						mDebugRenderer.DrawLine(prev_position, position, cast_color);
						mDebugRenderer.DrawMarker(position, cast_color, 0.1f);
						c = !c;
						prev_position = position;

						using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterface(), hit.mBodyID);
						if (@lock.Succeeded())
						{
							Body hit_body = @lock.GetBody();

							// Draw bounding box
							Color color = hit_body.IsDynamic()? Color.sYellow : Color.sOrange;
							mDebugRenderer.DrawWireBox(hit_body.GetCenterOfMassTransform(), hit_body.GetShape().GetLocalBounds(), color);
						}
					}

					// Draw remainder of line
					mDebugRenderer.DrawLine(start + collector.mHits[^1].mFraction * direction, start + direction, Color.sRed);
				}
				else
				{
					// Draw 'miss'
					mDebugRenderer.DrawLine(start, start + direction, Color.sRed);
					mDebugRenderer.DrawMarker(start + direction, Color.sRed, 0.1f);
				}
			}
			break;

		case EProbeMode.BroadPhaseBox:
			{
				// Create box
				const float fraction = 0.2f;
				RVec3 center = start + fraction * direction;
				Vec3 half_extent = 2.0f * mShapeScale;
				AABox box = new AABox(center - half_extent, center + half_extent);

				// Collide box
				AllHitCollisionCollector<BodyID, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<BodyID, CollisionCollectorTraitsCollideShape>();
				mPhysicsSystem.GetBroadPhaseQuery().CollideAABox(box, collector);

				had_hit = !(collector.mHits.Count == 0);
				if (had_hit)
				{
					// Draw results
					foreach (BodyID hit in collector.mHits)
					{
						using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterface(), hit);
						if (@lock.Succeeded())
						{
							Body hit_body = @lock.GetBody();

							// Draw bounding box
							Color color = hit_body.IsDynamic()? Color.sYellow : Color.sOrange;
							mDebugRenderer.DrawWireBox(hit_body.GetCenterOfMassTransform(), hit_body.GetShape().GetLocalBounds(), color);
						}
					}
				}

				// Draw test location
				mDebugRenderer.DrawWireBox(box, had_hit? Color.sGreen : Color.sRed);
			}
			break;

		case EProbeMode.BroadPhaseSphere:
			{
				// Create sphere
				const float fraction = 0.2f;
				float radius = mShapeScale.Length() * 2.0f;
				Vec3 point = start + fraction * direction;

				// Collide sphere
				AllHitCollisionCollector<BodyID, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<BodyID, CollisionCollectorTraitsCollideShape>();
				mPhysicsSystem.GetBroadPhaseQuery().CollideSphere(point, radius, collector);

				had_hit = !(collector.mHits.Count == 0);
				if (had_hit)
				{
					// Draw results
					foreach (BodyID hit in collector.mHits)
					{
						using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterface(), hit);
						if (@lock.Succeeded())
						{
							Body hit_body = @lock.GetBody();

							// Draw bounding box
							Color color = hit_body.IsDynamic()? Color.sYellow : Color.sOrange;
							mDebugRenderer.DrawWireBox(hit_body.GetCenterOfMassTransform(), hit_body.GetShape().GetLocalBounds(), color);
						}
					}
				}

				// Draw test location
				mDebugRenderer.DrawWireSphere((RVec3)point, radius, had_hit? Color.sGreen : Color.sRed);
			}
			break;

		case EProbeMode.BroadPhasePoint:
			{
				// Create point
				const float fraction = 0.1f;
				Vec3 point = start + fraction * direction;

				// Collide point
				AllHitCollisionCollector<BodyID, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<BodyID, CollisionCollectorTraitsCollideShape>();
				mPhysicsSystem.GetBroadPhaseQuery().CollidePoint(point, collector);

				had_hit = !(collector.mHits.Count == 0);
				if (had_hit)
				{
					// Draw results
					foreach (BodyID hit in collector.mHits)
					{
						using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterface(), hit);
						if (@lock.Succeeded())
						{
							Body hit_body = @lock.GetBody();

							// Draw bounding box
							Color color = hit_body.IsDynamic()? Color.sYellow : Color.sOrange;
							mDebugRenderer.DrawWireBox(hit_body.GetCenterOfMassTransform(), hit_body.GetShape().GetLocalBounds(), color);
						}
					}
				}

				// Draw test location
				mDebugRenderer.DrawMarker((RVec3)point, had_hit? Color.sGreen : Color.sRed, 0.1f);
			}
			break;

		case EProbeMode.BroadPhaseOrientedBox:
			{
				// Create box
				const float fraction = 0.2f;
				Vec3 center = start + fraction * direction;
				Vec3 half_extent = 2.0f * mShapeScale;
				OrientedBox box = new OrientedBox(Mat44.sRotationTranslation(Quat.sRotation(Vec3.sAxisZ(), 0.2f * JPH_PI) * Quat.sRotation(Vec3.sAxisX(), 0.1f * JPH_PI), center), half_extent);

				// Collide box
				AllHitCollisionCollector<BodyID, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<BodyID, CollisionCollectorTraitsCollideShape>();
				mPhysicsSystem.GetBroadPhaseQuery().CollideOrientedBox(box, collector);

				had_hit = !(collector.mHits.Count == 0);
				if (had_hit)
				{
					// Draw results
					foreach (BodyID hit in collector.mHits)
					{
						using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterface(), hit);
						if (@lock.Succeeded())
						{
							Body hit_body = @lock.GetBody();

							// Draw bounding box
							Color color = hit_body.IsDynamic()? Color.sYellow : Color.sOrange;
							mDebugRenderer.DrawWireBox(hit_body.GetCenterOfMassTransform(), hit_body.GetShape().GetLocalBounds(), color);
						}
					}
				}

				// Draw test location
				mDebugRenderer.DrawWireBox(box, had_hit? Color.sGreen : Color.sRed);
			}
			break;

		case EProbeMode.BroadPhaseCastBox:
			{
				// Create box
				Vec3 half_extent = 2.0f * mShapeScale;
				AABox box = new AABox(start - half_extent, start + half_extent);
				AABoxCast box_cast = new AABoxCast { mBox = box, mDirection = direction };

				// Cast box
				AllHitCollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastShape> collector = new AllHitCollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastShape>();
				mPhysicsSystem.GetBroadPhaseQuery().CastAABox(box_cast, collector);
				collector.Sort();

				had_hit = !(collector.mHits.Count == 0);
				if (had_hit)
				{
					// Draw results
					RVec3 prev_position = start;
					bool c = false;
					foreach (BroadPhaseCastResult hit in collector.mHits)
					{
						// Draw line
						RVec3 position = start + hit.mFraction * direction;
						Color cast_color = c? Color.sGrey : Color.sWhite;
						mDebugRenderer.DrawLine(prev_position, position, cast_color);
						mDebugRenderer.DrawWireBox(RMat44.sTranslation(position), new AABox(-half_extent, half_extent), cast_color);
						c = !c;
						prev_position = position;

						using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterface(), hit.mBodyID);
						if (@lock.Succeeded())
						{
							Body hit_body = @lock.GetBody();

							// Draw bounding box
							Color color = hit_body.IsDynamic()? Color.sYellow : Color.sOrange;
							mDebugRenderer.DrawWireBox(hit_body.GetCenterOfMassTransform(), hit_body.GetShape().GetLocalBounds(), color);
						}
					}

					// Draw remainder of line
					mDebugRenderer.DrawLine(start + collector.mHits[^1].mFraction * direction, start + direction, Color.sRed);
				}
				else
				{
					// Draw 'miss'
					mDebugRenderer.DrawLine(start, start + direction, Color.sRed);
					mDebugRenderer.DrawWireBox(RMat44.sTranslation(start + direction), new AABox(-half_extent, half_extent), Color.sRed);
				}
			}
			break;
		}

		return had_hit;
	}

	// Shooting an object
	private Shape CreateShootObjectShape()
	{
		// Get the scale
		Vec3 scale = mShootObjectScaleShape? mShootObjectShapeScale : Vec3.sOne();

		// Make it minimally -0.1 or 0.1 depending on the sign
		Vec3 clamped_value = Vec3.sSelect(Vec3.sReplicate(-0.1f), Vec3.sReplicate(0.1f), Vec3.sGreaterOrEqual(scale, Vec3.sZero()));
		scale = Vec3.sSelect(scale, clamped_value, Vec3.sLess(scale.Abs(), Vec3.sReplicate(0.1f)));

		Shape shape = null;

		switch (mShootObjectShape)
		{
		case EShootObjectShape.Sphere:
			scale = scale.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_X); // Only uniform scale supported
			shape = new SphereShape(GetWorldScale());
			break;

		case EShootObjectShape.ConvexHull:
			{
				List<Vec3> vertices = [
					new Vec3(-0.044661f, 0.001230f, 0.003877f),
					new Vec3(-0.024743f, -0.042562f, 0.003877f),
					new Vec3(-0.012336f, -0.021073f, 0.048484f),
					new Vec3(0.016066f, 0.028121f, -0.049904f),
					new Vec3(-0.023734f, 0.043275f, -0.024153f),
					new Vec3(0.020812f, 0.036341f, -0.019530f),
					new Vec3(0.012495f, 0.021936f, 0.045288f),
					new Vec3(0.026750f, 0.001230f, 0.049273f),
					new Vec3(0.045495f, 0.001230f, -0.022077f),
					new Vec3(0.022193f, -0.036274f, -0.021126f),
					new Vec3(0.022781f, -0.037291f, 0.029558f),
					new Vec3(0.014691f, -0.023280f, 0.052897f),
					new Vec3(-0.012187f, -0.020815f, -0.040214f),
					new Vec3(0.000541f, 0.001230f, -0.056224f),
					new Vec3(-0.039882f, 0.001230f, -0.019461f),
					new Vec3(0.000541f, 0.001230f, 0.056022f),
					new Vec3(-0.020614f, -0.035411f, -0.020551f),
					new Vec3(-0.019485f, 0.035916f, 0.027001f),
					new Vec3(-0.023968f, 0.043680f, 0.003877f),
					new Vec3(-0.020051f, 0.001230f, 0.039543f),
					new Vec3(0.026213f, 0.001230f, -0.040589f),
					new Vec3(-0.010797f, 0.020868f, 0.043152f),
					new Vec3(-0.012378f, 0.023607f, -0.040876f)
				];

				// This shape was created at 0.2 world scale, rescale it to the current world scale
				float vert_scale = GetWorldScale() / 0.2f;
				foreach (ref Vec3 v in CollectionsMarshal.AsSpan(vertices))
					v *= vert_scale;

				shape = new ConvexHullShapeSettings(vertices).Create().Get();
			}
			break;

		case EShootObjectShape.ThinBar:
			shape = new BoxShapeSettings(new Vec3(0.05f, 0.8f, 0.03f), 0.015f).Create().Get();
			break;

		case EShootObjectShape.SoftBodyCube:
			JPH.Assert(false);
			break;
		}

		// Scale shape if needed
		if (scale != Vec3.sOne())
			shape = new ScaledShape(shape, scale);

		return shape;
	}

	private void ShootObject()
	{
		if (mShootObjectShape != EShootObjectShape.SoftBodyCube)
		{
			// Configure body
			BodyCreationSettings creation_settings = new BodyCreationSettings(CreateShootObjectShape(), GetCamera().mPos, Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
			creation_settings.mMotionQuality = mShootObjectMotionQuality;
			creation_settings.mFriction = mShootObjectFriction;
			creation_settings.mRestitution = mShootObjectRestitution;
			creation_settings.mLinearVelocity = mShootObjectVelocity * GetCamera().mForward;

			// Create body
			mPhysicsSystem.GetBodyInterface().CreateAndAddBody(creation_settings, EActivation.Activate);
		}
		else
		{
			SoftBodySharedSettings shared_settings = SoftBodySharedSettings.sCreateCube(5, 0.5f * GetWorldScale());
			foreach (ref SoftBodySharedSettings.Vertex v in CollectionsMarshal.AsSpan(shared_settings.mVertices))
			{
				v.mInvMass = 0.025f;
				(mShootObjectVelocity * GetCamera().mForward).StoreFloat3(out v.mVelocity);
			}

			// Confgure soft body
			SoftBodyCreationSettings creation_settings = new SoftBodyCreationSettings(shared_settings, GetCamera().mPos, Quat.sIdentity(), Layers.MOVING);
			creation_settings.mFriction = mShootObjectFriction;
			creation_settings.mRestitution = mShootObjectRestitution;

			// Create body
			mPhysicsSystem.GetBodyInterface().CreateAndAddSoftBody(creation_settings, EActivation.Activate);
		}
	}

	// Debug functionality: firing a ball, mouse dragging
	private void UpdateDebug(float inDeltaTime)
	{
		const float cDragRayLength = 40.0f;

		BodyInterface bi = mPhysicsSystem.GetBodyInterface();

		// Handle keyboard input for which simulation needs to be running
		if (mKeyboard.IsKeyPressedAndTriggered(EKey.B, mWasShootKeyPressed))
			ShootObject();

		// Allow the user to drag rigid/soft bodies around
		if (mDragConstraint == null && mDragVertexIndex == ~(uint)0)
		{
			// Not dragging yet
			RVec3 hit_position;
			if (CastProbe(cDragRayLength, out mDragFraction, out hit_position, out mDragBody))
			{
				// If key is pressed create constraint to start dragging
				if (mKeyboard.IsKeyPressed(EKey.Space))
				{
					// Target body must be dynamic
					using var @lock = new BodyLockWrite(mPhysicsSystem.GetBodyLockInterface(), mDragBody);
					if (@lock.Succeeded())
					{
						Body drag_body = @lock.GetBody();
						if (drag_body.IsSoftBody())
						{
							SoftBodyMotionProperties mp = (SoftBodyMotionProperties)drag_body.GetMotionProperties();

							// Find closest vertex
							Vec3 local_hit_position = (Vec3)(drag_body.GetInverseCenterOfMassTransform() * hit_position);
							float closest_dist_sq = FLT_MAX;
							Span<SoftBodyVertex> vertices = CollectionsMarshal.AsSpan(mp.GetVertices());
							for (int vertex_index = 0; vertex_index < vertices.Length; ++vertex_index)
							{
								ref SoftBodyVertex v = ref vertices[vertex_index];
								float dist_sq = (v.mPosition - local_hit_position).LengthSq();
								if (dist_sq < closest_dist_sq)
								{
									closest_dist_sq = dist_sq;
									mDragVertexIndex = (uint)vertex_index; // uint(&v - mp->GetVertices().data())
								}
							}

							// Make the vertex kinematic
							ref SoftBodyVertex drag_vertex = ref mp.GetVertex(mDragVertexIndex);
							mDragVertexPreviousInvMass = drag_vertex.mInvMass;
							drag_vertex.mInvMass = 0.0f;
						}
						else if (drag_body.IsDynamic())
						{
							// Create constraint to drag body
							DistanceConstraintSettings settings = new DistanceConstraintSettings();
							settings.mPoint1 = settings.mPoint2 = hit_position;
							settings.mLimitsSpringSettings.mFrequency = 2.0f / GetWorldScale();
							settings.mLimitsSpringSettings.mDamping = 1.0f;

							// Construct fixed body for the mouse constraint
							// Note that we don't add it to the world since we don't want anything to collide with it, we just
							// need an anchor for a constraint
							Body drag_anchor = bi.CreateBody(new BodyCreationSettings(new SphereShape(0.01f), hit_position, Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING));
							mDragAnchor = drag_anchor;

							// Construct constraint that connects the drag anchor with the body that we want to drag
							mDragConstraint = settings.Create(drag_anchor, drag_body);
							mPhysicsSystem.AddConstraint(mDragConstraint);
						}
					}
				}
			}
		}
		else
		{
			if (!mKeyboard.IsKeyPressed(EKey.Space))
			{
				// If key released, destroy constraint
				if (mDragConstraint != null)
				{
					mPhysicsSystem.RemoveConstraint(mDragConstraint);
					mDragConstraint = null;
				}

				// Destroy drag anchor
				if (mDragAnchor != null)
				{
					bi.DestroyBody(mDragAnchor.GetID());
					mDragAnchor = null;
				}

				// Release dragged vertex
				if (mDragVertexIndex != ~(uint)0)
				{
					// Restore vertex mass
					using var @lock = new BodyLockWrite(mPhysicsSystem.GetBodyLockInterface(), mDragBody);
					if (@lock.Succeeded())
					{
						Body body = @lock.GetBody();
						JPH.Assert(body.IsSoftBody());
						SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();
						mp.GetVertex(mDragVertexIndex).mInvMass = mDragVertexPreviousInvMass;
					}
					mDragVertexIndex = ~(uint)0;
					mDragVertexPreviousInvMass = 0;
				}

				// Forget the drag body
				mDragBody = new BodyID();
			}
			else
			{
				// Else drag the body to the new position
				RVec3 new_pos = GetCamera().mPos + cDragRayLength * mDragFraction * GetCamera().mForward;

				switch (bi.GetBodyType(mDragBody))
				{
				case EBodyType.RigidBody:
					bi.SetPositionAndRotation(mDragAnchor.GetID(), new_pos, Quat.sIdentity(), EActivation.DontActivate);
					break;

				case EBodyType.SoftBody:
					{
						using var @lock = new BodyLockWrite(mPhysicsSystem.GetBodyLockInterface(), mDragBody);
						if (@lock.Succeeded())
						{
							Body body = @lock.GetBody();
							SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();
							ref SoftBodyVertex v = ref mp.GetVertex(mDragVertexIndex);
							v.mVelocity = body.GetRotation().Conjugated() * (Vec3)(new_pos - body.GetCenterOfMassTransform() * v.mPosition) / inDeltaTime;
						}
					}
					break;
				}

				// Activate other body
				bi.ActivateBody(mDragBody);
			}
		}
	}

	// Draw the state of the physics system
	private void DrawPhysics()
	{
	#if JPH_DEBUG_RENDERER
		mPhysicsSystem.DrawBodies(mBodyDrawSettings, mDebugRenderer);

		if (mDrawConstraints)
			mPhysicsSystem.DrawConstraints(mDebugRenderer);

		if (mDrawConstraintLimits)
			mPhysicsSystem.DrawConstraintLimits(mDebugRenderer);

		if (mDrawConstraintReferenceFrame)
			mPhysicsSystem.DrawConstraintReferenceFrame(mDebugRenderer);

		if (mDrawBroadPhaseBounds)
			mDebugRenderer.DrawWireBox(mPhysicsSystem.GetBroadPhaseQuery().GetBounds(), Color.sGreen);
	#endif // JPH_DEBUG_RENDERER

		mTest.DrawBodyLabels();

		// This map collects the shapes that we used this frame
		// PORT-TODO(type): pointer keyed map, see mShapeToGeometry
		Dictionary<Shape, DebugRenderer.Geometry> shape_to_geometry = new Dictionary<Shape, DebugRenderer.Geometry>(ReferenceEqualityComparer.Instance);

	#if JPH_DEBUG_RENDERER
		if (mDrawGetTriangles)
	#endif // JPH_DEBUG_RENDERER
		{
			// Hoisted out of the loops below: a stackalloc inside a loop grows the stack on every iteration
			const int cMaxTriangles = 1000;
			Span<Float3> vertices = stackalloc Float3[3 * cMaxTriangles];

			// Iterate through all active bodies
			BodyIDVector bodies = new BodyIDVector();
			mPhysicsSystem.GetBodies(bodies);
			BodyLockInterface bli = mPhysicsSystem.GetBodyLockInterface();
			foreach (BodyID b in bodies)
			{
				// Get the body
				using var @lock = new BodyLockRead(bli, b);
				if (@lock.SucceededAndIsInBroadPhase())
				{
					// Collect all leaf shapes for the body and their transforms
					Body body = @lock.GetBody();
					AllHitCollisionCollector<TransformedShape, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<TransformedShape, CollisionCollectorTraitsCollideShape>();
					body.GetTransformedShape().CollectTransformedShapes(body.GetWorldSpaceBounds(), collector);

					// Draw all leaf shapes
					foreach (TransformedShape transformed_shape in collector.mHits)
					{
						DebugRenderer.Geometry geometry = null;

						// Find geometry from previous frame
						if (mShapeToGeometry.TryGetValue(transformed_shape.mShape, out DebugRenderer.Geometry map_geometry))
							geometry = map_geometry;

						if (geometry == null)
						{
							// Find geometry from this frame
							if (shape_to_geometry.TryGetValue(transformed_shape.mShape, out map_geometry))
								geometry = map_geometry;
						}

						if (geometry == null)
						{
							// Geometry not cached
							List<DebugRenderer.Triangle> triangles = new List<DebugRenderer.Triangle>();

							// Start iterating all triangles of the shape
							Shape.GetTrianglesContext context = new Shape.GetTrianglesContext();
							transformed_shape.mShape.GetTrianglesStart(context, AABox.sBiggest(), Vec3.sZero(), Quat.sIdentity(), Vec3.sOne());
							for (;;)
							{
								// Get the next batch of vertices
								int triangle_count = transformed_shape.mShape.GetTrianglesNext(context, cMaxTriangles, vertices);
								if (triangle_count == 0)
									break;

								// Allocate space for triangles
								size_t output_index = (size_t)triangles.Count;
								triangles.Resize(triangles.Count + triangle_count);
								Span<DebugRenderer.Triangle> triangle_span = CollectionsMarshal.AsSpan(triangles).Slice((int)output_index); // DebugRenderer::Triangle *triangle = &triangles[output_index];

								// Convert to a renderable triangle
								int triangle_index = 0;
								for (int vertex = 0, vertex_max = 3 * triangle_count; vertex < vertex_max; vertex += 3, ++triangle_index)
								{
									ref DebugRenderer.Triangle triangle = ref triangle_span[triangle_index];

									// Get the vertices
									Vec3 v1 = new Vec3(vertices[vertex + 0]);
									Vec3 v2 = new Vec3(vertices[vertex + 1]);
									Vec3 v3 = new Vec3(vertices[vertex + 2]);

									// Calculate the normal
									Float3 normal;
									(v2 - v1).Cross(v3 - v1).NormalizedOr(Vec3.sZero()).StoreFloat3(out normal);

									v1.StoreFloat3(out triangle.mV[0].mPosition);
									triangle.mV[0].mNormal = normal;
									triangle.mV[0].mColor = Color.sWhite;
									triangle.mV[0].mUV = new Float2(0, 0);

									v2.StoreFloat3(out triangle.mV[1].mPosition);
									triangle.mV[1].mNormal = normal;
									triangle.mV[1].mColor = Color.sWhite;
									triangle.mV[1].mUV = new Float2(0, 0);

									v3.StoreFloat3(out triangle.mV[2].mPosition);
									triangle.mV[2].mNormal = normal;
									triangle.mV[2].mColor = Color.sWhite;
									triangle.mV[2].mUV = new Float2(0, 0);
								}
							}

							// Convert to geometry
							geometry = new DebugRenderer.Geometry(mDebugRenderer.CreateTriangleBatch(triangles), transformed_shape.mShape.GetLocalBounds());
						}

						// Ensure that we cache the geometry for next frame
						// Don't cache soft bodies as their shape changes every frame
						if (!body.IsSoftBody())
							shape_to_geometry[transformed_shape.mShape] = geometry;

						// Determine color
						Color color;
						switch (body.GetMotionType())
						{
						case EMotionType.Static:
							color = Color.sGrey;
							break;

						case EMotionType.Kinematic:
							color = Color.sGreen;
							break;

						case EMotionType.Dynamic:
							color = Color.sGetDistinctColor(body.GetID().GetIndex());
							break;

						default:
							JPH.Assert(false);
							color = Color.sBlack;
							break;
						}

						// Draw the geometry
						Vec3 scale = transformed_shape.GetShapeScale();
						bool inside_out = ScaleHelpers.IsInsideOut(scale);
						RMat44 matrix = transformed_shape.GetCenterOfMassTransform().PreScaled(scale);
						mDebugRenderer.DrawGeometry(matrix, color, geometry, inside_out? DebugRenderer.ECullMode.CullFrontFace : DebugRenderer.ECullMode.CullBackFace, DebugRenderer.ECastShadow.On, body.IsSensor()? DebugRenderer.EDrawMode.Wireframe : DebugRenderer.EDrawMode.Solid);
					}
				}
			}
		}

		// Replace the map with the newly created map so that shapes that we don't draw / were removed are released
		mShapeToGeometry = shape_to_geometry;
	}

	// Update the physics system with a fixed delta time
	private void StepPhysics(JobSystem inJobSystem)
	{
		float delta_time = 1.0f / mUpdateFrequency;

		{
			// Pre update
			Test.PreUpdateParams pre_update = new Test.PreUpdateParams();
			pre_update.mDeltaTime = delta_time;
			pre_update.mCameraState = GetCamera();
		#if JPH_DEBUG_RENDERER
			// PORT-TODO(type): the source stores the address of mPoseDrawSettings, a pointer to a struct field; this copies the settings for the step
			pre_update.mPoseDrawSettings = mPoseDrawSettings;
		#endif // JPH_DEBUG_RENDERER
			mTest.PrePhysicsUpdate(pre_update);
		}

		// Remember start time
		// PORT-TODO(type): std::chrono has no type map entry; a time point is a Stopwatch timestamp and chrono::microseconds is a long count of microseconds
		long clock_start = System.Diagnostics.Stopwatch.GetTimestamp();

		// Step the world (with fixed frequency)
		mPhysicsSystem.Update(delta_time, mCollisionSteps, mTempAllocator, inJobSystem);
		JPH.Assert(((TempAllocatorImpl)mTempAllocator).IsEmpty());

		// Accumulate time
		long clock_end = System.Diagnostics.Stopwatch.GetTimestamp();
		long duration = (long)System.Diagnostics.Stopwatch.GetElapsedTime(clock_start, clock_end).TotalMicroseconds;
		mTotalTime += duration;
		mStepNumber++;

		// Print timing information
		const uint cNumSteps = 60;
		if (mStepNumber % cNumSteps == 0)
		{
			Trace($"Timing: {mStepNumber / cNumSteps}, {(ulong)mTotalTime / cNumSteps}");
			mTotalTime = 0;
		}



		{
			// Post update
			mTest.PostPhysicsUpdate(delta_time);
		}
	}

	// Save state of simulation
	private void SaveState(StateRecorderImpl inStream)
	{
		mTest.SaveState(inStream);

		if (mContactListener != null)
			mContactListener.SaveState(inStream);

		mPhysicsSystem.SaveState(inStream);
	}

	// Restore state of simulation
	private void RestoreState(StateRecorderImpl inStream)
	{
		inStream.Rewind();

		// Restore the state of the test first, this is needed because the test can make changes to
		// the state of bodies that is not tracked by the PhysicsSystem::SaveState.
		// E.g. in the ChangeShapeTest the shape is restored here, which needs to be done first
		// because changing the shape changes Body::mPosition when the center of mass changes.
		mTest.RestoreState(inStream);

		if (mContactListener != null)
			mContactListener.RestoreState(inStream);

		if (!mPhysicsSystem.RestoreState(inStream))
			FatalError("Failed to restore physics state");
	}

	// Compare current physics state with inExpectedState
	private void ValidateState(StateRecorderImpl inExpectedState)
	{
		// Save state
		StateRecorderImpl current_state = new StateRecorderImpl();
		SaveState(current_state);

		// Compare state with expected state
		if (!current_state.IsEqual(inExpectedState))
		{
			// Mark this stream to break whenever it detects a memory change during reading
			inExpectedState.SetValidating(true);

			// Restore state. Anything that changes indicates a problem with the deterministic simulation.
			RestoreState(inExpectedState);

			// Turn change detection off again
			inExpectedState.SetValidating(false);
		}
	}

	// Global settings
	private int						mMaxConcurrentJobs = Environment.ProcessorCount;		// How many jobs to run in parallel
	private float					mUpdateFrequency = 60.0f;									// Physics update frequency, measured in Hz (cycles per second)
	private int						mCollisionSteps = 1;										// How many collision detection steps per physics update
	private TempAllocator			mTempAllocator = null;										// Allocator for temporary allocations
	private JobSystem				mJobSystem = null;											// The job system that runs physics jobs
	private JobSystem				mJobSystemValidating = null;								// The job system to use when validating determinism
	private ComputeSystem			mComputeSystem = null;										// The compute system to use for compute jobs
	private ComputeQueue			mComputeQueue = null;										// The compute queue to use for compute jobs
	private BPLayerInterfaceImpl	mBroadPhaseLayerInterface = new BPLayerInterfaceImpl();	// The broadphase layer interface that maps object layers to broadphase layers
	private ObjectVsBroadPhaseLayerFilterImpl mObjectVsBroadPhaseLayerFilter = new ObjectVsBroadPhaseLayerFilterImpl();	// Class that filters object vs broadphase layers
	private ObjectLayerPairFilterImpl mObjectVsObjectLayerFilter = new ObjectLayerPairFilterImpl();	// Class that filters object vs object layers
	private PhysicsSystem			mPhysicsSystem = null;										// The physics system that simulates the world
	private ContactListenerImpl		mContactListener = null;									// Contact listener implementation
	private PhysicsSettings			mPhysicsSettings = new PhysicsSettings();					// Main physics simulation settings

	// Drawing settings
#if JPH_DEBUG_RENDERER
	private bool					mDrawGetTriangles = false;									// Draw all shapes using Shape::GetTrianglesStart/Next
	private bool					mDrawConstraints = false;									// If the constraints should be drawn
	private bool					mDrawConstraintLimits = false;								// If the constraint limits should be drawn
	private bool					mDrawConstraintReferenceFrame = false;						// If the constraint reference frames should be drawn
	private bool					mDrawBroadPhaseBounds = false;								// If the bounds of the broadphase should be drawn
	private BodyManager.DrawSettings mBodyDrawSettings = new BodyManager.DrawSettings();		// Settings for how to draw bodies from the body manager
	private SkeletonPose.DrawSettings mPoseDrawSettings = new SkeletonPose.DrawSettings();	// Settings for drawing skeletal poses
#endif // JPH_DEBUG_RENDERER

	// Drawing using GetTriangles interface
	// using ShapeToGeometryMap = UnorderedMap<RefConst<Shape>, DebugRenderer::GeometryRef>;
	// PORT-TODO(type): the map is keyed by a Shape reference, which the source hashes by address; a Dictionary with ReferenceEqualityComparer replaces UnorderedMap
	private Dictionary<Shape, DebugRenderer.Geometry> mShapeToGeometry = new Dictionary<Shape, DebugRenderer.Geometry>(ReferenceEqualityComparer.Instance);

	// The test to run
	private System.Type				mTestClass = null;											// RTTI information for the test we're currently running
	private Test					mTest = null;												// The test we're currently running
	private UITextButton			mTestSettingsButton = null;									// Button that activates the menu that the test uses to configure additional settings
	private int						mShowDescription = 0;										// If > 0, render the description of the test

	// Automatic cycling through tests
	private bool					mIsRunningAllTests = false;									// If the user selected the 'Run All Tests' option
	private float					mTestTimeLeft = -1.0f;										// How many seconds the test is still supposed to run
	private bool					mExitAfterRunningTests = false;								// When true, the application will quit when mTestsToRun becomes empty

	// Test settings
	private bool					mInstallContactListener = false;							// When true, the contact listener is installed the next time the test is reset

	// State recording and determinism checks
	private bool					mRecordState = false;										// When true, the state of the physics system is recorded in mPlaybackFrames every physics update
	private bool					mCheckDeterminism = false;									// When true, the physics state is rolled back after every update and run again to verify that the state is the same
	private struct PlayBackFrame
	{
		public StateRecorderImpl	mInputState = new StateRecorderImpl();						// State of the player inputs at the beginning of the step
		public StateRecorderImpl	mState = new StateRecorderImpl();							// Main simulation state

		public PlayBackFrame() { }
	};
	private List<PlayBackFrame>		mPlaybackFrames = new List<PlayBackFrame>();				// A list of recorded world states, one per physics simulation step
	private enum EPlaybackMode
	{
		Rewind,
		StepBack,
		Stop,
		StepForward,
		FastForward,
		Play
	};
	private EPlaybackMode			mPlaybackMode = EPlaybackMode.Play;						// Current playback state. Indicates if we're playing or scrubbing back/forward.
	private int						mCurrentPlaybackFrame = -1;									// Current playback frame

	// Which mode the probe is operating in.
	private enum EProbeMode
	{
		Pick,
		Ray,
		RayCollector,
		CollidePoint,
		CollideShape,
		CollideShapeWithInternalEdgeRemoval,
		CastShape,
		CollideSoftBody,
		TransformedShape,
		GetTriangles,
		BroadPhaseRay,
		BroadPhaseBox,
		BroadPhaseSphere,
		BroadPhasePoint,
		BroadPhaseOrientedBox,
		BroadPhaseCastBox,
	};

	// Which probe shape to use.
	private enum EProbeShape
	{
		Sphere,
		Box,
		ConvexHull,
		Capsule,
		TaperedCapsule,
		Cylinder,
		Triangle,
		RotatedTranslated,
		StaticCompound,
		StaticCompound2,
		MutableCompound,
		Mesh,
	};

	// Probe settings
	private EProbeMode				mProbeMode = EProbeMode.Pick;								// Mouse probe mode. Determines what happens under the crosshair.
	private EProbeShape				mProbeShape = EProbeShape.Sphere;							// Shape to use for the mouse probe.
	private bool					mScaleShape = false;										// If the shape is scaled or not. When true mShapeScale is taken into account.
	private Vec3					mShapeScale = Vec3.sOne();									// Scale in local space for the probe shape.
	private EBackFaceMode			mBackFaceModeTriangles = EBackFaceMode.CollideWithBackFaces; // How to handle back facing triangles when doing a collision probe check.
	private EBackFaceMode			mBackFaceModeConvex = EBackFaceMode.CollideWithBackFaces;	// How to handle back facing convex shapes when doing a collision probe check.
	private EActiveEdgeMode			mActiveEdgeMode = EActiveEdgeMode.CollideOnlyWithActive;	// How to handle active edges when doing a collision probe check.
	private ECollectFacesMode		mCollectFacesMode = ECollectFacesMode.NoFaces;				// If we should collect colliding faces
	private float					mMaxSeparationDistance = 0.0f;								// Max separation distance for collide shape test
	private float					mExtraConvexRadius = 0.0f;									// Extra convex radius for the cast shape test
	private bool					mTreatConvexAsSolid = true;									// For ray casts if the shape should be treated as solid or if the ray should only collide with the surface
	private bool					mReturnDeepestPoint = true;									// For shape casts, when true this will return the deepest point
	private bool					mUseShrunkenShapeAndConvexRadius = false;					// Shrink then expand the shape by the convex radius
	private bool					mDrawSupportingFace = false;								// Draw the result of GetSupportingFace
	private int						mMaxHits = 10;												// The maximum number of hits to request for a collision probe.
	private bool					mClosestHitPerBody = false;									// If we are only interested in the closest hit for every body

	// Which object to shoot
	private enum EShootObjectShape
	{
		Sphere,
		ConvexHull,
		ThinBar,
		SoftBodyCube,
	};

	// Shoot object settings
	private EShootObjectShape		mShootObjectShape = EShootObjectShape.Sphere;				// Type of object to shoot
	private float					mShootObjectVelocity = 20.0f;								// Speed at which objects are ejected
	private EMotionQuality			mShootObjectMotionQuality = EMotionQuality.Discrete;		// Motion quality for the object that we're shooting
	private float					mShootObjectFriction = 0.2f;								// Friction for the object that is shot
	private float					mShootObjectRestitution = 0.0f;								// Restitution for the object that is shot
	private bool					mShootObjectScaleShape = false;								// If the shape should be scaled
	private Vec3					mShootObjectShapeScale = Vec3.sOne();						// Scale of the object to shoot
	private bool					mWasShootKeyPressed = false;								// Remembers if the shoot key was pressed last frame

	// Mouse dragging
	private Body					mDragAnchor = null;											// Rigid bodies only: A anchor point for the distance constraint. Corresponds to the current crosshair position.
	private BodyID					mDragBody = new BodyID();									// The body ID of the body that the user is currently dragging.
	private Constraint				mDragConstraint;											// Rigid bodies only: The distance constraint that connects the body to be dragged and the anchor point.
	private uint					mDragVertexIndex = ~(uint)0;								// Soft bodies only: The vertex index of the body that the user is currently dragging.
	private float					mDragVertexPreviousInvMass = 0.0f;							// Soft bodies only: The inverse mass of the vertex that the user is currently dragging.
	private float					mDragFraction;												// Fraction along cDragRayLength (see cpp) where the hit occurred. This will be combined with the crosshair position to get a 3d anchor point.

	// Timing
	private uint					mStepNumber = 0;											// Which step number we're accumulating
	// PORT-TODO(type): chrono::microseconds has no type map entry; kept as a long count of microseconds
	private long					mTotalTime = 0;												// How many nano seconds we spent simulating
}

// PORT-TODO(macro): ENTRY_POINT(SamplesApp, RegisterCustomMemoryHook) is the program's Main, designed by hand; the brief gives no design
