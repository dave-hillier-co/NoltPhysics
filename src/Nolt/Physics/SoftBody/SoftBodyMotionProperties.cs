// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// This class contains the runtime information of a soft body.
/// </summary>
//
// Based on: XPBD, Extended Position Based Dynamics, Matthias Muller, Ten Minute Physics
// See: https://matthias-research.github.io/pages/tenMinutePhysics/09-xpbd.pdf
public class SoftBodyMotionProperties : MotionProperties
{
	// using Vertex = SoftBodyVertex;
	// using Edge = SoftBodySharedSettings::Edge;
	// using RodStretchShear = SoftBodySharedSettings::RodStretchShear;
	// using RodBendTwist = SoftBodySharedSettings::RodBendTwist;
	// using Face = SoftBodySharedSettings::Face;
	// using DihedralBend = SoftBodySharedSettings::DihedralBend;
	// using Volume = SoftBodySharedSettings::Volume;
	// using InvBind = SoftBodySharedSettings::InvBind;
	// using SkinWeight = SoftBodySharedSettings::SkinWeight;
	// using Skinned = SoftBodySharedSettings::Skinned;
	// using LRA = SoftBodySharedSettings::LRA;

	/// <summary>
	/// Initialize the soft body motion properties
	/// </summary>
	public void Initialize(in SoftBodyCreationSettings settings)
	{
		// Store settings
		_settings = settings.mSettings;
		_numIterations = settings.mNumIterations;
		_pressure = settings.mPressure;
		_updatePosition = settings.mUpdatePosition;
		_facesDoubleSided = settings.mFacesDoubleSided;
		SetVertexRadius(settings.mVertexRadius);

		// Initialize vertices
		_vertices.Resize(settings.mSettings.mVertices.Count);
		Mat44 rotation = settings.mMakeRotationIdentity ? Mat44.sRotation(settings.mRotation) : Mat44.sIdentity();
		for (size_t v = 0, s = (size_t)_vertices.Count; v < s; ++v)
		{
			ref readonly SoftBodySharedSettings.Vertex inVertex = ref CollectionsMarshal.AsSpan(settings.mSettings.mVertices)[(int)v];
			ref SoftBodyVertex outVertex = ref CollectionsMarshal.AsSpan(_vertices)[(int)v];
			outVertex.mPreviousPosition = outVertex.mPosition = rotation * new Vec3(inVertex.mPosition);
			outVertex.mVelocity = rotation.Multiply3x3(new Vec3(inVertex.mVelocity));
			outVertex.ResetCollision();
			outVertex.mInvMass = inVertex.mInvMass;
			_localBounds.Encapsulate(outVertex.mPosition);
		}

		// Initialize rods
		if (!(settings.mSettings.mRodStretchShearConstraints.Count == 0))
		{
			_rodStates.Resize(settings.mSettings.mRodStretchShearConstraints.Count);
			Quat rotationQ = rotation.GetQuaternion();
			for (size_t r = 0, s = (size_t)_rodStates.Count; r < s; ++r)
			{
				ref readonly SoftBodySharedSettings.RodStretchShear inRod = ref CollectionsMarshal.AsSpan(settings.mSettings.mRodStretchShearConstraints)[(int)r];
				ref RodState outRod = ref CollectionsMarshal.AsSpan(_rodStates)[(int)r];
				outRod.mRotation = rotationQ * inRod.mBishop;
				outRod.mAngularVelocity = Vec3.sZero();
			}
		}

		// Allocate space for skinned vertices
		if (!(settings.mSettings.mSkinnedConstraints.Count == 0))
			_skinState.Resize(_vertices.Count, new SkinState());

		// We don't know delta time yet, so we can't predict the bounds and use the local bounds as the predicted bounds
		_localPredictedBounds = _localBounds;

		CalculateMassAndInertia();
	}

	/// <summary>
	/// Get the shared settings of the soft body
	/// </summary>
	public SoftBodySharedSettings GetSettings() => _settings;

	/// <summary>
	/// Get the vertices of the soft body
	/// </summary>
	// public const List<SoftBodyVertex> GetVertices() const { return mVertices; }
	public List<SoftBodyVertex> GetVertices() => _vertices;

	/// <summary>
	/// Access an individual vertex
	/// </summary>
	// public ref readonly SoftBodyVertex GetVertex(uint inIndex) const { return mVertices[inIndex]; }
	public ref SoftBodyVertex GetVertex(uint index) => ref CollectionsMarshal.AsSpan(_vertices)[(int)index];

	/// <summary>
	/// Access to the state of rods
	/// </summary>
	public Quat GetRodRotation(uint index) => _rodStates[(int)index].mRotation;
	public Vec3 GetRodAngularVelocity(uint index) => _rodStates[(int)index].mAngularVelocity;

	/// <summary>
	/// Get the materials of the soft body
	/// </summary>
	public PhysicsMaterialList GetMaterials() => _settings.mMaterials;

	/// <summary>
	/// Get the faces of the soft body
	/// </summary>
	public List<SoftBodySharedSettings.Face> GetFaces() => _settings.mFaces;

	/// <summary>
	/// Access to an individual face
	/// </summary>
	public ref readonly SoftBodySharedSettings.Face GetFace(uint index) => ref CollectionsMarshal.AsSpan(_settings.mFaces)[(int)index];

	/// <summary>
	/// Get the number of solver iterations
	/// </summary>
	public uint32 GetNumIterations() => _numIterations;
	public void SetNumIterations(uint32 numIterations) => _numIterations = numIterations;

	/// <summary>
	/// Get the pressure of the soft body
	/// </summary>
	public float GetPressure() => _pressure;
	public void SetPressure(float pressure) => _pressure = pressure;

	/// <summary>
	/// Update the position of the body while simulating (set to false for something that is attached to the static world)
	/// </summary>
	public bool GetUpdatePosition() => _updatePosition;
	public void SetUpdatePosition(bool updatePosition) => _updatePosition = updatePosition;

	/// <summary>
	/// If the faces in this soft body should be treated as double sided for the purpose of collision detection (ray cast / collide shape / cast shape)
	/// </summary>
	public bool GetFacesDoubleSided() => _facesDoubleSided;
	public void SetFacesDoubleSided(bool doubleSided) => _facesDoubleSided = doubleSided;

	/// <summary>
	/// Global setting to turn on/off skin constraints
	/// </summary>
	public bool GetEnableSkinConstraints() => _enableSkinConstraints;
	public void SetEnableSkinConstraints(bool enableSkinConstraints) => _enableSkinConstraints = enableSkinConstraints;

	/// <summary>
	/// Multiplier applied to Skinned::mMaxDistance to allow tightening or loosening of the skin constraints. 0 to hard skin all vertices.
	/// </summary>
	public float GetSkinnedMaxDistanceMultiplier() => _skinnedMaxDistanceMultiplier;
	public void SetSkinnedMaxDistanceMultiplier(float skinnedMaxDistanceMultiplier) => _skinnedMaxDistanceMultiplier = skinnedMaxDistanceMultiplier;

	/// <summary>
	/// How big the particles are, can be used to push the vertices a little bit away from the surface of other bodies to prevent z-fighting
	/// </summary>
	public float GetVertexRadius() => _vertexRadius;
	public void SetVertexRadius(float vertexRadius) { JPH.Assert(vertexRadius >= 0.0f); _vertexRadius = vertexRadius; }

	/// <summary>
	/// Get local bounding box
	/// </summary>
	public ref readonly AABox GetLocalBounds() => ref _localBounds;

	/// <summary>
	/// Get the volume of the soft body. Note can become negative if the shape is inside out!
	/// </summary>
	public float GetVolume() => GetVolumeTimesSix() / 6.0f;

	/// <summary>
	/// Calculate the total mass and inertia of this body based on the current state of the vertices
	/// </summary>
	public void CalculateMassAndInertia()
	{
		MassProperties mp = new();

		foreach (ref readonly SoftBodyVertex v in CollectionsMarshal.AsSpan(_vertices))
			if (v.mInvMass > 0.0f)
			{
				Vec3 pos = v.mPosition;

				// Accumulate mass
				float mass = 1.0f / v.mInvMass;
				mp.mMass += mass;

				// Inertia tensor, diagonal
				// See equations https://en.wikipedia.org/wiki/Moment_of_inertia section 'Inertia Tensor'
				for (int i = 0; i < 3; ++i)
					mp.mInertia[(uint)i, (uint)i] += mass * (Square(pos[(uint)((i + 1) % 3)]) + Square(pos[(uint)((i + 2) % 3)]));

				// Inertia tensor off diagonal
				for (int i = 0; i < 3; ++i)
					for (int j = 0; j < 3; ++j)
						if (i != j)
							mp.mInertia[(uint)i, (uint)j] -= mass * pos[(uint)i] * pos[(uint)j];
			}
			else
			{
				// If one vertex is kinematic, the entire body will have infinite mass and inertia
				SetInverseMass(0.0f);
				SetInverseInertia(Vec3.sZero(), Quat.sIdentity());
				return;
			}

		SetMassProperties(EAllowedDOFs.All, mp);
	}

#if JPH_DEBUG_RENDERER
	/// <summary>
	/// Draw the state of a soft body
	/// </summary>
	public void DrawVertices(DebugRenderer renderer, RMat44Arg centerOfMassTransform)
	{
		foreach (ref readonly SoftBodyVertex v in CollectionsMarshal.AsSpan(_vertices))
			renderer.DrawMarker(centerOfMassTransform * v.mPosition, v.mInvMass > 0.0f ? Color.sGreen : Color.sRed, 0.05f);
	}

	public void DrawVertexVelocities(DebugRenderer renderer, RMat44Arg centerOfMassTransform)
	{
		foreach (ref readonly SoftBodyVertex v in CollectionsMarshal.AsSpan(_vertices))
			renderer.DrawArrow(centerOfMassTransform * v.mPosition, centerOfMassTransform * (v.mPosition + v.mVelocity), Color.sYellow, 0.01f);
	}

	public void DrawEdgeConstraints(DebugRenderer renderer, RMat44Arg centerOfMassTransform, ESoftBodyConstraintColor constraintColor)
	{
		DrawConstraints(constraintColor,
			(in SoftBodySharedSettings.UpdateGroup group) => {
				return group.mEdgeEndIndex;
			},
			(uint index, ColorArg color) => {
				ref readonly SoftBodySharedSettings.Edge e = ref CollectionsMarshal.AsSpan(_settings.mEdgeConstraints)[(int)index];
				renderer.DrawLine(centerOfMassTransform * _vertices[(int)e.mVertex[0]].mPosition, centerOfMassTransform * _vertices[(int)e.mVertex[1]].mPosition, color);
			},
			Color.sWhite);
	}

	public void DrawRods(DebugRenderer renderer, RMat44Arg centerOfMassTransform, ESoftBodyConstraintColor constraintColor)
	{
		DrawConstraints(constraintColor,
			(in SoftBodySharedSettings.UpdateGroup group) => {
				return group.mRodStretchShearEndIndex;
			},
			(uint index, ColorArg color) => {
				ref readonly SoftBodySharedSettings.RodStretchShear r = ref CollectionsMarshal.AsSpan(_settings.mRodStretchShearConstraints)[(int)index];
				renderer.DrawLine(centerOfMassTransform * _vertices[(int)r.mVertex[0]].mPosition, centerOfMassTransform * _vertices[(int)r.mVertex[1]].mPosition, color);
			},
			Color.sWhite);
	}

	public void DrawRodStates(DebugRenderer renderer, RMat44Arg centerOfMassTransform, ESoftBodyConstraintColor constraintColor)
	{
		DrawConstraints(constraintColor,
			(in SoftBodySharedSettings.UpdateGroup group) => {
				return group.mRodStretchShearEndIndex;
			},
			(uint index, ColorArg color) => {
				ref readonly RodState state = ref CollectionsMarshal.AsSpan(_rodStates)[(int)index];
				ref readonly SoftBodySharedSettings.RodStretchShear rod = ref CollectionsMarshal.AsSpan(_settings.mRodStretchShearConstraints)[(int)index];

				RVec3 x0 = centerOfMassTransform * _vertices[(int)rod.mVertex[0]].mPosition;
				RVec3 x1 = centerOfMassTransform * _vertices[(int)rod.mVertex[1]].mPosition;

				RMat44 rodCenter = centerOfMassTransform;
				rodCenter.SetTranslation(0.5f /* 0.5_r */ * (x0 + x1));
				renderer.DrawArrow(rodCenter.GetTranslation(), rodCenter.GetTranslation() + state.mAngularVelocity, color, 0.01f * rod.mLength);

				RMat44 rodFrame = rodCenter * RMat44.sRotation(state.mRotation);
				renderer.DrawCoordinateSystem(rodFrame, 0.3f * rod.mLength);
			},
			Color.sOrange);
	}

	public void DrawRodBendTwistConstraints(DebugRenderer renderer, RMat44Arg centerOfMassTransform, ESoftBodyConstraintColor constraintColor)
	{
		DrawConstraints(constraintColor,
			(in SoftBodySharedSettings.UpdateGroup group) => {
				return group.mRodBendTwistEndIndex;
			},
			(uint index, ColorArg color) => {
				uint r1 = _settings.mRodBendTwistConstraints[(int)index].mRod[0];
				uint r2 = _settings.mRodBendTwistConstraints[(int)index].mRod[1];
				ref readonly SoftBodySharedSettings.RodStretchShear rod1 = ref CollectionsMarshal.AsSpan(_settings.mRodStretchShearConstraints)[(int)r1];
				ref readonly SoftBodySharedSettings.RodStretchShear rod2 = ref CollectionsMarshal.AsSpan(_settings.mRodStretchShearConstraints)[(int)r2];

				RVec3 x0 = centerOfMassTransform * (0.4f * _vertices[(int)rod1.mVertex[0]].mPosition + 0.6f * _vertices[(int)rod1.mVertex[1]].mPosition);
				RVec3 x1 = centerOfMassTransform * (0.6f * _vertices[(int)rod2.mVertex[0]].mPosition + 0.4f * _vertices[(int)rod2.mVertex[1]].mPosition);

				renderer.DrawLine(x0, x1, color);
			},
			Color.sGreen);
	}

	public void DrawBendConstraints(DebugRenderer renderer, RMat44Arg centerOfMassTransform, ESoftBodyConstraintColor constraintColor)
	{
		DrawConstraints(constraintColor,
			(in SoftBodySharedSettings.UpdateGroup group) => {
				return group.mDihedralBendEndIndex;
			},
			(uint index, ColorArg color) => {
				ref readonly SoftBodySharedSettings.DihedralBend b = ref CollectionsMarshal.AsSpan(_settings.mDihedralBendConstraints)[(int)index];

				RVec3 x0 = centerOfMassTransform * _vertices[(int)b.mVertex[0]].mPosition;
				RVec3 x1 = centerOfMassTransform * _vertices[(int)b.mVertex[1]].mPosition;
				RVec3 x2 = centerOfMassTransform * _vertices[(int)b.mVertex[2]].mPosition;
				RVec3 x3 = centerOfMassTransform * _vertices[(int)b.mVertex[3]].mPosition;
				RVec3 cEdge = 0.5f /* 0.5_r */ * (x0 + x1);
				RVec3 c0 = (x0 + x1 + x2) / 3.0f /* 3.0_r */;
				RVec3 c1 = (x0 + x1 + x3) / 3.0f /* 3.0_r */;

				renderer.DrawArrow(0.9f /* 0.9_r */ * x0 + 0.1f /* 0.1_r */ * x1, 0.1f /* 0.1_r */ * x0 + 0.9f /* 0.9_r */ * x1, color, 0.01f);
				renderer.DrawLine(cEdge, 0.1f /* 0.1_r */ * cEdge + 0.9f /* 0.9_r */ * c0, color);
				renderer.DrawLine(cEdge, 0.1f /* 0.1_r */ * cEdge + 0.9f /* 0.9_r */ * c1, color);
			},
			Color.sGreen);
	}

	public void DrawVolumeConstraints(DebugRenderer renderer, RMat44Arg centerOfMassTransform, ESoftBodyConstraintColor constraintColor)
	{
		DrawConstraints(constraintColor,
			(in SoftBodySharedSettings.UpdateGroup group) => {
				return group.mVolumeEndIndex;
			},
			(uint index, ColorArg color) => {
				ref readonly SoftBodySharedSettings.Volume v = ref CollectionsMarshal.AsSpan(_settings.mVolumeConstraints)[(int)index];

				RVec3 x1 = centerOfMassTransform * _vertices[(int)v.mVertex[0]].mPosition;
				RVec3 x2 = centerOfMassTransform * _vertices[(int)v.mVertex[1]].mPosition;
				RVec3 x3 = centerOfMassTransform * _vertices[(int)v.mVertex[2]].mPosition;
				RVec3 x4 = centerOfMassTransform * _vertices[(int)v.mVertex[3]].mPosition;

				renderer.DrawTriangle(x1, x3, x2, color, DebugRenderer.ECastShadow.On);
				renderer.DrawTriangle(x2, x3, x4, color, DebugRenderer.ECastShadow.On);
				renderer.DrawTriangle(x1, x4, x3, color, DebugRenderer.ECastShadow.On);
				renderer.DrawTriangle(x1, x2, x4, color, DebugRenderer.ECastShadow.On);
			},
			Color.sYellow);
	}

	public void DrawSkinConstraints(DebugRenderer renderer, RMat44Arg centerOfMassTransform, ESoftBodyConstraintColor constraintColor)
	{
		DrawConstraints(constraintColor,
			(in SoftBodySharedSettings.UpdateGroup group) => {
				return group.mSkinnedEndIndex;
			},
			(uint index, ColorArg color) => {
				ref readonly SoftBodySharedSettings.Skinned s = ref CollectionsMarshal.AsSpan(_settings.mSkinnedConstraints)[(int)index];
				ref readonly SkinState skinState = ref CollectionsMarshal.AsSpan(_skinState)[(int)s.mVertex];
				renderer.DrawArrow(_skinStateTransform * skinState.mPosition, _skinStateTransform * (skinState.mPosition + 0.1f * skinState.mNormal), color, 0.01f);
				renderer.DrawLine(_skinStateTransform * skinState.mPosition, centerOfMassTransform * _vertices[(int)s.mVertex].mPosition, Color.sBlue);
			},
			Color.sOrange);
	}

	public void DrawLRAConstraints(DebugRenderer renderer, RMat44Arg centerOfMassTransform, ESoftBodyConstraintColor constraintColor)
	{
		DrawConstraints(constraintColor,
			(in SoftBodySharedSettings.UpdateGroup group) => {
				return group.mLRAEndIndex;
			},
			(uint index, ColorArg color) => {
				ref readonly SoftBodySharedSettings.LRA l = ref CollectionsMarshal.AsSpan(_settings.mLRAConstraints)[(int)index];
				renderer.DrawLine(centerOfMassTransform * _vertices[(int)l.mVertex[0]].mPosition, centerOfMassTransform * _vertices[(int)l.mVertex[1]].mPosition, color);
			},
			Color.sGrey);
	}

	public void DrawPredictedBounds(DebugRenderer renderer, RMat44Arg centerOfMassTransform)
	{
		renderer.DrawWireBox(centerOfMassTransform, _localPredictedBounds, Color.sRed);
	}
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// Saving state for replay
	/// </summary>
	public new void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		foreach (ref readonly SoftBodyVertex v in CollectionsMarshal.AsSpan(_vertices))
		{
			stream.Write(v.mPosition);
			stream.Write(v.mVelocity);
		}

		foreach (ref readonly RodState r in CollectionsMarshal.AsSpan(_rodStates))
		{
			stream.Write(r.mRotation);
			stream.Write(r.mAngularVelocity);
		}

		foreach (ref readonly SkinState s in CollectionsMarshal.AsSpan(_skinState))
		{
			stream.Write(s.mPreviousPosition);
			stream.Write(s.mPosition);
			stream.Write(s.mNormal);
		}

		stream.Write(_localBounds.mMin);
		stream.Write(_localBounds.mMax);
		stream.Write(_localPredictedBounds.mMin);
		stream.Write(_localPredictedBounds.mMax);
	}

	/// <summary>
	/// Restoring state for replay
	/// </summary>
	public new void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		foreach (ref SoftBodyVertex v in CollectionsMarshal.AsSpan(_vertices))
		{
			stream.Read(ref v.mPosition);
			stream.Read(ref v.mVelocity);
		}

		foreach (ref RodState r in CollectionsMarshal.AsSpan(_rodStates))
		{
			stream.Read(ref r.mRotation);
			stream.Read(ref r.mAngularVelocity);
		}

		foreach (ref SkinState s in CollectionsMarshal.AsSpan(_skinState))
		{
			stream.Read(ref s.mPreviousPosition);
			stream.Read(ref s.mPosition);
			stream.Read(ref s.mNormal);
		}

		stream.Read(ref _localBounds.mMin);
		stream.Read(ref _localBounds.mMax);
		stream.Read(ref _localPredictedBounds.mMin);
		stream.Read(ref _localPredictedBounds.mMax);
	}

	/// <summary>
	/// Skin vertices to supplied joints, information is used by the skinned constraints.
	/// @param inCenterOfMassTransform Value of Body::GetCenterOfMassTransform().
	/// @param inJointMatrices The joint matrices must be expressed relative to inCenterOfMassTransform.
	/// @param inNumJoints Indicates how large the inJointMatrices array is (used only for validating out of bounds).
	/// @param inHardSkinAll Can be used to position all vertices on the skinned vertices and can be used to hard reset the soft body.
	/// @param ioTempAllocator Allocator.
	/// </summary>
	public unsafe void SkinVertices(RMat44Arg centerOfMassTransform, ReadOnlySpan<Mat44> jointMatrices, bool hardSkinAll, TempAllocator tempAllocator)
	{
		// Calculate the skin matrices
		uint numSkinMatrices = (uint)_settings.mInvBindMatrices.Count;
		uint skinMatricesSize = numSkinMatrices * (uint)sizeof(Mat44);
		Mat44* skinMatrices = (Mat44*)tempAllocator.Allocate(skinMatricesSize);
		try
		{
			Mat44* skinMatricesEnd = skinMatrices + numSkinMatrices;
			ReadOnlySpan<SoftBodySharedSettings.InvBind> invBindMatrices = CollectionsMarshal.AsSpan(_settings.mInvBindMatrices);
			int invBindMatrix = 0;
			for (Mat44* s = skinMatrices; s < skinMatricesEnd; ++s, ++invBindMatrix)
			{
				JPH.Assert(invBindMatrices[invBindMatrix].mJointIndex < jointMatrices.Length);
				*s = jointMatrices[(int)invBindMatrices[invBindMatrix].mJointIndex] * invBindMatrices[invBindMatrix].mInvBind;
			}

			// Skin the vertices
			_skinStateTransform = centerOfMassTransform;
#if JPH_ENABLE_ASSERTS
			uint numVertices = (uint)_settings.mVertices.Count;
			JPH.Assert(_skinState.Count == numVertices);
#endif
			ReadOnlySpan<SoftBodySharedSettings.Vertex> inVertices = CollectionsMarshal.AsSpan(_settings.mVertices);
			foreach (ref readonly SoftBodySharedSettings.Skinned s in CollectionsMarshal.AsSpan(_settings.mSkinnedConstraints))
			{
				// Get bind pose
#if JPH_ENABLE_ASSERTS
				JPH.Assert(s.mVertex < numVertices);
#endif
				Vec3 bindPos = Vec3.sLoadFloat3Unsafe(inVertices[(int)s.mVertex].mPosition);

				// Skin vertex
				Vec3 pos = Vec3.sZero();
				foreach (SoftBodySharedSettings.SkinWeight w in s.mWeights)
				{
					// We assume that the first zero weight is the end of the list
					if (w.mWeight == 0.0f)
						break;

					JPH.Assert(w.mInvBindIndex < numSkinMatrices);
					pos += w.mWeight * (skinMatrices[w.mInvBindIndex] * bindPos);
				}
				ref SkinState skinState = ref CollectionsMarshal.AsSpan(_skinState)[(int)s.mVertex];
				skinState.mPreviousPosition = skinState.mPosition;
				skinState.mPosition = pos;
			}

			// Calculate the normals
			foreach (ref readonly SoftBodySharedSettings.Skinned s in CollectionsMarshal.AsSpan(_settings.mSkinnedConstraints))
			{
				Vec3 normal = Vec3.sZero();
				uint32 numFaces = s.mNormalInfo >> 24;
				if (numFaces > 0)
				{
					// Calculate normal
					ReadOnlySpan<uint32> fData = CollectionsMarshal.AsSpan(_settings._skinnedConstraintNormals);
					int f = (int)(s.mNormalInfo & 0xffffff);
					int fEnd = f + (int)numFaces;
					while (f < fEnd)
					{
						ref readonly SoftBodySharedSettings.Face face = ref CollectionsMarshal.AsSpan(_settings.mFaces)[(int)fData[f]];
						Vec3 v0 = _skinState[(int)face.mVertex[0]].mPosition;
						Vec3 v1 = _skinState[(int)face.mVertex[1]].mPosition;
						Vec3 v2 = _skinState[(int)face.mVertex[2]].mPosition;
						normal += (v1 - v0).Cross(v2 - v0).NormalizedOr(Vec3.sZero());
						++f;
					}
					normal = normal.NormalizedOr(Vec3.sZero());
				}
				CollectionsMarshal.AsSpan(_skinState)[(int)s.mVertex].mNormal = normal;
			}

			if (hardSkinAll)
			{
				// Hard skin all vertices and reset their velocities
				foreach (ref readonly SoftBodySharedSettings.Skinned s in CollectionsMarshal.AsSpan(_settings.mSkinnedConstraints))
				{
					ref SoftBodyVertex vertex = ref CollectionsMarshal.AsSpan(_vertices)[(int)s.mVertex];
					ref SkinState skinState = ref CollectionsMarshal.AsSpan(_skinState)[(int)s.mVertex];
					skinState.mPreviousPosition = skinState.mPosition;
					vertex.mPosition = skinState.mPosition;
					vertex.mVelocity = Vec3.sZero();
				}
			}
			else if (!_enableSkinConstraints)
			{
				// Hard skin only the kinematic vertices as we will not solve the skin constraints later
				foreach (ref readonly SoftBodySharedSettings.Skinned s in CollectionsMarshal.AsSpan(_settings.mSkinnedConstraints))
					if (s.mMaxDistance == 0.0f)
					{
						ref SoftBodyVertex vertex = ref CollectionsMarshal.AsSpan(_vertices)[(int)s.mVertex];
						vertex.mPosition = _skinState[(int)s.mVertex].mPosition;
					}
			}

			// Indicate that the previous positions are valid for the coming update
			_skinStatePreviousPositionValid = true;
		}
		finally
		{
			tempAllocator.Free(skinMatrices, skinMatricesSize);
		}
	}

	/// <summary>
	/// After calling SkinVertices, this gives access to the vertex positions and normals. This matrix takes the local space vertices to world space.
	/// </summary>
	public RMat44 GetSkinnedVertexTransform() => _skinStateTransform;

	/// <summary>
	/// Access to the previous skinned position. During the simulation the skin constraints move from this position to the 'current position'. One entry per simulated vertex.
	/// </summary>
	// The StridedPtr points into the storage of mSkinState, which is pinned only while inUse runs, so the StridedPtr must not be stored or used after inUse returns
	// and mSkinState must not grow inside inUse (the C++ returns the pointer; a managed list can move, so the pin has to cover the whole use)
	public unsafe void GetSkinnedVertexPreviousPositions(Action<StridedPtr<Vec3>> use)
	{
		fixed (SkinState* skinStateData = CollectionsMarshal.AsSpan(_skinState))
			use(new StridedPtr<Vec3>(&skinStateData->mPreviousPosition, sizeof(SkinState)));
	}

	/// <summary>
	/// Access to the current skinned position. One entry per simulated vertex.
	/// </summary>
	// The StridedPtr points into the storage of mSkinState, which is pinned only while inUse runs, so the StridedPtr must not be stored or used after inUse returns
	// and mSkinState must not grow inside inUse (the C++ returns the pointer; a managed list can move, so the pin has to cover the whole use)
	public unsafe void GetSkinnedVertexPositions(Action<StridedPtr<Vec3>> use)
	{
		fixed (SkinState* skinStateData = CollectionsMarshal.AsSpan(_skinState))
			use(new StridedPtr<Vec3>(&skinStateData->mPosition, sizeof(SkinState)));
	}

	/// <summary>
	/// Access to the current skinned normal. One entry per simulated vertex.
	/// </summary>
	// The StridedPtr points into the storage of mSkinState, which is pinned only while inUse runs, so the StridedPtr must not be stored or used after inUse returns
	// and mSkinState must not grow inside inUse (the C++ returns the pointer; a managed list can move, so the pin has to cover the whole use)
	public unsafe void GetSkinnedVertexNormals(Action<StridedPtr<Vec3>> use)
	{
		fixed (SkinState* skinStateData = CollectionsMarshal.AsSpan(_skinState))
			use(new StridedPtr<Vec3>(&skinStateData->mNormal, sizeof(SkinState)));
	}

	/// <summary>
	/// This function allows you to update the soft body immediately without going through the PhysicsSystem.
	/// This is useful if the soft body is teleported and needs to 'settle' or it can be used if a the soft body
	/// is not added to the PhysicsSystem and needs to be updated manually. One reason for not adding it to the
	/// PhysicsSystem is that you might want to update a soft body immediately after updating an animated object
	/// that has the soft body attached to it. If the soft body is added to the PhysicsSystem it will be updated
	/// by it, so calling this function will effectively update it twice. Note that when you use this function,
	/// only the current thread will be used, whereas if you update through the PhysicsSystem, multiple threads may
	/// be used.
	/// Note that this will bypass any sleep checks. Since the dynamic objects that the soft body touches
	/// will not move during this call, there can be simulation artifacts if you call this function multiple times
	/// without running the physics simulation step.
	/// </summary>
	public void CustomUpdate(float deltaTime, Body softBody, PhysicsSystem system)
	{
		// Create update context
		SoftBodyUpdateContext context = new();
		InitializeUpdateContext(deltaTime, softBody, system, context);

		// Determine bodies we're colliding with
		DetermineCollidingShapes(context, system, system.GetBodyLockInterface());

		// Call the internal update until it finishes
		EStatus status;
		ref readonly PhysicsSettings settings = ref system.GetPhysicsSettings();
		while ((status = ParallelUpdate(context, settings)) == EStatus.DidWork)
			continue;
		JPH.Assert(status == EStatus.Done);

		// Update the state of the bodies we've collided with
		UpdateRigidBodyVelocities(context, system.GetBodyInterface());

		// Update position of the soft body
		if (_updatePosition)
			system.GetBodyInterface().SetPosition(softBody.GetID(), softBody.GetPosition() + context.mDeltaPosition, EActivation.DontActivate);
	}

	////////////////////////////////////////////////////////////
	// FUNCTIONS BELOW THIS LINE ARE FOR INTERNAL USE ONLY
	////////////////////////////////////////////////////////////

	/// <summary>
	/// Initialize the update context. Not part of the public API.
	/// </summary>
	public void InitializeUpdateContext(float deltaTime, Body softBody, PhysicsSystem system, SoftBodyUpdateContext context)
	{
		// Store body
		context.mBody = softBody;
		context.mMotionProperties = this;
		context.mContactListener = system.GetSoftBodyContactListener();
		context.mSimShapeFilter = system.GetSimShapeFilter();

		// Convert gravity to local space
		context.mCenterOfMassTransform = softBody.GetCenterOfMassTransform();
		context.mGravity = context.mCenterOfMassTransform.Multiply3x3Transposed(GetGravityFactor() * system.GetGravity());

		// Calculate delta time for sub step
		context.mDeltaTime = deltaTime;
		context.mSubStepDeltaTime = deltaTime / _numIterations;

		// Calculate total displacement we'll have due to gravity over all sub steps
		// The total displacement as produced by our integrator can be written as: Sum(i * g * dt^2, i = 0..mNumIterations).
		// This is bigger than 0.5 * g * dt^2 because we first increment the velocity and then update the position
		// Using Sum(i, i = 0..n) = n * (n + 1) / 2 we can write this as:
		context.mDisplacementDueToGravity = (0.5f * _numIterations * (_numIterations + 1) * Square(context.mSubStepDeltaTime)) * context.mGravity;
	}

	// Hoisted from DetermineCollidingShapes
	private unsafe class DetermineCollidingShapes_Collector : CollideShapeBodyCollector
	{
		public DetermineCollidingShapes_Collector(SoftBodyUpdateContext context, PhysicsSystem system, BodyLockInterface bodyLockInterface, in AABox localBounds, in AABox worldBounds, SimShapeFilterWrapper shapeFilter, List<CollidingShape> hits, List<CollidingSensor> sensors)
		{
			_context = context;
			_inverseTransform = context.mCenterOfMassTransform.InversedRotationTranslation();
			_localBounds = localBounds;
			_worldBounds = worldBounds;
			_bodyLockInterface = bodyLockInterface;
			_combineFriction = system.GetCombineFriction();
			_combineRestitution = system.GetCombineRestitution();
			_shapeFilter = shapeFilter;
			_hits = hits;
			_sensors = sensors;
		}

		// Hoisted from AddHit
		private class AddHit_LeafShapeCollector : TransformedShapeCollector
		{
			public override void AddHit(in TransformedShape result) => mHits.Add(new LeafShape(Mat44.sRotationTranslation(result.mShapeRotation, result.mShapePositionCOM), result.GetShapeScale(), result.mShape));

			public List<LeafShape> mHits = new();
		}

		public override void AddHit(in BodyID result)
		{
			using var @lock = new BodyLockRead(_bodyLockInterface, result);
			if (@lock.Succeeded())
			{
				Body softBody = _context.mBody;
				Body body = @lock.GetBody();
				if (body.IsRigidBody() // TODO: We should support soft body vs soft body
					&& softBody.GetCollisionGroup().CanCollide(body.GetCollisionGroup())
					&& _worldBounds.Overlaps(body.GetWorldSpaceBounds())) // In the broadphase we widen the bounding box when a body moves, do a final check to see if the bounding boxes actually overlap
				{
					SoftBodyContactSettings settings = new();
					settings.mIsSensor = body.IsSensor();

					if (_context.mContactListener == null)
					{
						// If we have no contact listener, we can ignore sensors
						if (settings.mIsSensor)
							return;
					}
					else
					{
						// Call the contact listener to see if we should accept this contact
						if (_context.mContactListener.OnSoftBodyContactValidate(softBody, body, ref settings) != SoftBodyValidateResult.AcceptContact)
							return;

						// Check if there will be any interaction
						if (!settings.mIsSensor
							&& settings.mInvMassScale1 == 0.0f
							&& (body.GetMotionType() != EMotionType.Dynamic || settings.mInvMassScale2 == 0.0f))
							return;
					}

					// Calculate transform of this body relative to the soft body
					Mat44 com = (_inverseTransform * body.GetCenterOfMassTransform()).ToMat44();

					// Collect leaf shapes
					_shapeFilter.SetBody2(body);
					AddHit_LeafShapeCollector collector = new();
					body.GetShape().CollectTransformedShapes(_localBounds, com.GetTranslation(), com.GetQuaternion(), Vec3.sOne(), new SubShapeIDCreator(), collector, _shapeFilter.GetFilter());
					if (collector.mHits.Count == 0)
						return;

					if (settings.mIsSensor)
					{
						CollidingSensor cs = new();
						cs.mCenterOfMassTransform = com;
						cs.mShapes = collector.mHits;
						cs.mBodyID = result;
						_sensors.Add(new CollidingSensor(cs));
					}
					else
					{
						CollidingShape cs = new();
						cs.mCenterOfMassTransform = com;
						cs.mShapes = collector.mHits;
						cs.mBodyID = result;
						cs.mMotionType = body.GetMotionType();
						cs.mUpdateVelocities = false;
						cs.mFriction = _combineFriction(softBody, new SubShapeID(), body, new SubShapeID());
						cs.mRestitution = _combineRestitution(softBody, new SubShapeID(), body, new SubShapeID());
						cs.mSoftBodyInvMassScale = settings.mInvMassScale1;
						if (cs.mMotionType == EMotionType.Dynamic)
						{
							MotionProperties mp = body.GetMotionProperties();
							cs.mInvMass = settings.mInvMassScale2 * mp.GetInverseMass();
							cs.mInvInertia = settings.mInvInertiaScale2 * mp.GetInverseInertiaForRotation(cs.mCenterOfMassTransform.GetRotation());
							cs.mOriginalLinearVelocity = cs.mLinearVelocity = _inverseTransform.Multiply3x3(mp.GetLinearVelocity());
							cs.mOriginalAngularVelocity = cs.mAngularVelocity = _inverseTransform.Multiply3x3(mp.GetAngularVelocity());
						}
						_hits.Add(new CollidingShape(cs));
					}
				}
			}
		}

		private readonly SoftBodyUpdateContext _context;
		private RMat44 _inverseTransform;
		private AABox _localBounds = new();
		private AABox _worldBounds = new();
		private readonly BodyLockInterface _bodyLockInterface;
		private readonly delegate*<Body, in SubShapeID, Body, in SubShapeID, float> _combineFriction;
		private readonly delegate*<Body, in SubShapeID, Body, in SubShapeID, float> _combineRestitution;
		private readonly SimShapeFilterWrapper _shapeFilter;
		private readonly List<CollidingShape> _hits;
		private readonly List<CollidingSensor> _sensors;
	}

	/// <summary>
	/// Do a broad phase check and collect all bodies that can possibly collide with this soft body. Not part of the public API.
	/// </summary>
	public void DetermineCollidingShapes(SoftBodyUpdateContext context, PhysicsSystem system, BodyLockInterface bodyLockInterface)
	{
		// Calculate local bounding box
		AABox localBounds = _localBounds;
		localBounds.Encapsulate(_localPredictedBounds);
		localBounds.ExpandBy(Vec3.sReplicate(_vertexRadius));

		// Calculate world space bounding box
		AABox worldBounds = localBounds.Transformed(context.mCenterOfMassTransform);

		// Create shape filter
		SimShapeFilterWrapper shapeFilter = new(context.mSimShapeFilter, context.mBody);

		DetermineCollidingShapes_Collector collector = new(context, system, bodyLockInterface, localBounds, worldBounds, shapeFilter, _collidingShapes, _collidingSensors);
		ObjectLayer layer = context.mBody.GetObjectLayer();
		DefaultBroadPhaseLayerFilter broadphaseLayerFilter = system.GetDefaultBroadPhaseLayerFilter(layer);
		DefaultObjectLayerFilter objectLayerFilter = system.GetDefaultLayerFilter(layer);
		system.GetBroadPhaseQuery().CollideAABox(worldBounds, collector, broadphaseLayerFilter, objectLayerFilter);
		_numSensors = (uint)_collidingSensors.Count; // Workaround for TSAN false positive: store mCollidingSensors.size() in a separate variable.
	}

	/// <summary>
	/// Return code for ParallelUpdate
	/// </summary>
	public enum EStatus
	{
		/// <summary>
		/// No work was done because other threads were still working on a batch that cannot run concurrently
		/// </summary>
		NoWork = 1 << 0,
		/// <summary>
		/// Work was done to progress the update
		/// </summary>
		DidWork = 1 << 1,
		/// <summary>
		/// All work is done
		/// </summary>
		Done = 1 << 2,
	}

	/// <summary>
	/// Update the soft body, will process a batch of work. Not part of the public API.
	/// </summary>
	public EStatus ParallelUpdate(SoftBodyUpdateContext context, in PhysicsSettings physicsSettings)
	{
		switch ((SoftBodyUpdateContext.EState)Volatile.Read(ref Unsafe.As<SoftBodyUpdateContext.EState, int>(ref context.mState)))
		{
		case SoftBodyUpdateContext.EState.DetermineCollisionPlanes:
			return ParallelDetermineCollisionPlanes(context);

		case SoftBodyUpdateContext.EState.DetermineSensorCollisions:
			return ParallelDetermineSensorCollisions(context);

		case SoftBodyUpdateContext.EState.ApplyConstraints:
			return ParallelApplyConstraints(context, physicsSettings);

		case SoftBodyUpdateContext.EState.Done:
			return EStatus.Done;

		default:
			JPH.Assert(false);
			return EStatus.NoWork;
		}
	}

	/// <summary>
	/// Update the velocities of all rigid bodies that we collided with. Not part of the public API.
	/// </summary>
	public void UpdateRigidBodyVelocities(SoftBodyUpdateContext context, BodyInterface bodyInterface)
	{
		// Write back velocity deltas
		foreach (CollidingShape cs in _collidingShapes)
			if (cs.mUpdateVelocities)
				bodyInterface.AddLinearAndAngularVelocity(cs.mBodyID, context.mCenterOfMassTransform.Multiply3x3(cs.mLinearVelocity - cs.mOriginalLinearVelocity), context.mCenterOfMassTransform.Multiply3x3(cs.mAngularVelocity - cs.mOriginalAngularVelocity));

		// Clear colliding shapes/sensors to avoid hanging on to references to shapes
		_collidingShapes.Clear();
		_collidingSensors.Clear();
	}

	/// <summary>
	/// Set a flag to indicate that the ContactListener::OnSoftBodyContactAdded should be called
	/// </summary>
	public void RequestContactCallback() => Volatile.Write(ref _needContactCallback, true);

	// SoftBodyManifold needs to have access to CollidingShape
	// friend class SoftBodyManifold;

	// Information about a leaf shape that we're colliding with
	internal struct LeafShape
	{
		// LeafShape() = default;
		public LeafShape(Mat44Arg transform, Vec3Arg scale, Shape shape)
		{
			mTransform = transform;
			mScale = scale;
			mShape = shape;
		}

		/// <summary>
		/// Transform of the shape relative to the soft body
		/// </summary>
		public Mat44 mTransform;
		/// <summary>
		/// Scale of the shape
		/// </summary>
		public Vec3 mScale;
		/// <summary>
		/// Shape
		/// </summary>
		public Shape mShape;
	}

	// Collect information about the colliding bodies
	internal class CollidingShape
	{
		public CollidingShape()
		{
		}

		public CollidingShape(CollidingShape rhs)
		{
			mCenterOfMassTransform = rhs.mCenterOfMassTransform;
			mShapes = new List<LeafShape>(rhs.mShapes);
			mBodyID = rhs.mBodyID;
			mMotionType = rhs.mMotionType;
			mInvMass = rhs.mInvMass;
			mFriction = rhs.mFriction;
			mRestitution = rhs.mRestitution;
			mSoftBodyInvMassScale = rhs.mSoftBodyInvMassScale;
			mUpdateVelocities = rhs.mUpdateVelocities;
			mInvInertia = rhs.mInvInertia;
			mLinearVelocity = rhs.mLinearVelocity;
			mAngularVelocity = rhs.mAngularVelocity;
			mOriginalLinearVelocity = rhs.mOriginalLinearVelocity;
			mOriginalAngularVelocity = rhs.mOriginalAngularVelocity;
		}

		/// <summary>
		/// Get the velocity of a point on this body
		/// </summary>
		public Vec3 GetPointVelocity(Vec3Arg pointRelativeToCOM) => mLinearVelocity + mAngularVelocity.Cross(pointRelativeToCOM);

		/// <summary>
		/// Transform of the body relative to the soft body
		/// </summary>
		public Mat44 mCenterOfMassTransform;
		/// <summary>
		/// Leaf shapes of the body we hit
		/// </summary>
		public List<LeafShape> mShapes = new();
		/// <summary>
		/// Body ID of the body we hit
		/// </summary>
		public BodyID mBodyID = new();
		/// <summary>
		/// Motion type of the body we hit
		/// </summary>
		public EMotionType mMotionType;
		/// <summary>
		/// Inverse mass of the body we hit
		/// </summary>
		public float mInvMass;
		/// <summary>
		/// Combined friction of the two bodies
		/// </summary>
		public float mFriction;
		/// <summary>
		/// Combined restitution of the two bodies
		/// </summary>
		public float mRestitution;
		/// <summary>
		/// Scale factor for the inverse mass of the soft body vertices
		/// </summary>
		public float mSoftBodyInvMassScale;
		/// <summary>
		/// If the linear/angular velocity changed and the body needs to be updated
		/// </summary>
		public bool mUpdateVelocities;
		/// <summary>
		/// Inverse inertia in local space to the soft body
		/// </summary>
		public Mat44 mInvInertia;
		/// <summary>
		/// Linear velocity of the body in local space to the soft body
		/// </summary>
		public Vec3 mLinearVelocity;
		/// <summary>
		/// Angular velocity of the body in local space to the soft body
		/// </summary>
		public Vec3 mAngularVelocity;
		/// <summary>
		/// Linear velocity of the body in local space to the soft body at start
		/// </summary>
		public Vec3 mOriginalLinearVelocity;
		/// <summary>
		/// Angular velocity of the body in local space to the soft body at start
		/// </summary>
		public Vec3 mOriginalAngularVelocity;
	}

	// Collect information about the colliding sensors
	internal class CollidingSensor
	{
		public CollidingSensor()
		{
		}

		public CollidingSensor(CollidingSensor rhs)
		{
			mCenterOfMassTransform = rhs.mCenterOfMassTransform;
			mShapes = new List<LeafShape>(rhs.mShapes);
			mBodyID = rhs.mBodyID;
			mHasContact = rhs.mHasContact;
		}

		/// <summary>
		/// Transform of the body relative to the soft body
		/// </summary>
		public Mat44 mCenterOfMassTransform;
		/// <summary>
		/// Leaf shapes of the body we hit
		/// </summary>
		public List<LeafShape> mShapes = new();
		/// <summary>
		/// Body ID of the body we hit
		/// </summary>
		public BodyID mBodyID = new();
		/// <summary>
		/// If the sensor collided with the soft body
		/// </summary>
		public bool mHasContact;
	}

	// Information about the current state of a rod.
	[StructLayout(LayoutKind.Explicit)]
	internal struct RodState
	{
		/// <summary>
		/// Rotation of the rod, relative to center of mass transform
		/// </summary>
		[FieldOffset(0)] public Quat mRotation;
		// union
		// {
		/// <summary>
		/// Angular velocity of the rod, relative to center of mass transform, valid only outside of the simulation.
		/// </summary>
		[FieldOffset(16)] public Vec3 mAngularVelocity;
		/// <summary>
		/// Internal use only. Previous rotation of the rod, relative to center of mass transform, valid only during the simulation.
		/// </summary>
		[FieldOffset(16)] public Quat mPreviousRotationInternal;
		// };
	}

	// Information about the state of all skinned vertices
	internal struct SkinState
	{
		public SkinState()
		{
		}

		/// <summary>
		/// Previous position of the skinned vertex, used to interpolate between the previous and current position
		/// </summary>
		public Vec3 mPreviousPosition = Vec3.sZero();
		/// <summary>
		/// Current position of the skinned vertex
		/// </summary>
		public Vec3 mPosition = Vec3.sNaN();
		/// <summary>
		/// Normal of the skinned vertex
		/// </summary>
		public Vec3 mNormal = Vec3.sNaN();
	}

	/// <summary>
	/// Do a narrow phase check and determine the closest feature that we can collide with
	/// </summary>
	internal unsafe void DetermineCollisionPlanes(uint vertexStart, uint numVertices)
	{
		// Generate collision planes
		// mVertices is pinned for the whole loop; the iterator is a by-value struct that the shapes only copy into locals, and mVertices does not grow here
		fixed (SoftBodyVertex* verticesData = CollectionsMarshal.AsSpan(_vertices))
		{
			for (int csIndex = 0; csIndex < _collidingShapes.Count; ++csIndex)
			{
				CollidingShape cs = _collidingShapes[csIndex];
				foreach (ref readonly LeafShape shape in CollectionsMarshal.AsSpan(cs.mShapes))
					shape.mShape.CollideSoftBodyVertices(shape.mTransform, shape.mScale, new CollideSoftBodyVertexIterator(ref *(verticesData + vertexStart)), numVertices, csIndex);
			}
		}
	}

	/// <summary>
	/// Do a narrow phase check between a single sensor and the soft body
	/// </summary>
	internal unsafe void DetermineSensorCollisions(CollidingSensor sensor)
	{
		Plane collisionPlane = new();
		float largestPenetration = -FLT_MAX;
		int collidingShapeIdx = -1;

		// Collide sensor against all vertices
		// mVertices (and the locals the stride 0 pointers refer to) are pinned for the whole block; vertex_iterator must not be stored beyond it
		fixed (SoftBodyVertex* verticesData = CollectionsMarshal.AsSpan(_vertices))
		{
			CollideSoftBodyVertexIterator vertexIterator = new(
				new StridedPtr<Vec3>(&verticesData->mPosition, sizeof(SoftBodyVertex)), // The position and mass come from the soft body vertex
				new StridedPtr<float>(&verticesData->mInvMass, sizeof(SoftBodyVertex)),
				new StridedPtr<Plane>(&collisionPlane, 0), // We want all vertices to result in a single collision so we pass stride 0
				new StridedPtr<float>(&largestPenetration, 0),
				new StridedPtr<int>(&collidingShapeIdx, 0));
			foreach (ref readonly LeafShape shape in CollectionsMarshal.AsSpan(sensor.mShapes))
				shape.mShape.CollideSoftBodyVertices(shape.mTransform, shape.mScale, vertexIterator, (uint)_vertices.Count, 0);
		}
		sensor.mHasContact = largestPenetration > 0.0f;

		// We need a contact callback if one of the sensors collided
		if (sensor.mHasContact)
			RequestContactCallback();
	}

	/// <summary>
	/// Apply pressure force and update the vertex velocities
	/// </summary>
	internal void ApplyPressure(SoftBodyUpdateContext context)
	{
		float dt = context.mSubStepDeltaTime;
		float pressureCoefficient = _pressure;
		if (pressureCoefficient > 0.0f)
		{
			// Calculate total volume
			float sixVolume = GetVolumeTimesSix();
			if (sixVolume > 0.0f)
			{
				// Apply pressure
				// p = F / A = n R T / V (see https://en.wikipedia.org/wiki/Pressure)
				// Our pressure coefficient is n R T so the impulse is:
				// P = F dt = pressure_coefficient / V * A * dt
				float coefficient = pressureCoefficient * dt / sixVolume; // Need to still multiply by 6 for the volume
				foreach (ref readonly SoftBodySharedSettings.Face f in CollectionsMarshal.AsSpan(_settings.mFaces))
				{
					Vec3 x1 = _vertices[(int)f.mVertex[0]].mPosition;
					Vec3 x2 = _vertices[(int)f.mVertex[1]].mPosition;
					Vec3 x3 = _vertices[(int)f.mVertex[2]].mPosition;

					Vec3 impulse = coefficient * (x2 - x1).Cross(x3 - x1); // Area is half the cross product so need to still divide by 2
					foreach (uint32 i in f.mVertex)
					{
						ref SoftBodyVertex v = ref CollectionsMarshal.AsSpan(_vertices)[(int)i];
						v.mVelocity += v.mInvMass * impulse; // Want to divide by 3 because we spread over 3 vertices
					}
				}
			}
		}
	}

	/// <summary>
	/// Integrate the positions of all vertices by 1 sub step
	/// </summary>
	internal void IntegratePositions(SoftBodyUpdateContext context)
	{
		float dt = context.mSubStepDeltaTime;
		float linearDamping = (0.0f < 1.0f - GetLinearDamping() * dt ? 1.0f - GetLinearDamping() * dt : 0.0f); // See: MotionProperties::ApplyForceTorqueAndDragInternal

		// Integrate
		Vec3 subStepGravity = context.mGravity * dt;
		Vec3 subStepImpulse = GetAccumulatedForce() * dt / ((float)_vertices.Count < 1.0f ? 1.0f : (float)_vertices.Count);
		foreach (ref SoftBodyVertex v in CollectionsMarshal.AsSpan(_vertices))
		{
			if (v.mInvMass > 0.0f)
			{
				// Gravity
				v.mVelocity += subStepGravity + subStepImpulse * v.mInvMass;

				// Damping
				v.mVelocity *= linearDamping;
			}

			// Integrate
			Vec3 position = v.mPosition;
			v.mPreviousPosition = position;
			v.mPosition = position + v.mVelocity * dt;
		}

		// Integrate rod orientations
		float halfDt = 0.5f * dt;
		foreach (ref RodState r in CollectionsMarshal.AsSpan(_rodStates))
		{
			// Damping
			r.mAngularVelocity *= linearDamping;

			// Integrate
			Quat rotation = r.mRotation;
			Quat deltaRotation = halfDt * Quat.sMultiplyImaginary(r.mAngularVelocity, rotation);
			r.mPreviousRotationInternal = rotation; // Overwrites mAngularVelocity
			r.mRotation = (rotation + deltaRotation).Normalized();
		}
	}

	/// <summary>
	/// Enforce all bend constraints
	/// </summary>
	internal void ApplyDihedralBendConstraints(SoftBodyUpdateContext context, uint startIndex, uint endIndex)
	{
		float invDtSq = 1.0f / Square(context.mSubStepDeltaTime);

		foreach (ref readonly SoftBodySharedSettings.DihedralBend b in CollectionsMarshal.AsSpan(_settings.mDihedralBendConstraints)[(int)startIndex..(int)endIndex])
		{
			ref SoftBodyVertex v0 = ref CollectionsMarshal.AsSpan(_vertices)[(int)b.mVertex[0]];
			ref SoftBodyVertex v1 = ref CollectionsMarshal.AsSpan(_vertices)[(int)b.mVertex[1]];
			ref SoftBodyVertex v2 = ref CollectionsMarshal.AsSpan(_vertices)[(int)b.mVertex[2]];
			ref SoftBodyVertex v3 = ref CollectionsMarshal.AsSpan(_vertices)[(int)b.mVertex[3]];

			// Get positions
			Vec3 x0 = v0.mPosition;
			Vec3 x1 = v1.mPosition;
			Vec3 x2 = v2.mPosition;
			Vec3 x3 = v3.mPosition;

			/*
			   x2
			e1/  \e3
			 /    \
			x0----x1
			 \ e0 /
			e2\  /e4
			   x3
			*/

			// Calculate the shared edge of the triangles
			Vec3 e = x1 - x0;
			float eLen = e.Length();
			if (eLen < 1.0e-6f)
				continue;

			// Calculate the normals of the triangles
			Vec3 x1x2 = x2 - x1;
			Vec3 x1x3 = x3 - x1;
			Vec3 n1 = (x2 - x0).Cross(x1x2);
			Vec3 n2 = x1x3.Cross(x3 - x0);
			float n1LenSq = n1.LengthSq();
			float n2LenSq = n2.LengthSq();
			float n1LenSqN2LenSq = n1LenSq * n2LenSq;
			if (n1LenSqN2LenSq < 1.0e-24f)
				continue;

			// Calculate constraint equation
			// As per "Strain Based Dynamics" Appendix A we need to negate the gradients when (n1 x n2) . e > 0, instead we make sure that the sign of the constraint equation is correct
			float sign = Sign(n2.Cross(n1).Dot(e));
			float d = MulRSqrtApproximate(n1.Dot(n2), n1LenSqN2LenSq);
			float c = sign * ACosApproximate(d) - b.mInitialAngle;

			// Ensure the range is -PI to PI
			if (c > JPH_PI)
				c -= 2.0f * JPH_PI;
			else if (c < -JPH_PI)
				c += 2.0f * JPH_PI;

			// Calculate gradient of constraint equation
			// Taken from "Strain Based Dynamics" - Matthias Muller et al. (Appendix A)
			// with p1 = x2, p2 = x3, p3 = x0 and p4 = x1
			// which in turn is based on "Simulation of Clothing with Folds and Wrinkles" - R. Bridson et al. (Section 4)
			n1 /= n1LenSq;
			n2 /= n2LenSq;
			Vec3 d0c = (x1x2.Dot(e) * n1 + x1x3.Dot(e) * n2) / eLen;
			Vec3 d2c = eLen * n1;
			Vec3 d3c = eLen * n2;

			// The sum of the gradients must be zero (see "Strain Based Dynamics" section 4)
			Vec3 d1c = -d0c - d2c - d3c;

			// Get masses
			float w0 = v0.mInvMass;
			float w1 = v1.mInvMass;
			float w2 = v2.mInvMass;
			float w3 = v3.mInvMass;

			// Calculate -lambda
			float denom = w0 * d0c.LengthSq() + w1 * d1c.LengthSq() + w2 * d2c.LengthSq() + w3 * d3c.LengthSq() + b.mCompliance * invDtSq;
			if (denom < 1.0e-12f)
				continue;
			float minusLambda = c / denom;

			// Apply correction
			v0.mPosition = x0 - minusLambda * w0 * d0c;
			v1.mPosition = x1 - minusLambda * w1 * d1c;
			v2.mPosition = x2 - minusLambda * w2 * d2c;
			v3.mPosition = x3 - minusLambda * w3 * d3c;
		}
	}

	/// <summary>
	/// Enforce all volume constraints
	/// </summary>
	internal void ApplyVolumeConstraints(SoftBodyUpdateContext context, uint startIndex, uint endIndex)
	{
		float invDtSq = 1.0f / Square(context.mSubStepDeltaTime);

		// Satisfy volume constraints
		foreach (ref readonly SoftBodySharedSettings.Volume v in CollectionsMarshal.AsSpan(_settings.mVolumeConstraints)[(int)startIndex..(int)endIndex])
		{
			ref SoftBodyVertex v1 = ref CollectionsMarshal.AsSpan(_vertices)[(int)v.mVertex[0]];
			ref SoftBodyVertex v2 = ref CollectionsMarshal.AsSpan(_vertices)[(int)v.mVertex[1]];
			ref SoftBodyVertex v3 = ref CollectionsMarshal.AsSpan(_vertices)[(int)v.mVertex[2]];
			ref SoftBodyVertex v4 = ref CollectionsMarshal.AsSpan(_vertices)[(int)v.mVertex[3]];

			Vec3 x1 = v1.mPosition;
			Vec3 x2 = v2.mPosition;
			Vec3 x3 = v3.mPosition;
			Vec3 x4 = v4.mPosition;

			// Calculate constraint equation
			Vec3 x1x2 = x2 - x1;
			Vec3 x1x3 = x3 - x1;
			Vec3 x1x4 = x4 - x1;
			float c = MathF.Abs(x1x2.Cross(x1x3).Dot(x1x4)) - v.mSixRestVolume;

			// Calculate gradient of constraint equation
			Vec3 d1c = (x4 - x2).Cross(x3 - x2);
			Vec3 d2c = x1x3.Cross(x1x4);
			Vec3 d3c = x1x4.Cross(x1x2);
			Vec3 d4c = x1x2.Cross(x1x3);

			// Get masses
			float w1 = v1.mInvMass;
			float w2 = v2.mInvMass;
			float w3 = v3.mInvMass;
			float w4 = v4.mInvMass;

			// Calculate -lambda
			float denom = w1 * d1c.LengthSq() + w2 * d2c.LengthSq() + w3 * d3c.LengthSq() + w4 * d4c.LengthSq() + v.mCompliance * invDtSq;
			if (denom < 1.0e-12f)
				continue;
			float minusLambda = c / denom;

			// Apply correction
			v1.mPosition = x1 - minusLambda * w1 * d1c;
			v2.mPosition = x2 - minusLambda * w2 * d2c;
			v3.mPosition = x3 - minusLambda * w3 * d3c;
			v4.mPosition = x4 - minusLambda * w4 * d4c;
		}
	}

	/// <summary>
	/// Enforce all skin constraints
	/// </summary>
	internal void ApplySkinConstraints(SoftBodyUpdateContext context, uint startIndex, uint endIndex)
	{
		// Early out if nothing to do
		if (_settings.mSkinnedConstraints.Count == 0 || !_enableSkinConstraints)
			return;

		// We're going to iterate multiple times over the skin constraints, update the skinned position accordingly.
		// If we don't do this, the simulation will see a big jump and the first iteration will cause a big velocity change in the system.
		float factor = _skinStatePreviousPositionValid ? Volatile.Read(ref context.mNextIteration) / (float)_numIterations : 1.0f;
		float prevFactor = 1.0f - factor;

		// Apply the constraints
		Span<SoftBodyVertex> vertices = CollectionsMarshal.AsSpan(_vertices);
		ReadOnlySpan<SkinState> skinStates = CollectionsMarshal.AsSpan(_skinState);
		foreach (ref readonly SoftBodySharedSettings.Skinned s in CollectionsMarshal.AsSpan(_settings.mSkinnedConstraints)[(int)startIndex..(int)endIndex])
		{
			ref SoftBodyVertex vertex = ref vertices[(int)s.mVertex];
			ref readonly SkinState skinState = ref skinStates[(int)s.mVertex];
			float maxDistance = s.mMaxDistance * _skinnedMaxDistanceMultiplier;

			// Calculate the skinned position by interpolating from previous to current position
			Vec3 skinPos = prevFactor * skinState.mPreviousPosition + factor * skinState.mPosition;

			if (maxDistance > 0.0f)
			{
				// Move vertex if it violated the back stop
				if (s.mBackStopDistance < maxDistance)
				{
					// Center of the back stop sphere
					Vec3 center = skinPos - skinState.mNormal * (s.mBackStopDistance + s.mBackStopRadius);

					// Check if we're inside the back stop sphere
					Vec3 delta = vertex.mPosition - center;
					float deltaLenSq = delta.LengthSq();
					if (deltaLenSq < Square(s.mBackStopRadius))
					{
						// Push the vertex to the surface of the back stop sphere
						float deltaLen = Sqrt(deltaLenSq);
						vertex.mPosition = deltaLen > 0.0f ?
							center + delta * (s.mBackStopRadius / deltaLen)
							: center + skinState.mNormal * s.mBackStopRadius;
					}
				}

				// Clamp vertex distance to max distance from skinned position
				if (maxDistance < FLT_MAX)
				{
					Vec3 delta = vertex.mPosition - skinPos;
					float deltaLenSq = delta.LengthSq();
					float maxDistanceSq = Square(maxDistance);
					if (deltaLenSq > maxDistanceSq)
						vertex.mPosition = skinPos + delta * Sqrt(maxDistanceSq / deltaLenSq);
				}
			}
			else
			{
				// Kinematic: Just update the vertex position
				vertex.mPosition = skinPos;
			}
		}
	}

	/// <summary>
	/// Enforce all edge constraints
	/// </summary>
	internal void ApplyEdgeConstraints(SoftBodyUpdateContext context, uint startIndex, uint endIndex)
	{
		float invDtSq = 1.0f / Square(context.mSubStepDeltaTime);

		// Satisfy edge constraints
		foreach (ref readonly SoftBodySharedSettings.Edge e in CollectionsMarshal.AsSpan(_settings.mEdgeConstraints)[(int)startIndex..(int)endIndex])
		{
			ref SoftBodyVertex v0 = ref CollectionsMarshal.AsSpan(_vertices)[(int)e.mVertex[0]];
			ref SoftBodyVertex v1 = ref CollectionsMarshal.AsSpan(_vertices)[(int)e.mVertex[1]];

			// Get positions
			Vec3 x0 = v0.mPosition;
			Vec3 x1 = v1.mPosition;

			// Calculate current length
			Vec3 delta = x1 - x0;
			float length = delta.Length();

			// Apply correction
			float denom = length * (v0.mInvMass + v1.mInvMass + e.mCompliance * invDtSq);
			if (denom < 1.0e-12f)
				continue;
			Vec3 correction = delta * (length - e.mRestLength) / denom;
			v0.mPosition = x0 + v0.mInvMass * correction;
			v1.mPosition = x1 - v1.mInvMass * correction;
		}
	}

	/// <summary>
	/// Enforce all rod constraints
	/// </summary>
	internal void ApplyRodStretchShearConstraints(SoftBodyUpdateContext context, uint startIndex, uint endIndex)
	{
		float invDtSq = 1.0f / Square(context.mSubStepDeltaTime);

		Span<RodState> rodStates = CollectionsMarshal.AsSpan(_rodStates);
		int rodState = (int)startIndex;
		ReadOnlySpan<SoftBodySharedSettings.RodStretchShear> rods = CollectionsMarshal.AsSpan(_settings.mRodStretchShearConstraints);
		for (int rIndex = (int)startIndex, rEnd = (int)endIndex; rIndex < rEnd; ++rIndex, ++rodState)
		{
			ref readonly SoftBodySharedSettings.RodStretchShear r = ref rods[rIndex];

			// Get positions
			ref SoftBodyVertex v0 = ref CollectionsMarshal.AsSpan(_vertices)[(int)r.mVertex[0]];
			ref SoftBodyVertex v1 = ref CollectionsMarshal.AsSpan(_vertices)[(int)r.mVertex[1]];

			// Apply stretch and shear constraint
			// Equation 37 from "Position and Orientation Based Cosserat Rods" - Kugelstadt and Schoemer - SIGGRAPH 2016
			float denom = v0.mInvMass + v1.mInvMass + 4.0f * r.mInvMass * Square(r.mLength) + r.mCompliance * invDtSq;
			if (denom < 1.0e-12f)
				continue;
			Vec3 x0 = v0.mPosition;
			Vec3 x1 = v1.mPosition;
			Quat rotation = rodStates[rodState].mRotation;
			Vec3 d3 = rotation.RotateAxisZ();
			Vec3 delta = (x1 - x0 - d3 * r.mLength) / denom;
			v0.mPosition = x0 + v0.mInvMass * delta;
			v1.mPosition = x1 - v1.mInvMass * delta;
			// q * e3_bar = q * (0, 0, -1, 0) = [-qy, qx, -qw, qz]
			Quat qE3Bar = new(rotation.GetXYZW().Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z).FlipSign(-1, 1, -1, 1));
			rotation += (2.0f * r.mInvMass * r.mLength) * Quat.sMultiplyImaginary(delta, qE3Bar);

			// Renormalize
			rodStates[rodState].mRotation = rotation.Normalized();
		}
	}

	internal void ApplyRodBendTwistConstraints(SoftBodyUpdateContext context, uint startIndex, uint endIndex)
	{
		float invDtSq = 1.0f / Square(context.mSubStepDeltaTime);

		List<SoftBodySharedSettings.RodStretchShear> rods = _settings.mRodStretchShearConstraints;

		foreach (ref readonly SoftBodySharedSettings.RodBendTwist r in CollectionsMarshal.AsSpan(_settings.mRodBendTwistConstraints)[(int)startIndex..(int)endIndex])
		{
			uint32 rod1Index = r.mRod[0];
			uint32 rod2Index = r.mRod[1];
			ref readonly SoftBodySharedSettings.RodStretchShear rod1 = ref CollectionsMarshal.AsSpan(rods)[(int)rod1Index];
			ref readonly SoftBodySharedSettings.RodStretchShear rod2 = ref CollectionsMarshal.AsSpan(rods)[(int)rod2Index];
			ref RodState rod1State = ref CollectionsMarshal.AsSpan(_rodStates)[(int)rod1Index];
			ref RodState rod2State = ref CollectionsMarshal.AsSpan(_rodStates)[(int)rod2Index];

			// Apply bend and twist constraint
			// Equation 40 from "Position and Orientation Based Cosserat Rods" - Kugelstadt and Schoemer - SIGGRAPH 2016
			float denom = rod1.mInvMass + rod2.mInvMass + r.mCompliance * invDtSq;
			if (denom < 1.0e-12f)
				continue;
			Quat rotation1 = rod1State.mRotation;
			Quat rotation2 = rod2State.mRotation;
			Quat omega = rotation1.Conjugated() * rotation2;
			Quat omega0 = r.mOmega0;
			Vec4 omegaMinOmega0 = (omega - omega0).GetXYZW();
			Vec4 omegaPlusOmega0 = (omega + omega0).GetXYZW();
			// Take the shortest of the two rotations
			Quat deltaOmega = new(Vec4.sSelect(omegaMinOmega0, omegaPlusOmega0, Vec4.sLess(omegaPlusOmega0.DotV(omegaPlusOmega0), omegaMinOmega0.DotV(omegaMinOmega0))));
			deltaOmega /= denom;
			deltaOmega.SetW(0.0f); // Scalar part needs to be zero because the real part of the Darboux vector doesn't vanish, see text between eq. 39 and 40.
			Quat deltaRod2 = rod2.mInvMass * rotation1 * deltaOmega;
			rotation1 += rod1.mInvMass * rotation2 * deltaOmega;
			rotation2 -= deltaRod2;

			// Renormalize
			rod1State.mRotation = rotation1.Normalized();
			rod2State.mRotation = rotation2.Normalized();
		}
	}

	/// <summary>
	/// Enforce all LRA constraints
	/// </summary>
	internal void ApplyLRAConstraints(uint startIndex, uint endIndex)
	{
		// Satisfy LRA constraints
		Span<SoftBodyVertex> vertices = CollectionsMarshal.AsSpan(_vertices);
		foreach (ref readonly SoftBodySharedSettings.LRA lra in CollectionsMarshal.AsSpan(_settings.mLRAConstraints)[(int)startIndex..(int)endIndex])
		{
			JPH.Assert(lra.mVertex[0] < _vertices.Count);
			JPH.Assert(lra.mVertex[1] < _vertices.Count);
			ref readonly SoftBodyVertex vertex0 = ref vertices[(int)lra.mVertex[0]];
			ref SoftBodyVertex vertex1 = ref vertices[(int)lra.mVertex[1]];

			Vec3 x0 = vertex0.mPosition;
			Vec3 delta = vertex1.mPosition - x0;
			float deltaLenSq = delta.LengthSq();
			if (deltaLenSq > Square(lra.mMaxDistance))
				vertex1.mPosition = x0 + delta * MulRSqrtApproximate(lra.mMaxDistance, deltaLenSq);
		}
	}

	/// <summary>
	/// Enforce all collision constraints and update all velocities according the XPBD algorithm
	/// </summary>
	internal void ApplyCollisionConstraintsAndUpdateVelocities(SoftBodyUpdateContext context)
	{
		float dt = context.mSubStepDeltaTime;
		float restitutionThreshold = -2.0f * context.mGravity.Length() * dt;
		float vertexRadius = _vertexRadius;
		foreach (ref SoftBodyVertex v in CollectionsMarshal.AsSpan(_vertices))
			if (v.mInvMass > 0.0f)
			{
				// Remember previous velocity for restitution calculations
				Vec3 prevV = v.mVelocity;

				// XPBD velocity update
				v.mVelocity = (v.mPosition - v.mPreviousPosition) / dt;

				// Satisfy collision constraint
				// static_assert(int(BodyID::cBroadPhaseBit) < 0); // CCD contacts should be negative too (see: SoftBodyVertex::MarkCCDContact)
				if (v.mCollidingShapeIndex >= 0)
				{
					// Check if there is a collision
					float projectedDistance = -v.mCollisionPlane.SignedDistance(v.mPosition) + vertexRadius;
					if (projectedDistance > 0.0f)
					{
						// Remember that there was a collision
						v.mHasContact = true;

						// We need a contact callback if one of the vertices collided
						RequestContactCallback();

						// Note that we already calculated the velocity, so this does not affect the velocity (next iteration starts by setting previous position to current position)
						CollidingShape cs = _collidingShapes[v.mCollidingShapeIndex];
						Vec3 contactNormal = v.mCollisionPlane.GetNormal();
						v.mPosition += contactNormal * projectedDistance;

						// Apply friction as described in Detailed Rigid Body Simulation with Extended Position Based Dynamics - Matthias Muller et al.
						// See section 3.6:
						// Inverse mass: w1 = 1 / m1, w2 = 1 / m2 + (r2 x n)^T I^-1 (r2 x n) = 0 for a static object
						// r2 are the contact point relative to the center of mass of body 2
						// Lagrange multiplier for contact: lambda = -c / (w1 + w2)
						// Where c is the constraint equation (the distance to the plane, negative because penetrating)
						// Contact normal force: fn = lambda / dt^2
						// Delta velocity due to friction dv = -vt / |vt| * min(dt * friction * fn * (w1 + w2), |vt|) = -vt * min(-friction * c / (|vt| * dt), 1)
						// Note that I think there is an error in the paper, I added a mass term, see: https://github.com/matthias-research/pages/issues/29
						// Relative velocity: vr = v1 - v2 - omega2 x r2
						// Normal velocity: vn = vr . contact_normal
						// Tangential velocity: vt = vr - contact_normal * vn
						// Impulse: p = dv / (w1 + w2)
						// Changes in particle velocities:
						// v1 = v1 + p / m1
						// v2 = v2 - p / m2 (no change when colliding with a static body)
						// w2 = w2 - I^-1 (r2 x p) (no change when colliding with a static body)
						if (cs.mMotionType == EMotionType.Dynamic)
						{
							// Calculate normal and tangential velocity (equation 30)
							Vec3 r2 = v.mPosition - cs.mCenterOfMassTransform.GetTranslation();
							Vec3 v2 = cs.GetPointVelocity(r2);
							Vec3 relativeVelocity = v.mVelocity - v2;
							Vec3 vNormal = contactNormal * contactNormal.Dot(relativeVelocity);
							Vec3 vTangential = relativeVelocity - vNormal;
							float vTangentialLength = vTangential.Length();

							// Calculate resulting inverse mass of vertex
							float vertexInvMass = cs.mSoftBodyInvMassScale * v.mInvMass;

							// Calculate inverse effective mass
							Vec3 r2CrossN = r2.Cross(contactNormal);
							float w2 = cs.mInvMass + r2CrossN.Dot(cs.mInvInertia * r2CrossN);
							float w1PlusW2 = vertexInvMass + w2;
							if (w1PlusW2 > 0.0f)
							{
								// Calculate delta relative velocity due to friction (modified equation 31)
								Vec3 dv;
								if (vTangentialLength > 0.0f)
									dv = vTangential * (1.0f < cs.mFriction * projectedDistance / (vTangentialLength * dt) ? 1.0f : cs.mFriction * projectedDistance / (vTangentialLength * dt));
								else
									dv = Vec3.sZero();

								// Calculate delta relative velocity due to restitution (equation 35)
								dv += vNormal;
								float prevVNormal = (prevV - v2).Dot(contactNormal);
								if (prevVNormal < restitutionThreshold)
									dv += cs.mRestitution * prevVNormal * contactNormal;

								// Calculate impulse
								Vec3 p = dv / w1PlusW2;

								// Apply impulse to particle
								v.mVelocity -= p * vertexInvMass;

								// Apply impulse to rigid body
								cs.mLinearVelocity += p * cs.mInvMass;
								cs.mAngularVelocity += cs.mInvInertia * r2.Cross(p);

								// Mark that the velocities of the body we hit need to be updated
								cs.mUpdateVelocities = true;
							}
						}
						else if (cs.mSoftBodyInvMassScale > 0.0f)
						{
							// Body is not movable, equations are simpler

							// Calculate normal and tangential velocity (equation 30)
							Vec3 vNormal = contactNormal * contactNormal.Dot(v.mVelocity);
							Vec3 vTangential = v.mVelocity - vNormal;
							float vTangentialLength = vTangential.Length();

							// Apply friction (modified equation 31)
							if (vTangentialLength > 0.0f)
								v.mVelocity -= vTangential * (1.0f < cs.mFriction * projectedDistance / (vTangentialLength * dt) ? 1.0f : cs.mFriction * projectedDistance / (vTangentialLength * dt));

							// Apply restitution (equation 35)
							v.mVelocity -= vNormal;
							float prevVNormal = prevV.Dot(contactNormal);
							if (prevVNormal < restitutionThreshold)
								v.mVelocity -= cs.mRestitution * prevVNormal * contactNormal;
						}
					}
				}
			}

		// Calculate the new angular velocity for all rods
		float twoDivDt = 2.0f / dt;
		foreach (ref RodState r in CollectionsMarshal.AsSpan(_rodStates))
			r.mAngularVelocity = twoDivDt * (r.mRotation * r.mPreviousRotationInternal.Conjugated()).GetXYZ(); // Overwrites mPreviousRotationInternal
	}

	/// <summary>
	/// Update the state of the soft body (position, velocity, bounds)
	/// </summary>
	internal void UpdateSoftBodyState(SoftBodyUpdateContext context, in PhysicsSettings physicsSettings)
	{
		// Contact callback
		if (Volatile.Read(ref _needContactCallback) && context.mContactListener != null)
		{
			// Remove non-colliding sensors from the list
			for (int i = (int)_collidingSensors.Count - 1; i >= 0; --i)
				if (!_collidingSensors[i].mHasContact)
				{
					_collidingSensors[i] = _collidingSensors[^1];
					_collidingSensors.RemoveAt(_collidingSensors.Count - 1);
				}

			context.mContactListener.OnSoftBodyContactAdded(context.mBody, new SoftBodyManifold(this));

			Volatile.Write(ref _needContactCallback, false);
		}

		// Loop through vertices once more to update the global state
		float dt = context.mDeltaTime;
		float maxLinearVelocitySq = Square(GetMaxLinearVelocity());
		float maxVSq = 0.0f;
		Vec3 linearVelocity = Vec3.sZero(), angularVelocity = Vec3.sZero();
		_localPredictedBounds = _localBounds = new AABox();
		foreach (ref SoftBodyVertex v in CollectionsMarshal.AsSpan(_vertices))
		{
			// Calculate max square velocity
			float vSq = v.mVelocity.LengthSq();
			maxVSq = (maxVSq < vSq ? vSq : maxVSq);

			// Clamp if velocity is too high
			if (vSq > maxLinearVelocitySq)
				v.mVelocity *= Sqrt(maxLinearVelocitySq / vSq);

			// Calculate local linear/angular velocity
			linearVelocity += v.mVelocity;
			angularVelocity += v.mPosition.Cross(v.mVelocity);

			// Update local bounding box
			_localBounds.Encapsulate(v.mPosition);

			// Create predicted position for the next frame in order to detect collisions before they happen
			_localPredictedBounds.Encapsulate(v.mPosition + v.mVelocity * dt + context.mDisplacementDueToGravity);

			// Reset collision data for the next iteration
			v.ResetCollision();
		}

		// Calculate linear/angular velocity of the body by averaging all vertices and bringing the value to world space
		float numVerticesDivider = (float)((int)_vertices.Count < 1 ? 1 : (int)_vertices.Count);
		SetLinearVelocityClamped(context.mCenterOfMassTransform.Multiply3x3(linearVelocity / numVerticesDivider));
		SetAngularVelocity(context.mCenterOfMassTransform.Multiply3x3(angularVelocity / numVerticesDivider));

		if (_updatePosition)
		{
			// Shift the body so that the position is the center of the local bounds
			Vec3 delta = _localBounds.GetCenter();
			context.mDeltaPosition = context.mCenterOfMassTransform.Multiply3x3(delta);
			foreach (ref SoftBodyVertex v in CollectionsMarshal.AsSpan(_vertices))
				v.mPosition -= delta;

			// Update the skin state too since we will use this position as the previous position in the next update
			foreach (ref SkinState s in CollectionsMarshal.AsSpan(_skinState))
				s.mPosition -= delta;
			_skinStateTransform.SetTranslation(_skinStateTransform.GetTranslation() + context.mDeltaPosition);

			// Offset bounds to match new position
			_localBounds.Translate(-delta);
			_localPredictedBounds.Translate(-delta);
		}
		else
			context.mDeltaPosition = Vec3.sZero();

		// Test if we should go to sleep
		if (GetAllowSleeping())
		{
			if (maxVSq > physicsSettings.mPointVelocitySleepThreshold)
			{
				ResetSleepTestTimer();
				context.mCanSleep = ECanSleep.CannotSleep;
			}
			else
				context.mCanSleep = AccumulateSleepTime(dt, physicsSettings.mTimeBeforeSleep);
		}
		else
			context.mCanSleep = ECanSleep.CannotSleep;

		// If SkinVertices is not called after this then don't use the previous position as the skin is static
		_skinStatePreviousPositionValid = false;

		// Reset force accumulator
		ResetForce();
	}

	/// <summary>
	/// Start the first solver iteration
	/// </summary>
	internal void StartFirstIteration(SoftBodyUpdateContext context)
	{
		// Start the first iteration
#if JPH_ENABLE_ASSERTS
		uint iteration = Interlocked.Add(ref context.mNextIteration, 1) - 1;
#else
		Interlocked.Add(ref context.mNextIteration, 1);
#endif
#if JPH_ENABLE_ASSERTS
		JPH.Assert(iteration == 0);
#endif
		StartNextIteration(context);
		Volatile.Write(ref Unsafe.As<SoftBodyUpdateContext.EState, int>(ref context.mState), (int)SoftBodyUpdateContext.EState.ApplyConstraints);
	}

	/// <summary>
	/// Executes tasks that need to run on the start of an iteration (i.e. the stuff that can't run in parallel)
	/// </summary>
	internal void StartNextIteration(SoftBodyUpdateContext context)
	{
		ApplyPressure(context);

		IntegratePositions(context);
	}

	/// <summary>
	/// Helper function for ParallelUpdate that works on batches of collision planes
	/// </summary>
	internal EStatus ParallelDetermineCollisionPlanes(SoftBodyUpdateContext context)
	{
		// Do a relaxed read first to see if there is any work to do (this prevents us from doing expensive atomic operations and also prevents us from continuously incrementing the counter and overflowing it)
		uint numVertices = (uint)_vertices.Count;
		if (Volatile.Read(ref context.mNextCollisionVertex) < numVertices)
		{
			// Fetch next batch of vertices to process
			uint nextVertex = Interlocked.Add(ref context.mNextCollisionVertex, SoftBodyUpdateContext.cVertexCollisionBatch) - SoftBodyUpdateContext.cVertexCollisionBatch;
			if (nextVertex < numVertices)
			{
				// Process collision planes
				uint numVerticesToProcess = (numVertices - nextVertex < SoftBodyUpdateContext.cVertexCollisionBatch ? numVertices - nextVertex : SoftBodyUpdateContext.cVertexCollisionBatch);
				DetermineCollisionPlanes(nextVertex, numVerticesToProcess);
				uint verticesProcessed = Interlocked.Add(ref context.mNumCollisionVerticesProcessed, SoftBodyUpdateContext.cVertexCollisionBatch) - SoftBodyUpdateContext.cVertexCollisionBatch + numVerticesToProcess;
				if (verticesProcessed >= numVertices)
				{
					// Determine next state
					if (_collidingSensors.Count == 0)
						StartFirstIteration(context);
					else
						Volatile.Write(ref Unsafe.As<SoftBodyUpdateContext.EState, int>(ref context.mState), (int)SoftBodyUpdateContext.EState.DetermineSensorCollisions);
				}
				return EStatus.DidWork;
			}
		}

		return EStatus.NoWork;
	}

	/// <summary>
	/// Helper function for ParallelUpdate that works on sensor collisions
	/// </summary>
	internal EStatus ParallelDetermineSensorCollisions(SoftBodyUpdateContext context)
	{
		// Do a relaxed read to see if there are more sensors to process
		if (Volatile.Read(ref context.mNextSensorIndex) < _numSensors)
		{
			// Fetch next sensor to process
			uint sensorIndex = Interlocked.Add(ref context.mNextSensorIndex, 1) - 1;
			if (sensorIndex < _numSensors)
			{
				// Process this sensor
				DetermineSensorCollisions(_collidingSensors[(int)sensorIndex]);

				// Determine next state
				uint sensorsProcessed = Interlocked.Add(ref context.mNumSensorsProcessed, 1) - 1 + 1;
				if (sensorsProcessed >= _numSensors)
					StartFirstIteration(context);
				return EStatus.DidWork;
			}
		}

		return EStatus.NoWork;
	}

	/// <summary>
	/// Helper function for ParallelUpdate that works on batches of constraints
	/// </summary>
	internal EStatus ParallelApplyConstraints(SoftBodyUpdateContext context, in PhysicsSettings physicsSettings)
	{
		uint numGroups = (uint)_settings._updateGroups.Count;
		JPH.Assert(numGroups > 0, "SoftBodySharedSettings::Optimize should have been called!");
		--numGroups; // Last group is the non-parallel group, we don't want to execute it in parallel

		// Do a relaxed read first to see if there is any work to do (this prevents us from doing expensive atomic operations and also prevents us from continuously incrementing the counter and overflowing it)
		uint nextGroup = Volatile.Read(ref context.mNextConstraintGroup);
		if (nextGroup < numGroups || (numGroups == 0 && nextGroup == 0))
		{
			// Fetch the next group process
			nextGroup = Interlocked.Add(ref context.mNextConstraintGroup, 1) - 1;
			if (nextGroup < numGroups || (numGroups == 0 && nextGroup == 0))
			{
				uint numGroupsProcessed = 0;
				if (numGroups > 0)
				{
					// Process this group
					ProcessGroup(context, nextGroup);

					// Increment total number of groups processed
					numGroupsProcessed = Interlocked.Add(ref context.mNumConstraintGroupsProcessed, 1) - 1 + 1;
				}

				if (numGroupsProcessed >= numGroups)
				{
					// Finish the iteration

					// Process non-parallel group
					ProcessGroup(context, numGroups);

					ApplyCollisionConstraintsAndUpdateVelocities(context);

					uint iteration = Interlocked.Add(ref context.mNextIteration, 1) - 1;
					if (iteration < _numIterations)
					{
						// Start a new iteration
						StartNextIteration(context);

						// Reset group logic
						Volatile.Write(ref context.mNumConstraintGroupsProcessed, 0);
						Volatile.Write(ref context.mNextConstraintGroup, 0);
					}
					else
					{
						// On final iteration we update the state
						UpdateSoftBodyState(context, physicsSettings);

						Volatile.Write(ref Unsafe.As<SoftBodyUpdateContext.EState, int>(ref context.mState), (int)SoftBodyUpdateContext.EState.Done);
						return EStatus.Done;
					}
				}

				return EStatus.DidWork;
			}
		}
		return EStatus.NoWork;
	}

	/// <summary>
	/// Helper function to update a single group of constraints
	/// </summary>
	internal void ProcessGroup(SoftBodyUpdateContext context, uint groupIndex)
	{
		// Determine start and end
		SoftBodySharedSettings.UpdateGroup start = new(); // { 0, 0, 0, 0, 0, 0, 0 }
		ref readonly SoftBodySharedSettings.UpdateGroup prev = ref (groupIndex > 0 ? ref CollectionsMarshal.AsSpan(_settings._updateGroups)[(int)groupIndex - 1] : ref start);
		ref readonly SoftBodySharedSettings.UpdateGroup current = ref CollectionsMarshal.AsSpan(_settings._updateGroups)[(int)groupIndex];

		// Process volume constraints
		ApplyVolumeConstraints(context, prev.mVolumeEndIndex, current.mVolumeEndIndex);

		// Process bend constraints
		ApplyDihedralBendConstraints(context, prev.mDihedralBendEndIndex, current.mDihedralBendEndIndex);

		// Process skinned constraints
		ApplySkinConstraints(context, prev.mSkinnedEndIndex, current.mSkinnedEndIndex);

		// Process edges
		ApplyEdgeConstraints(context, prev.mEdgeEndIndex, current.mEdgeEndIndex);

		// Process rods
		ApplyRodStretchShearConstraints(context, prev.mRodStretchShearEndIndex, current.mRodStretchShearEndIndex);
		ApplyRodBendTwistConstraints(context, prev.mRodBendTwistEndIndex, current.mRodBendTwistEndIndex);

		// Process LRA constraints
		ApplyLRAConstraints(prev.mLRAEndIndex, current.mLRAEndIndex);
	}

	/// <summary>
	/// Returns 6 times the volume of the soft body
	/// </summary>
	internal float GetVolumeTimesSix()
	{
		float sixVolume = 0.0f;
		foreach (ref readonly SoftBodySharedSettings.Face f in CollectionsMarshal.AsSpan(_settings.mFaces))
		{
			Vec3 x1 = _vertices[(int)f.mVertex[0]].mPosition;
			Vec3 x2 = _vertices[(int)f.mVertex[1]].mPosition;
			Vec3 x3 = _vertices[(int)f.mVertex[2]].mPosition;
			sixVolume += x1.Cross(x2).Dot(x3); // We pick zero as the origin as this is the center of the bounding box so should give good accuracy
		}
		return sixVolume;
	}

#if JPH_DEBUG_RENDERER
	internal delegate uint GetEndIndex(in SoftBodySharedSettings.UpdateGroup group);

	/// <summary>
	/// Helper function to draw constraints
	/// </summary>
	internal void DrawConstraints(ESoftBodyConstraintColor constraintColor, GetEndIndex getEndIndex, Action<uint, Color> drawConstraint, ColorArg baseColor)
	{
		uint start = 0;
		for (uint i = 0; i < (uint)_settings._updateGroups.Count; ++i)
		{
			uint end = getEndIndex(_settings._updateGroups[(int)i]);

			Color base_color;
			if (constraintColor != ESoftBodyConstraintColor.ConstraintType)
				base_color = Color.sGetDistinctColor((int)((uint)_settings._updateGroups.Count - i - 1)); // Ensure that color 0 is always the last group
			else
				base_color = baseColor;

			for (uint idx = start; idx < end; ++idx)
			{
				Color color = constraintColor == ESoftBodyConstraintColor.ConstraintOrder ? base_color * ((float)(idx - start) / (end - start)) : base_color;
				drawConstraint(idx, color);
			}

			start = end;
		}
	}
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// Configuration of the particles and constraints
	/// </summary>
	internal SoftBodySharedSettings _settings;
	/// <summary>
	/// Current state of all vertices in the simulation
	/// </summary>
	internal List<SoftBodyVertex> _vertices = new();
	/// <summary>
	/// Current state of all rods in the simulation
	/// </summary>
	internal List<RodState> _rodStates = new();
	/// <summary>
	/// List of colliding shapes retrieved during the last update
	/// </summary>
	internal List<CollidingShape> _collidingShapes = new();
	/// <summary>
	/// List of colliding sensors retrieved during the last update
	/// </summary>
	internal List<CollidingSensor> _collidingSensors = new();
	/// <summary>
	/// List of skinned positions (1-on-1 with mVertices but only those that are used by the skinning constraints are filled in)
	/// </summary>
	internal List<SkinState> _skinState = new();
	/// <summary>
	/// The matrix that transforms mSkinState to world space
	/// </summary>
	internal RMat44 _skinStateTransform = RMat44.sIdentity();
	/// <summary>
	/// Bounding box of all vertices
	/// </summary>
	internal AABox _localBounds = new();
	/// <summary>
	/// Predicted bounding box for all vertices using extrapolation of velocity by last step delta time
	/// </summary>
	internal AABox _localPredictedBounds = new();
	/// <summary>
	/// Number of solver iterations
	/// </summary>
	internal uint32 _numIterations;
	/// <summary>
	/// Workaround for TSAN false positive: store mCollidingSensors.size() in a separate variable.
	/// </summary>
	internal uint _numSensors;
	/// <summary>
	/// n * R * T, amount of substance * ideal gas constant * absolute temperature, see https://en.wikipedia.org/wiki/Pressure
	/// </summary>
	internal float _pressure;
	/// <summary>
	/// Multiplier applied to Skinned::mMaxDistance to allow tightening or loosening of the skin constraints
	/// </summary>
	internal float _skinnedMaxDistanceMultiplier = 1.0f;
	/// <summary>
	/// How big the particles are, can be used to push the vertices a little bit away from the surface of other bodies to prevent z-fighting
	/// </summary>
	internal float _vertexRadius = 0.0f;
	/// <summary>
	/// Update the position of the body while simulating (set to false for something that is attached to the static world)
	/// </summary>
	internal bool _updatePosition;
	/// <summary>
	/// If the faces in this soft body should be treated as double sided for the purpose of collision detection (ray cast / collide shape / cast shape)
	/// </summary>
	internal bool _facesDoubleSided;
	/// <summary>
	/// True if the soft body has collided with anything in the last update
	/// </summary>
	internal bool _needContactCallback = false;
	/// <summary>
	/// If skin constraints are enabled
	/// </summary>
	internal bool _enableSkinConstraints = true;
	/// <summary>
	/// True if the skinning was updated in the last update so that the previous position of the skin state is valid
	/// </summary>
	internal bool _skinStatePreviousPositionValid = false;
}
