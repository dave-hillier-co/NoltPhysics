// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Diagnostics;
using System.Globalization;

namespace Nolt;

// Tests the contact listener callbacks
public class ContactListenerImpl : ContactListener
{
	// See: ContactListener
	public override ValidateResult OnContactValidate(Body inBody1, Body inBody2, RVec3Arg inBaseOffset, in CollideShapeResult inCollisionResult)
	{
		// Check ordering contract between body 1 and body 2
		bool contract = inBody1.GetMotionType() >= inBody2.GetMotionType()
			|| (inBody1.GetMotionType() == inBody2.GetMotionType() && inBody1.ID < inBody2.ID);
		if (!contract)
			Debugger.Break();

		ValidateResult result;
		if (mNext != null)
			result = mNext.OnContactValidate(inBody1, inBody2, inBaseOffset, inCollisionResult);
		else
			result = base.OnContactValidate(inBody1, inBody2, inBaseOffset, inCollisionResult);

		RVec3 contact_point = inBaseOffset + inCollisionResult.ContactPointOn1;
		DebugRenderer.Instance.DrawArrow(contact_point, contact_point - inCollisionResult.PenetrationAxis.NormalizedOr(Vec3.Zero()), Color.Blue, 0.05f);

		Trace($"Validate {inBody1.ID.Index} and {inBody2.ID.Index} result {(int)result}");

		return result;
	}

	public override void OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		// Expect bodies to be sorted
		if (!(inBody1.ID < inBody2.ID))
			Debugger.Break();

		Trace(string.Create(CultureInfo.InvariantCulture, $"Contact added {inBody1.ID.Index} ({inManifold.SubShapeID1.Value:x8}) and {inBody2.ID.Index} ({inManifold.SubShapeID2.Value:x8})"));

		DebugRenderer.Instance.DrawWirePolygon(RMat44.Translation(inManifold.BaseOffset), ref Unsafe.AsRef(in inManifold.RelativeContactPointsOn1), Color.Green, 0.05f);
		DebugRenderer.Instance.DrawWirePolygon(RMat44.Translation(inManifold.BaseOffset), ref Unsafe.AsRef(in inManifold.RelativeContactPointsOn2), Color.Green, 0.05f);
		DebugRenderer.Instance.DrawArrow(inManifold.GetWorldSpaceContactPointOn1(0), inManifold.GetWorldSpaceContactPointOn1(0) + inManifold.WorldSpaceNormal, Color.Green, 0.05f);

		// Insert new manifold into state map
		{
			using var @lock = mStateMutex.EnterScope();
			SubShapeIDPair key = new SubShapeIDPair(inBody1.ID, inManifold.SubShapeID1, inBody2.ID, inManifold.SubShapeID2);
			if (mState.find(key) != mState.end())
				Debugger.Break(); // Added contact that already existed
			mState[key] = new ValueTuple<RVec3, ContactPoints>(inManifold.BaseOffset, inManifold.RelativeContactPointsOn1);
		}

		if (mNext != null)
			mNext.OnContactAdded(inBody1, inBody2, inManifold, ref ioSettings);
	}

	public override void OnContactPersisted(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		// Expect bodies to be sorted
		if (!(inBody1.ID < inBody2.ID))
			Debugger.Break();

		Trace(string.Create(CultureInfo.InvariantCulture, $"Contact persisted {inBody1.ID.Index} ({inManifold.SubShapeID1.Value:x8}) and {inBody2.ID.Index} ({inManifold.SubShapeID2.Value:x8})"));

		DebugRenderer.Instance.DrawWirePolygon(RMat44.Translation(inManifold.BaseOffset), ref Unsafe.AsRef(in inManifold.RelativeContactPointsOn1), Color.Yellow, 0.05f);
		DebugRenderer.Instance.DrawWirePolygon(RMat44.Translation(inManifold.BaseOffset), ref Unsafe.AsRef(in inManifold.RelativeContactPointsOn2), Color.Yellow, 0.05f);
		DebugRenderer.Instance.DrawArrow(inManifold.GetWorldSpaceContactPointOn1(0), inManifold.GetWorldSpaceContactPointOn1(0) + inManifold.WorldSpaceNormal, Color.Yellow, 0.05f);

		// Update existing manifold in state map
		{
			using var @lock = mStateMutex.EnterScope();
			SubShapeIDPair key = new SubShapeIDPair(inBody1.ID, inManifold.SubShapeID1, inBody2.ID, inManifold.SubShapeID2);
			var i = mState.find(key);
			if (i != mState.end())
				i.GetValue().Item2 = new ValueTuple<RVec3, ContactPoints>(inManifold.BaseOffset, inManifold.RelativeContactPointsOn1);
			else
				Debugger.Break(); // Persisted contact that didn't exist
		}

		if (mNext != null)
			mNext.OnContactPersisted(inBody1, inBody2, inManifold, ref ioSettings);
	}

	public override void OnContactRemoved(in SubShapeIDPair inSubShapePair)
	{
		// Expect bodies to be sorted
		if (!(inSubShapePair.Body1ID < inSubShapePair.Body2ID))
			Debugger.Break();

		Trace(string.Create(CultureInfo.InvariantCulture, $"Contact removed {inSubShapePair.Body1ID.Index} ({inSubShapePair.SubShapeID1.Value:x8}) and {inSubShapePair.Body2ID.Index} ({inSubShapePair.SubShapeID2.Value:x8})"));

		// Update existing manifold in state map
		{
			using var @lock = mStateMutex.EnterScope();
			var i = mState.find(inSubShapePair);
			if (i != mState.end())
				mState.erase(i);
			else
				Debugger.Break(); // Removed contact that didn't exist
		}

		if (mNext != null)
			mNext.OnContactRemoved(inSubShapePair);
	}

	private readonly struct SubShapeIDPairLess : ILess<SubShapeIDPair>
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(SubShapeIDPair inLHS, SubShapeIDPair inRHS) => inLHS < inRHS;
	}

	// Saving / restoring state for replay
	public void SaveState(StateRecorder inStream)
	{
		// Write length
		uint32 length = (uint32)mState.size();
		inStream.Write(length);

		// Get and sort keys
		List<SubShapeIDPair> keys = new List<SubShapeIDPair>();
		foreach (ref (SubShapeIDPair, ValueTuple<RVec3, ContactPoints>) kv in mState)
			keys.Add(kv.Item1);
		QuickSort(CollectionsMarshal.AsSpan(keys), 0, keys.Count, new SubShapeIDPairLess());

		// Write key value pairs
		foreach (SubShapeIDPair k in keys)
		{
			// Write key
			inStream.Write(k);

			// Write value
			ref readonly ValueTuple<RVec3, ContactPoints> sp = ref mState.find(k).GetValue().Item2;
			inStream.Write(sp.Item1);
			inStream.Write((uint32)sp.Item2.Count);
			inStream.WriteBytes(MemoryMarshal.AsBytes(sp.Item2.AsSpan()));
		}
	}

	public void RestoreState(StateRecorder inStream)
	{
		Trace("Restore Contact State");

		// Read length
		uint32 length = default;
		if (inStream.IsValidating)
			length = (uint32)mState.size();
		inStream.Read(ref length);

		List<SubShapeIDPair> keys = new List<SubShapeIDPair>();

		// Clear the state and remember the old state for validation
		UnorderedMap<SubShapeIDPair, ValueTuple<RVec3, ContactPoints>> old_state = new UnorderedMap<SubShapeIDPair, ValueTuple<RVec3, ContactPoints>>();
		old_state.swap(mState);

		// Prepopulate keys and values with current values if we're validating
		if (inStream.IsValidating)
		{
			// Get and sort keys
			foreach ((SubShapeIDPair, ValueTuple<RVec3, ContactPoints>) kv in old_state)
				keys.Add(kv.Item1);
			QuickSort(CollectionsMarshal.AsSpan(keys), 0, keys.Count, new SubShapeIDPairLess());
		}

		// Ensure we have the correct size
		keys.Resize((int)length);

		for (size_t i = 0; i < length; ++i)
		{
			// Read key
			SubShapeIDPair key = new SubShapeIDPair();
			if (inStream.IsValidating)
				key = keys[(int)i];
			inStream.Read(ref key);

			ValueTuple<RVec3, ContactPoints> sp = new ValueTuple<RVec3, ContactPoints>();
			if (inStream.IsValidating)
				sp = old_state[key];

			// Read offset
			inStream.Read(ref sp.Item1);

			// Read num contact points
			uint32 num_contacts = default;
			if (inStream.IsValidating)
				num_contacts = (uint32)old_state[key].Item2.Count;
			inStream.Read(ref num_contacts);

			// Read contact points
			sp.Item2.resize((int)num_contacts);
			inStream.ReadBytes(MemoryMarshal.AsBytes(sp.Item2.AsSpan()));

			// Store the new value
			mState[key] = sp;
		}
	}

	// Draw the current contact state
	public void DrawState()
	{
		Trace("Draw Contact State");

		using var @lock = mStateMutex.EnterScope();
		foreach (ref (SubShapeIDPair, ValueTuple<RVec3, ContactPoints>) kv in mState)
			foreach (Vec3 v in kv.Item2.Item2)
				DebugRenderer.Instance.DrawWireSphere(kv.Item2.Item1 + v, 0.05f, Color.Red, 1);
	}

	// Ability to defer to the next contact listener after this one handles the callback
	public void SetNextListener(ContactListener inListener)
	{
		mNext = inListener;
	}

	// Map that keeps track of the current state of contacts based on the contact listener callbacks
	// using StatePair = pair<RVec3, ContactPoints>;
	// using StateMap = UnorderedMap<SubShapeIDPair, StatePair>;
	private Lock mStateMutex = new Lock();
	private UnorderedMap<SubShapeIDPair, ValueTuple<RVec3, ContactPoints>> mState = new UnorderedMap<SubShapeIDPair, ValueTuple<RVec3, ContactPoints>>();

	private ContactListener? mNext = null;
}
