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
			|| (inBody1.GetMotionType() == inBody2.GetMotionType() && inBody1.GetID() < inBody2.GetID());
		if (!contract)
			Debugger.Break();

		ValidateResult result;
		if (mNext != null)
			result = mNext.OnContactValidate(inBody1, inBody2, inBaseOffset, inCollisionResult);
		else
			result = base.OnContactValidate(inBody1, inBody2, inBaseOffset, inCollisionResult);

		RVec3 contact_point = inBaseOffset + inCollisionResult.mContactPointOn1;
		DebugRenderer.sInstance.DrawArrow(contact_point, contact_point - inCollisionResult.mPenetrationAxis.NormalizedOr(Vec3.sZero()), Color.sBlue, 0.05f);

		Trace($"Validate {inBody1.GetID().GetIndex()} and {inBody2.GetID().GetIndex()} result {(int)result}");

		return result;
	}

	public override void OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		// Expect bodies to be sorted
		if (!(inBody1.GetID() < inBody2.GetID()))
			Debugger.Break();

		Trace(string.Create(CultureInfo.InvariantCulture, $"Contact added {inBody1.GetID().GetIndex()} ({inManifold.mSubShapeID1.GetValue():x8}) and {inBody2.GetID().GetIndex()} ({inManifold.mSubShapeID2.GetValue():x8})"));

		DebugRenderer.sInstance.DrawWirePolygon(RMat44.sTranslation(inManifold.mBaseOffset), inManifold.mRelativeContactPointsOn1, Color.sGreen, 0.05f);
		DebugRenderer.sInstance.DrawWirePolygon(RMat44.sTranslation(inManifold.mBaseOffset), inManifold.mRelativeContactPointsOn2, Color.sGreen, 0.05f);
		DebugRenderer.sInstance.DrawArrow(inManifold.GetWorldSpaceContactPointOn1(0), inManifold.GetWorldSpaceContactPointOn1(0) + inManifold.mWorldSpaceNormal, Color.sGreen, 0.05f);

		// Insert new manifold into state map
		{
			using var @lock = mStateMutex.EnterScope();
			SubShapeIDPair key = new SubShapeIDPair(inBody1.GetID(), inManifold.mSubShapeID1, inBody2.GetID(), inManifold.mSubShapeID2);
			if (mState.find(key) != mState.end())
				Debugger.Break(); // Added contact that already existed
			mState[key] = new ValueTuple<RVec3, ContactPoints>(inManifold.mBaseOffset, inManifold.mRelativeContactPointsOn1);
		}

		if (mNext != null)
			mNext.OnContactAdded(inBody1, inBody2, inManifold, ioSettings);
	}

	public override void OnContactPersisted(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		// Expect bodies to be sorted
		if (!(inBody1.GetID() < inBody2.GetID()))
			Debugger.Break();

		Trace(string.Create(CultureInfo.InvariantCulture, $"Contact persisted {inBody1.GetID().GetIndex()} ({inManifold.mSubShapeID1.GetValue():x8}) and {inBody2.GetID().GetIndex()} ({inManifold.mSubShapeID2.GetValue():x8})"));

		DebugRenderer.sInstance.DrawWirePolygon(RMat44.sTranslation(inManifold.mBaseOffset), inManifold.mRelativeContactPointsOn1, Color.sYellow, 0.05f);
		DebugRenderer.sInstance.DrawWirePolygon(RMat44.sTranslation(inManifold.mBaseOffset), inManifold.mRelativeContactPointsOn2, Color.sYellow, 0.05f);
		DebugRenderer.sInstance.DrawArrow(inManifold.GetWorldSpaceContactPointOn1(0), inManifold.GetWorldSpaceContactPointOn1(0) + inManifold.mWorldSpaceNormal, Color.sYellow, 0.05f);

		// Update existing manifold in state map
		{
			using var @lock = mStateMutex.EnterScope();
			SubShapeIDPair key = new SubShapeIDPair(inBody1.GetID(), inManifold.mSubShapeID1, inBody2.GetID(), inManifold.mSubShapeID2);
			var i = mState.find(key);
			if (i != mState.end())
				i.GetValue().Item2 = new ValueTuple<RVec3, ContactPoints>(inManifold.mBaseOffset, inManifold.mRelativeContactPointsOn1);
			else
				Debugger.Break(); // Persisted contact that didn't exist
		}

		if (mNext != null)
			mNext.OnContactPersisted(inBody1, inBody2, inManifold, ioSettings);
	}

	public override void OnContactRemoved(in SubShapeIDPair inSubShapePair)
	{
		// Expect bodies to be sorted
		if (!(inSubShapePair.GetBody1ID() < inSubShapePair.GetBody2ID()))
			Debugger.Break();

		Trace(string.Create(CultureInfo.InvariantCulture, $"Contact removed {inSubShapePair.GetBody1ID().GetIndex()} ({inSubShapePair.GetSubShapeID1().GetValue():x8}) and {inSubShapePair.GetBody2ID().GetIndex()} ({inSubShapePair.GetSubShapeID2().GetValue():x8})"));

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
		QuickSort(CollectionsMarshal.AsSpan(keys), 0, keys.Count);

		// Write key value pairs
		foreach (SubShapeIDPair k in keys)
		{
			// Write key
			inStream.Write(k);

			// Write value
			ref readonly ValueTuple<RVec3, ContactPoints> sp = ref mState.find(k).GetValue().Item2;
			inStream.Write(sp.Item1);
			inStream.Write((uint32)sp.Item2.Count);
			// PORT-TODO(memory): WriteBytes takes a ReadOnlySpan<byte> with the count removed; the byte span over sp.Item2 (size() Vec3 elements) is not yet expressed
			inStream.WriteBytes(sp.Item2.data(), sp.Item2.Count * Unsafe.SizeOf<Vec3>());
		}
	}

	public void RestoreState(StateRecorder inStream)
	{
		Trace("Restore Contact State");

		// Read length
		uint32 length = default;
		if (inStream.IsValidating())
			length = (uint32)mState.size();
		inStream.Read(length);

		List<SubShapeIDPair> keys = new List<SubShapeIDPair>();

		// Clear the state and remember the old state for validation
		UnorderedMap<SubShapeIDPair, ValueTuple<RVec3, ContactPoints>> old_state = new UnorderedMap<SubShapeIDPair, ValueTuple<RVec3, ContactPoints>>();
		old_state.swap(mState);

		// Prepopulate keys and values with current values if we're validating
		if (inStream.IsValidating())
		{
			// Get and sort keys
			foreach ((SubShapeIDPair, ValueTuple<RVec3, ContactPoints>) kv in old_state)
				keys.Add(kv.Item1);
			QuickSort(CollectionsMarshal.AsSpan(keys), 0, keys.Count);
		}

		// Ensure we have the correct size
		keys.Resize((int)length);

		for (size_t i = 0; i < length; ++i)
		{
			// Read key
			SubShapeIDPair key = new SubShapeIDPair();
			if (inStream.IsValidating())
				key = keys[(int)i];
			inStream.Read(key);

			ValueTuple<RVec3, ContactPoints> sp = new ValueTuple<RVec3, ContactPoints>();
			if (inStream.IsValidating())
				sp = old_state[key];

			// Read offset
			inStream.Read(sp.Item1);

			// Read num contact points
			uint32 num_contacts = default;
			if (inStream.IsValidating())
				num_contacts = (uint32)old_state[key].Item2.Count;
			inStream.Read(num_contacts);

			// Read contact points
			sp.Item2.Resize((int)num_contacts);
			// PORT-TODO(memory): ReadBytes takes a Span<byte> with the count removed; the byte span over sp.Item2 (num_contacts Vec3 elements) is not yet expressed
			inStream.ReadBytes(sp.Item2.data(), num_contacts * Unsafe.SizeOf<Vec3>());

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
				DebugRenderer.sInstance.DrawWireSphere(kv.Item2.Item1 + v, 0.05f, Color.sRed, 1);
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
