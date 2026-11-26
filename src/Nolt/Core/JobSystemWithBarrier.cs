// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Implementation of the Barrier class for a JobSystem
///
/// This class can be used to make it easier to create a new JobSystem implementation that integrates with your own job system.
/// It will implement all functionality relating to barriers, so the only functions that are left to be implemented are:
///
/// * JobSystem::GetMaxConcurrency
/// * JobSystem::CreateJob
/// * JobSystem::FreeJob
/// * JobSystem::QueueJob/QueueJobs
///
/// See instructions in JobSystem for more information on how to implement these.
/// </summary>
public abstract class JobSystemWithBarrier : JobSystem, IDisposable
{
	/// <summary>
	/// Constructs barriers
	/// @see JobSystemWithBarrier::Init
	/// </summary>
	public JobSystemWithBarrier(uint inMaxBarriers)
	{
		Init(inMaxBarriers);
	}

	public JobSystemWithBarrier()
	{
	}

	public virtual void Dispose()
	{
#if JPH_ENABLE_ASSERTS
		for (int b_index = 0; b_index < mMaxBarriers; ++b_index)
			JPH.Assert(!Volatile.Read(ref mBarriers[b_index].mInUse));
#endif // JPH_ENABLE_ASSERTS

		// delete [] mBarriers: the barrier array is reclaimed by the garbage collector
	}

	/// <summary>
	/// Initialize the barriers
	/// @param inMaxBarriers Max number of barriers that can be allocated at any time
	/// </summary>
	public void Init(uint inMaxBarriers)
	{
		JPH.Assert(mBarriers == null); // Already initialized?

		// Init freelist of barriers
		mMaxBarriers = inMaxBarriers;
		mBarriers = new BarrierImpl[inMaxBarriers];
		for (uint b_index = 0; b_index < inMaxBarriers; ++b_index)
			mBarriers[b_index] = new BarrierImpl();
	}

	// See JobSystem
	public override Barrier CreateBarrier()
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CreateBarrier");
#endif

		// Find the first unused barrier
		for (uint32 index = 0; index < mMaxBarriers; ++index)
		{
			bool expected = false;
			if (PortAtomic.CompareExchange(ref mBarriers[index].mInUse, ref expected, true))
				return mBarriers[index];
		}

		return null;
	}

	public override void DestroyBarrier(Barrier inBarrier)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("DestroyBarrier");
#endif

		// Check that no jobs are in the barrier
		JPH.Assert(((BarrierImpl)inBarrier).IsEmpty());

		// Flag the barrier as unused
		bool expected = true;
		PortAtomic.CompareExchange(ref ((BarrierImpl)inBarrier).mInUse, ref expected, false);
		JPH.Assert(expected);
	}

	public override void WaitForJobs(Barrier inBarrier)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("WaitForJobs");
#endif

		// Let our barrier implementation wait for the jobs
		((BarrierImpl)inBarrier).Wait();
	}

	private class BarrierImpl : Barrier, IDisposable
	{
		/// <summary>
		/// Constructor
		/// </summary>
		public BarrierImpl()
		{
			for (int j_index = 0; j_index < mJobs.Length; ++j_index)
				Volatile.Write(ref mJobs[j_index], null);
		}

		public void Dispose()
		{
			JPH.Assert(IsEmpty());
		}

		// See Barrier
		public override void AddJob(JobHandle inJob)
		{
#if JPH_PROFILE_ENABLED
			using var profile = new ProfileMeasurement("AddJob");
#endif

			// First increment mNumToAcquire so that the barrier knows to wait for it. If we do this after SetBarrier, it is possible for
			// the job to finish and call OnJobFinished before we increment mNumToAcquire, which would cause WaitForJobs to return too early.
			Interlocked.Add(ref mNumToAcquire, 1);

			// Set the barrier on the job, this returns true if the barrier was successfully set (otherwise the job is already done and we don't need to add it to our list)
			Job job = inJob.GetPtr();
			if (job.SetBarrier(this))
			{
				bool release_semaphore = false;

				// If the job can be executed we want to release the semaphore an extra time to allow the waiting thread to start executing it
				if (job.CanBeExecuted())
				{
					release_semaphore = true;
					Interlocked.Add(ref mNumToAcquire, 1);
				}

				// Add the job to our job list
#if !NOLT_MANAGED_JOBS
				job.AddRef();
#endif
				uint write_index = Interlocked.Add(ref mJobWriteIndex, 1) - 1;
				while (write_index - Volatile.Read(ref mJobReadIndex) >= cMaxJobs)
				{
					JPH.Assert(false, "Barrier full, stalling!");
					Thread.Sleep(TimeSpan.FromTicks(1000)); // 100 microseconds
				}
				Volatile.Write(ref mJobs[write_index & (cMaxJobs - 1)], job);

				// Notify waiting thread that a new executable job is available
				if (release_semaphore)
					mSemaphore.Release();
			}
			else
			{
				// Job was already done, we didn't add it to the barrier so we need to decrement mNumToAcquire again.
				// Note that this could cause Wait() to hang forever if the job finished in the mean time and the waiting
				// thread looped and is waiting for the semaphore again. However, AddJob can only be called either before
				// Wait is called or from a job that is part of the barrier, in which case that job is guaranteed
				// to wake up the semaphore when it finishes.
				Interlocked.Add(ref mNumToAcquire, -1);
			}
		}

		public override void AddJobs(ReadOnlySpan<JobHandle> inHandles)
		{
#if JPH_PROFILE_ENABLED
			using var profile = new ProfileMeasurement("AddJobs");
#endif

			bool release_semaphore = false;

			for (int handle_index = 0; handle_index < inHandles.Length; ++handle_index)
			{
				JobHandle handle = inHandles[handle_index];

				// First increment mNumToAcquire so that the barrier knows to wait for it. If we do this after SetBarrier, it is possible for
				// the job to finish and call OnJobFinished before we increment mNumToAcquire, which would cause WaitForJobs to return too early.
				Interlocked.Add(ref mNumToAcquire, 1);

				// Set the barrier on the job, this returns true if the barrier was successfully set (otherwise the job is already done and we don't need to add it to our list)
				Job job = handle.GetPtr();
				if (job.SetBarrier(this))
				{
					// If the job can be executed we want to release the semaphore an extra time to allow the waiting thread to start executing it
					if (!release_semaphore && job.CanBeExecuted())
					{
						release_semaphore = true;
						Interlocked.Add(ref mNumToAcquire, 1);
					}

					// Add the job to our job list
#if !NOLT_MANAGED_JOBS
					job.AddRef();
#endif
					uint write_index = Interlocked.Add(ref mJobWriteIndex, 1) - 1;
					while (write_index - Volatile.Read(ref mJobReadIndex) >= cMaxJobs)
					{
						JPH.Assert(false, "Barrier full, stalling!");
						Thread.Sleep(TimeSpan.FromTicks(1000)); // 100 microseconds
					}
					Volatile.Write(ref mJobs[write_index & (cMaxJobs - 1)], job);
				}
				else
				{
					// Job was already done, we didn't add it to the barrier so we need to decrement mNumToAcquire again.
					// Note that this could cause Wait() to hang forever if the job finished in the mean time and the waiting
					// thread looped and is waiting for the semaphore again. However, AddJob can only be called either before
					// Wait is called or from a job that is part of the barrier, in which case that job is guaranteed
					// to wake up the semaphore when it finishes.
					Interlocked.Add(ref mNumToAcquire, -1);
				}
			}

			// Notify waiting thread that a new executable job is available
			if (release_semaphore)
				mSemaphore.Release();
		}

		/// <summary>
		/// Check if there are any jobs in the job barrier
		/// </summary>
		public bool IsEmpty()
		{
			return Volatile.Read(ref mJobReadIndex) == Volatile.Read(ref mJobWriteIndex);
		}

		/// <summary>
		/// Wait for all jobs in this job barrier, while waiting, execute jobs that are part of this barrier on the current thread
		/// </summary>
		public void Wait()
		{
			while (Volatile.Read(ref mNumToAcquire) > 0)
			{
				{
#if JPH_PROFILE_ENABLED
					using var profile = new ProfileMeasurement("Execute Jobs");
#endif

					// Go through all jobs
					bool has_executed;
					do
					{
						has_executed = false;

						// Loop through the jobs and erase jobs from the beginning of the list that are done
						// Note that we use != instead of < for all index comparisons since the indices can wrap around
						while (Volatile.Read(ref mJobReadIndex) != Volatile.Read(ref mJobWriteIndex))
						{
							ref Job job = ref mJobs[Volatile.Read(ref mJobReadIndex) & (cMaxJobs - 1)];
							Job job_ptr = Volatile.Read(ref job); // Acquire so that we see the contents of the job
							if (job_ptr == null || !job_ptr.IsDone())
								break;

							// Job is finished, release it
#if !NOLT_MANAGED_JOBS
							job_ptr.Release();
#endif
							Volatile.Write(ref job, null);
#if NOLT_MANAGED_JOBS
							// DN005: the one barrier waiter exclusively owns the read index.
							Volatile.Write(ref mJobReadIndex, mJobReadIndex + 1);
#else
							Interlocked.Add(ref mJobReadIndex, 1); // Release so that the nullptr store above is ordered before a writer reusing this slot
#endif
						}

						// Loop through the jobs and execute the first executable job
						for (uint index = Volatile.Read(ref mJobReadIndex), end_index = Volatile.Read(ref mJobWriteIndex); index != end_index; ++index)
						{
							ref Job job = ref mJobs[index & (cMaxJobs - 1)];
							Job job_ptr = Volatile.Read(ref job); // Acquire so that we see the contents of the job
							if (job_ptr != null && job_ptr.CanBeExecuted())
							{
								// This will only execute the job if it has not already executed
								job_ptr.Execute();
								has_executed = true;
								break;
							}
						}

					} while (has_executed);
				}

				// Wait for another thread to wake us when either there is more work to do or when all jobs have completed.
				// When there have been multiple releases, we acquire them all at the same time to avoid needlessly spinning on executing jobs.
				// Note that using GetValue is inherently unsafe since we can read a stale value, but this is not an issue here as this is the only
				// place where we acquire the semaphore. Other threads only release it, so we can only read a value that is lower or equal to the actual value.
				int num_to_acquire = (1 < mSemaphore.GetValue() ? mSemaphore.GetValue() : 1);
				mSemaphore.Acquire((uint)num_to_acquire);
				Interlocked.Add(ref mNumToAcquire, -num_to_acquire);
			}

			JPH.Assert(mSemaphore.GetValue() == 0);
			JPH.Assert(Volatile.Read(ref mNumToAcquire) == 0);

			// All jobs should be done now, release them
			while (Volatile.Read(ref mJobReadIndex) != Volatile.Read(ref mJobWriteIndex))
			{
				ref Job job = ref mJobs[Volatile.Read(ref mJobReadIndex) & (cMaxJobs - 1)];
				Job job_ptr = Volatile.Read(ref job); // Acquire so that we see the contents of the job
				JPH.Assert(job_ptr != null && job_ptr.IsDone());
#if !NOLT_MANAGED_JOBS
				job_ptr.Release();
#endif
				Volatile.Write(ref job, null);
#if NOLT_MANAGED_JOBS
				// DN005: the one barrier waiter exclusively owns the read index.
				Volatile.Write(ref mJobReadIndex, mJobReadIndex + 1);
#else
				Interlocked.Add(ref mJobReadIndex, 1); // Release so that the nullptr store above is ordered before a writer reusing this slot
#endif
			}
		}

		/// <summary>
		/// Flag to indicate if a barrier has been handed out
		/// </summary>
		public bool mInUse = false;

		// Called by a Job to mark that it is finished
		internal override void OnJobFinished(Job inJob)
		{
#if JPH_PROFILE_ENABLED
			using var profile = new ProfileMeasurement("OnJobFinished");
#endif

			mSemaphore.Release();
		}

		/// <summary>
		/// Jobs queue for the barrier
		/// </summary>
		protected const uint cMaxJobs = 2048;
		// static_assert(IsPowerOf2(cMaxJobs));	// We do bit operations and require max jobs to be a power of 2

		/// <summary>
		/// List of jobs that are part of this barrier, nullptrs for empty slots
		/// </summary>
		protected Job[] mJobs = new Job[cMaxJobs];

		// Port: alignas(JPH_CACHE_LINE_SIZE) on both indices, expressed as a padded block (see Port/CacheLine.cs)
		private struct JobIndex_Block
		{
			private CacheLineBytes mPadding0;
			/// <summary>
			/// First job that could be valid (modulo cMaxJobs), can be nullptr if other thread is still working on adding the job
			/// </summary>
			public uint mJobReadIndex;
			private CacheLineBytes mPadding1;
			/// <summary>
			/// First job that can be written (modulo cMaxJobs)
			/// </summary>
			public uint mJobWriteIndex;
			private CacheLineBytes mPadding2;
		}

		private JobIndex_Block mJobIndices;
		protected ref uint mJobReadIndex => ref mJobIndices.mJobReadIndex;
		protected ref uint mJobWriteIndex => ref mJobIndices.mJobWriteIndex;

		/// <summary>
		/// Number of times the semaphore has been released, the barrier should acquire the semaphore this many times (written at the same time as mJobWriteIndex so ok to put in same cache line)
		/// </summary>
		protected int mNumToAcquire = 0;

		/// <summary>
		/// Semaphore used by finishing jobs to signal the barrier that they're done
		/// </summary>
		protected Semaphore mSemaphore = new Semaphore();
	}

	/// <summary>
	/// Array of barriers (we keep them constructed all the time since constructing a semaphore/mutex is not cheap)
	/// </summary>
	private uint mMaxBarriers = 0;

	/// <summary>
	/// List of the actual barriers
	/// </summary>
	private BarrierImpl[] mBarriers = null;
}
