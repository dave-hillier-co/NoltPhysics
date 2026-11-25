// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class JobSystemTest
{
	[Fact]
	public void TestJobSystemRunJobs()
	{
		// Create job system
		const int cMaxJobs = 127;
		const int cMaxBarriers = 10;
		const int cMaxThreads = 10;
		JobSystemThreadPool system = new JobSystemThreadPool(cMaxJobs + 1 /* Job system reserves 1 job, see documentation */, cMaxBarriers, cMaxThreads);

		// Create array of zeros
		Span<uint32> values = stackalloc uint32[cMaxJobs];
		for (int i = 0; i < cMaxJobs; ++i)
			Volatile.Write(ref values[i], 0);

		// Create a barrier
		JobSystem.Barrier barrier = system.CreateBarrier();

		// Create jobs that will increment all values
		for (int i = 0; i < cMaxJobs; ++i)
		{
			// PORT-TODO(other): the job lambda captures the span 'values' and the loop variable 'i' by value; needs a local function and a by-value copy of 'i'
			JobHandle handle = system.CreateJob("JobTest", Color.sRed, () => { Interlocked.Add(ref values[i], 1); });
			barrier.AddJob(handle);
		}

		// Wait for the barrier to complete
		system.WaitForJobs(barrier);

		// Destroy our barrier
		system.DestroyBarrier(barrier);

		// Test all values are 1
		for (int i = 0; i < cMaxJobs; ++i)
			CHECK(Volatile.Read(ref values[i]) == 1);
	}

	[Fact]
	public void TestJobSystemRunChain()
	{
		// Create job system
		const int cMaxJobs = 127;
		const int cMaxBarriers = 10;
		JobSystemThreadPool system = new JobSystemThreadPool(cMaxJobs + 1 /* Job system reserves 1 job, see documentation */, cMaxBarriers);

		// Create a barrier
		JobSystem.Barrier barrier = system.CreateBarrier();

		// Counter that keeps track of order in which jobs ran
		uint32 counter = 1;

		// Create array of zeros
		Span<uint32> values = stackalloc uint32[cMaxJobs];
		for (int i = 0; i < cMaxJobs; ++i)
			Volatile.Write(ref values[i], 0);

		// Create jobs that will set sequence number
		JobHandle[] handles = new JobHandle[cMaxJobs];
		for (int i = 0; i < cMaxJobs; ++i)
		{
			// PORT-TODO(other): the job lambda captures the span 'values' and the loop variable 'i' by value; needs a local function and a by-value copy of 'i'
			handles[i] = system.CreateJob("JobTestChain", Color.sRed, () => {
				// Set sequence number
				Volatile.Write(ref values[i], Interlocked.Add(ref counter, 1) - 1);

				// Start previous job
				if (i > 0)
					handles[i - 1].RemoveDependency();
			}, 1);

			barrier.AddJob(handles[i]);
		}

		// Start the last job
		handles[cMaxJobs - 1].RemoveDependency();

		// Wait for the barrier to complete
		system.WaitForJobs(barrier);

		// Destroy our barrier
		system.DestroyBarrier(barrier);

		// Test jobs were executed in reverse order
		for (int i = cMaxJobs - 1; i >= 0; --i)
			CHECK(Volatile.Read(ref values[i]) == cMaxJobs - i);
	}

	// Tests that jobs added to a barrier from within a job don't cause the barrier to release too early. See issue #2198.
	// Note that this only used to fail when explicitly putting a sleep inside JobSystemWithBarrier as specified in the issue.
	private const int TestJobSystemCheckBarrierDoesNotReleaseWaitEarly_cMaxJobs = 127;
	private const int TestJobSystemCheckBarrierDoesNotReleaseWaitEarly_cMaxBarriers = 10;
	private const int TestJobSystemCheckBarrierDoesNotReleaseWaitEarly_cNumThreads = 4;
	private const int TestJobSystemCheckBarrierDoesNotReleaseWaitEarly_cNumIterations = 50;
	private const uint32 TestJobSystemCheckBarrierDoesNotReleaseWaitEarly_cNumAddedJobs = 4;
	[Fact]
	public void TestJobSystemCheckBarrierDoesNotReleaseWaitEarly()
	{
		JobSystemThreadPool system = new JobSystemThreadPool(TestJobSystemCheckBarrierDoesNotReleaseWaitEarly_cMaxJobs + 1 /* Job system reserves 1 job, see documentation */, TestJobSystemCheckBarrierDoesNotReleaseWaitEarly_cMaxBarriers, TestJobSystemCheckBarrierDoesNotReleaseWaitEarly_cNumThreads);

		JobSystem.Barrier barrier = system.CreateBarrier();

		for (int iteration = 0; iteration < TestJobSystemCheckBarrierDoesNotReleaseWaitEarly_cNumIterations; ++iteration)
		{
			// Keep track of whether the adder job is done and if its added jobs are done
			bool adder_done = false;
			uint32 added_jobs_done = 0;

			// Job that adds jobs to the barrier. It has a dependency so that it is not executable while the main thread starts waiting,
			// this ensures that it runs on a worker thread rather than on the waiting thread
			JobHandle adder = system.CreateJob("Adder", Color.sRed, () => {
				// Create jobs without dependencies, these are queued immediately and finish on other worker threads
				JobHandle[] handles = new JobHandle[TestJobSystemCheckBarrierDoesNotReleaseWaitEarly_cNumAddedJobs];
				for (int handleIndex = 0; handleIndex < handles.Length; ++handleIndex)
				{
					ref JobHandle h = ref handles[handleIndex];
					h = system.CreateJob("Added", Color.sGreen, () => { Interlocked.Add(ref added_jobs_done, 1); });
				}
				barrier.AddJobs(handles, TestJobSystemCheckBarrierDoesNotReleaseWaitEarly_cNumAddedJobs);

				// Signal that we're done, this is the last thing that this job does
				Volatile.Write(ref adder_done, true);
			}, 1);
			barrier.AddJob(adder);

			// Start the job after the main thread has had time to go to sleep in WaitForJobs
			Thread starter = new Thread(() => {
				Thread.Sleep(TimeSpan.FromMilliseconds(1));
				adder.RemoveDependency();
			});
			starter.Start();

			// Wait for the barrier to complete, this should not return until the adding job and all jobs it added have finished
			system.WaitForJobs(barrier);
			bool adder_finished = Volatile.Read(ref adder_done);
			uint32 added_finished = Volatile.Read(ref added_jobs_done);
			starter.Join();

			// Check that all jobs have finished, if not the barrier has released too early
			CHECK(adder_finished);
			CHECK(added_finished == TestJobSystemCheckBarrierDoesNotReleaseWaitEarly_cNumAddedJobs);
		}

		system.DestroyBarrier(barrier);
	}

	// Tests that jobs that were executed by a barrier are freed when the barrier wait returns, even if no worker thread got to remove them from the queue. See issue #2231.
	private const int TestJobSystemBarrierFreesJobsWhenWorkersAreStalled_cMaxJobs = 128;
	private const int TestJobSystemBarrierFreesJobsWhenWorkersAreStalled_cMaxBarriers = 10;
	private const int TestJobSystemBarrierFreesJobsWhenWorkersAreStalled_cNumIterations = 10;
	private const int TestJobSystemBarrierFreesJobsWhenWorkersAreStalled_cNumJobs = TestJobSystemBarrierFreesJobsWhenWorkersAreStalled_cMaxJobs - 1; // The job system reserves 1 job, see documentation
	[Fact]
	public void TestJobSystemBarrierFreesJobsWhenWorkersAreStalled()
	{
		// Create a job system with a single worker thread that doesn't pick up any jobs until we tell it to
		bool release_worker = false;
		JobSystemThreadPool system = new JobSystemThreadPool();
		system.SetThreadInitFunction((int _) => {
			while (!Volatile.Read(ref release_worker))
				Thread.Sleep(TimeSpan.FromMilliseconds(1));
		});
		system.Init(TestJobSystemBarrierFreesJobsWhenWorkersAreStalled_cMaxJobs, TestJobSystemBarrierFreesJobsWhenWorkersAreStalled_cMaxBarriers, 1);

		JobSystem.Barrier barrier = system.CreateBarrier();

		uint32 counter = 0;
		for (int iteration = 0; iteration < TestJobSystemBarrierFreesJobsWhenWorkersAreStalled_cNumIterations; ++iteration)
		{
			// Fill the job system with jobs, this will run out of jobs if the jobs of the previous iteration have not been freed
			JobHandle[] handles = new JobHandle[TestJobSystemBarrierFreesJobsWhenWorkersAreStalled_cNumJobs];
			for (int handleIndex = 0; handleIndex < handles.Length; ++handleIndex)
			{
				ref JobHandle h = ref handles[handleIndex];
				h = system.CreateJob("Job", Color.sRed, () => { Interlocked.Add(ref counter, 1); });
			}
			barrier.AddJobs(handles, TestJobSystemBarrierFreesJobsWhenWorkersAreStalled_cNumJobs);

			// The worker thread is stalled, so the main thread executes all jobs
			system.WaitForJobs(barrier);
		}

		CHECK(Volatile.Read(ref counter) == TestJobSystemBarrierFreesJobsWhenWorkersAreStalled_cNumIterations * TestJobSystemBarrierFreesJobsWhenWorkersAreStalled_cNumJobs);

		system.DestroyBarrier(barrier);

		// Let the worker thread go so that the job system can shut down
		Volatile.Write(ref release_worker, true);
	}
}
