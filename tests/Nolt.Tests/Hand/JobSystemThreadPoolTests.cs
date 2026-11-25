// Compiled once the job system units it builds on are ported: see port/symbols.json.
#if NOLT_HAS_JobSystemThreadPool
// Tests for the hand-written JobSystemThreadPool (src/Nolt/Core/JobSystemThreadPool.cs).

using System.Collections.Concurrent;
using System.Threading.Tasks;

namespace Nolt.Tests.Hand;

public class JobSystemThreadPoolTests
{
	// A hang (a leaked job slot makes AllocateJob stall forever, a lost wake-up makes WaitForJobs block) fails the test instead of blocking the run
	private static void RunWithTimeout(Action inAction, int inSeconds = 60)
	{
		Task task = Task.Factory.StartNew(inAction, TaskCreationOptions.LongRunning);
		Xunit.Assert.True(task.Wait(TimeSpan.FromSeconds(inSeconds)), "Timed out");
	}

	[Fact]
	public void ManyJobsOnSeveralThreadsRunExactlyOnce()
	{
		RunWithTimeout(() =>
		{
			const int cMaxJobs = 127;
			const int cNumThreads = 8;
			using JobSystemThreadPool system = new JobSystemThreadPool(cMaxJobs + 1, 10, cNumThreads);
			Xunit.Assert.Equal(cNumThreads + 1, system.GetMaxConcurrency());

			int[] values = new int[cMaxJobs];
			ConcurrentDictionary<int, bool> threads = new ConcurrentDictionary<int, bool>();

			JobSystem.Barrier barrier = system.CreateBarrier();
			for (int i = 0; i < cMaxJobs; ++i)
			{
				int index = i;
				JobSystem.JobHandle handle = system.CreateJob("JobTest", Color.sRed, () =>
				{
					Interlocked.Increment(ref values[index]);
					threads[Environment.CurrentManagedThreadId] = true;
					Thread.SpinWait(1000);
				});
				barrier.AddJob(handle);
			}
			system.WaitForJobs(barrier);
			system.DestroyBarrier(barrier);

			for (int i = 0; i < cMaxJobs; ++i)
				Xunit.Assert.Equal(1, values[i]);
			Xunit.Assert.True(threads.Count >= 1);
		});
	}

	[Fact]
	public void CreateJobsRunsEveryJobOnce()
	{
		RunWithTimeout(() =>
		{
			const int cNumJobs = 100;
			using JobSystemThreadPool system = new JobSystemThreadPool(128, 4, 4);

			int counter = 0;
			JobSystem.JobHandle[] handles = new JobSystem.JobHandle[cNumJobs];
			system.CreateJobs("Jobs", Color.sGreen, () => Interlocked.Increment(ref counter), handles);

			JobSystem.Barrier barrier = system.CreateBarrier();
			barrier.AddJobs(handles);
			system.WaitForJobs(barrier);
			system.DestroyBarrier(barrier);

			Xunit.Assert.Equal(cNumJobs, Volatile.Read(ref counter));
			foreach (JobSystem.JobHandle h in handles)
				Xunit.Assert.True(h.IsDone());
		});
	}

	[Fact]
	public void ChainRunsInReverseOrder()
	{
		RunWithTimeout(() =>
		{
			const int cMaxJobs = 127;
			using JobSystemThreadPool system = new JobSystemThreadPool(cMaxJobs + 1, 10);

			JobSystem.Barrier barrier = system.CreateBarrier();
			int counter = 1;
			int[] values = new int[cMaxJobs];
			JobSystem.JobHandle[] handles = new JobSystem.JobHandle[cMaxJobs];
			for (int i = 0; i < cMaxJobs; ++i)
			{
				int index = i;
				handles[i] = system.CreateJob("JobTestChain", Color.sRed, () =>
				{
					// Set sequence number
					values[index] = Interlocked.Increment(ref counter) - 1;

					// Start previous job
					if (index > 0)
						handles[index - 1].RemoveDependency();
				}, 1);
				barrier.AddJob(handles[i]);
			}

			// Start the last job
			handles[cMaxJobs - 1].RemoveDependency();

			system.WaitForJobs(barrier);
			system.DestroyBarrier(barrier);

			for (int i = cMaxJobs - 1; i >= 0; --i)
				Xunit.Assert.Equal(cMaxJobs - i, values[i]);
		});
	}

	[Fact]
	public void JobWithDependenciesRunsOnlyWhenTheyReachZero()
	{
		RunWithTimeout(() =>
		{
			const int cNumDependencies = 5;
			using JobSystemThreadPool system = new JobSystemThreadPool(16, 4, 3);

			int ran = 0;
			JobSystem.JobHandle job = system.CreateJob("Dependent", Color.sRed, () => Interlocked.Increment(ref ran), cNumDependencies);
			for (int i = 0; i < cNumDependencies - 1; ++i)
			{
				job.RemoveDependency();
				Thread.Sleep(5);
				Xunit.Assert.Equal(0, Volatile.Read(ref ran));
				Xunit.Assert.False(job.IsDone());
			}

			// The last dependency queues the job on a worker thread
			job.RemoveDependency();
			while (!job.IsDone())
				Thread.Sleep(1);
			Xunit.Assert.Equal(1, Volatile.Read(ref ran));

			// AddDependency before the count reaches zero, then remove them as a batch
			JobSystem.JobHandle[] batch = new JobSystem.JobHandle[4];
			int batch_ran = 0;
			for (int i = 0; i < batch.Length; ++i)
			{
				batch[i] = system.CreateJob("Batch", Color.sGreen, () => Interlocked.Increment(ref batch_ran), 1);
				batch[i].AddDependency(2);
			}
			JobSystem.JobHandle.sRemoveDependencies(batch, 2);
			Thread.Sleep(5);
			Xunit.Assert.Equal(0, Volatile.Read(ref batch_ran));

			JobSystem.Barrier barrier = system.CreateBarrier();
			barrier.AddJobs(batch);
			JobSystem.JobHandle.sRemoveDependencies(batch);
			system.WaitForJobs(barrier);
			system.DestroyBarrier(barrier);
			Xunit.Assert.Equal(batch.Length, Volatile.Read(ref batch_ran));
		});
	}

	[Fact]
	public void BarrierWaitsForJobsAddedFromJobs()
	{
		RunWithTimeout(() =>
		{
			const int cMaxJobs = 127;
			const int cNumIterations = 50;
			const int cNumAddedJobs = 4;
			using JobSystemThreadPool system = new JobSystemThreadPool(cMaxJobs + 1, 10, 4);
			JobSystem.Barrier barrier = system.CreateBarrier();

			for (int iteration = 0; iteration < cNumIterations; ++iteration)
			{
				int adder_done = 0;
				int added_jobs_done = 0;

				JobSystem.JobHandle adder = system.CreateJob("Adder", Color.sRed, () =>
				{
					JobSystem.JobHandle[] handles = new JobSystem.JobHandle[cNumAddedJobs];
					for (int i = 0; i < cNumAddedJobs; ++i)
						handles[i] = system.CreateJob("Added", Color.sGreen, () => Interlocked.Increment(ref added_jobs_done));
					barrier.AddJobs(handles);
					Volatile.Write(ref adder_done, 1);
				}, 1);
				barrier.AddJob(adder);

				Thread starter = new Thread(() =>
				{
					Thread.Sleep(1);
					adder.RemoveDependency();
				});
				starter.Start();

				system.WaitForJobs(barrier);
				int adder_finished = Volatile.Read(ref adder_done);
				int added_finished = Volatile.Read(ref added_jobs_done);
				starter.Join();

				Xunit.Assert.Equal(1, adder_finished);
				Xunit.Assert.Equal(cNumAddedJobs, added_finished);
			}

			system.DestroyBarrier(barrier);
		});
	}

	[Fact]
	public void BarrierFreesJobsWhenWorkersAreStalled()
	{
		RunWithTimeout(() =>
		{
			const int cMaxJobs = 128;
			const int cNumIterations = 10;
			const int cNumJobs = cMaxJobs - 1; // The job system reserves 1 job

			int release_worker = 0;
			using JobSystemThreadPool system = new JobSystemThreadPool();
			system.SetThreadInitFunction((int _) =>
			{
				while (Volatile.Read(ref release_worker) == 0)
					Thread.Sleep(1);
			});
			system.Init(cMaxJobs, 10, 1);

			JobSystem.Barrier barrier = system.CreateBarrier();
			int counter = 0;
			for (int iteration = 0; iteration < cNumIterations; ++iteration)
			{
				// Fill the job system with jobs, this will run out of jobs if the jobs of the previous iteration have not been freed
				JobSystem.JobHandle[] handles = new JobSystem.JobHandle[cNumJobs];
				for (int i = 0; i < cNumJobs; ++i)
					handles[i] = system.CreateJob("Job", Color.sRed, () => Interlocked.Increment(ref counter));
				barrier.AddJobs(handles);

				// The worker thread is stalled, so the main thread executes all jobs
				system.WaitForJobs(barrier);
			}

			Xunit.Assert.Equal(cNumIterations * cNumJobs, Volatile.Read(ref counter));
			system.DestroyBarrier(barrier);

			// Let the worker thread go so that the job system can shut down
			Volatile.Write(ref release_worker, 1);
		});
	}

	// Creates many more jobs over time than there are slots, with dependencies released from worker threads while the
	// waiting thread may execute the same job through the barrier. A slot that is not returned to the free list makes
	// AllocateJob stall forever; a slot freed too early is linked into the queue twice and loses or repeats jobs.
	[Fact]
	public void StressReusesJobSlots()
	{
		RunWithTimeout(() =>
		{
			const uint cMaxJobs = 32;
			const int cNumIterations = 2000;
			const int cNumChildren = 12;
			using JobSystemThreadPool system = new JobSystemThreadPool(cMaxJobs, 4, 6);
			JobSystem.Barrier barrier = system.CreateBarrier();

			long total_jobs = 0;
			for (int iteration = 0; iteration < cNumIterations; ++iteration)
			{
				int[] child_runs = new int[cNumChildren];
				int final_runs = 0;
				int final_saw_children = 0;

				// The final job depends on all children, each child removes one dependency from a worker thread
				JobSystem.JobHandle final_job = system.CreateJob("Final", Color.sBlue, () =>
				{
					int sum = 0;
					for (int i = 0; i < cNumChildren; ++i)
						sum += Volatile.Read(ref child_runs[i]);
					Volatile.Write(ref final_saw_children, sum);
					Interlocked.Increment(ref final_runs);
				}, cNumChildren);
				barrier.AddJob(final_job);

				JobSystem.JobHandle[] children = new JobSystem.JobHandle[cNumChildren];
				for (int i = 0; i < cNumChildren; ++i)
				{
					int index = i;
					children[i] = system.CreateJob("Child", Color.sGreen, () =>
					{
						Interlocked.Increment(ref child_runs[index]);
						final_job.RemoveDependency();
					});
				}
				barrier.AddJobs(children);

				system.WaitForJobs(barrier);
				total_jobs += cNumChildren + 1;

				Xunit.Assert.Equal(1, Volatile.Read(ref final_runs));
				Xunit.Assert.Equal(cNumChildren, Volatile.Read(ref final_saw_children));
				for (int i = 0; i < cNumChildren; ++i)
					Xunit.Assert.Equal(1, Volatile.Read(ref child_runs[i]));
			}

			system.DestroyBarrier(barrier);
			Xunit.Assert.True(total_jobs > 100 * cMaxJobs);
		}, 120);
	}

	// Jobs that are not added to a barrier are freed by the worker threads once they have run
	[Fact]
	public void StressFireAndForgetJobs()
	{
		RunWithTimeout(() =>
		{
			const uint cMaxJobs = 16;
			const int cNumJobs = 20000;
			using JobSystemThreadPool system = new JobSystemThreadPool(cMaxJobs, 1, 4);

			int counter = 0;
			for (int i = 0; i < cNumJobs; ++i)
				system.CreateJob("Fire", Color.sRed, () => Interlocked.Increment(ref counter));

			while (Volatile.Read(ref counter) != cNumJobs)
				Thread.Sleep(1);
		}, 120);
	}

	// Without worker threads the barrier executes the jobs; the slots must still be returned
	[Fact]
	public void NoThreadsBarrierExecutesAndFreesJobs()
	{
		RunWithTimeout(() =>
		{
			const uint cMaxJobs = 8;
			const int cNumIterations = 500;
			using JobSystemThreadPool system = new JobSystemThreadPool(cMaxJobs, 2, 0);
			Xunit.Assert.Equal(1, system.GetMaxConcurrency());
			JobSystem.Barrier barrier = system.CreateBarrier();

			int counter = 0;
			for (int iteration = 0; iteration < cNumIterations; ++iteration)
			{
				JobSystem.JobHandle second = system.CreateJob("Second", Color.sRed, () => Interlocked.Increment(ref counter), 1);
				JobSystem.JobHandle first = system.CreateJob("First", Color.sRed, () => { Interlocked.Increment(ref counter); second.RemoveDependency(); });
				JobSystem.JobHandle[] more = new JobSystem.JobHandle[(int)cMaxJobs - 2];
				system.CreateJobs("More", Color.sGreen, () => Interlocked.Increment(ref counter), more);
				barrier.AddJob(first);
				barrier.AddJob(second);
				barrier.AddJobs(more);
				system.WaitForJobs(barrier);
				Xunit.Assert.True(first.IsDone() && second.IsDone());
			}

			Xunit.Assert.Equal(cNumIterations * (int)cMaxJobs, Volatile.Read(ref counter));
			system.DestroyBarrier(barrier);
		});
	}

	[Fact]
	public void ThreadInitAndExitFunctionsAreCalled()
	{
		RunWithTimeout(() =>
		{
			const int cNumThreads = 5;
			ConcurrentDictionary<int, int> init_calls = new ConcurrentDictionary<int, int>();
			ConcurrentDictionary<int, int> exit_calls = new ConcurrentDictionary<int, int>();
			ConcurrentDictionary<int, string> names = new ConcurrentDictionary<int, string>();

			JobSystemThreadPool system = new JobSystemThreadPool();
			system.SetThreadInitFunction((int inIndex) =>
			{
				init_calls.AddOrUpdate(inIndex, 1, (int _, int v) => v + 1);
				names[inIndex] = Thread.CurrentThread.Name;
			});
			system.SetThreadExitFunction((int inIndex) => exit_calls.AddOrUpdate(inIndex, 1, (int _, int v) => v + 1));
			system.Init(64, 2, cNumThreads);

			while (init_calls.Count < cNumThreads)
				Thread.Sleep(1);
			Xunit.Assert.Empty(exit_calls);

			system.Dispose();

			for (int i = 0; i < cNumThreads; ++i)
			{
				Xunit.Assert.Equal(1, init_calls[i]);
				Xunit.Assert.Equal(1, exit_calls[i]);
				Xunit.Assert.Equal("Worker " + (i + 1), names[i]);
			}
		});
	}

	[Fact]
	public void ShutdownWithIdleThreads()
	{
		RunWithTimeout(() =>
		{
			int exits = 0;
			JobSystemThreadPool system = new JobSystemThreadPool();
			system.SetThreadExitFunction((int _) => Interlocked.Increment(ref exits));
			system.Init(64, 2, 4);

			// Let the threads go idle on the semaphore
			Thread.Sleep(20);
			system.Dispose();
			Xunit.Assert.Equal(4, Volatile.Read(ref exits));

			// Changing the number of threads stops the old ones and starts new ones, also with jobs run in between
			system.SetNumThreads(2);
			Xunit.Assert.Equal(3, system.GetMaxConcurrency());
			int counter = 0;
			JobSystem.Barrier barrier = system.CreateBarrier();
			for (int i = 0; i < 50; ++i)
				barrier.AddJob(system.CreateJob("Job", Color.sRed, () => Interlocked.Increment(ref counter)));
			system.WaitForJobs(barrier);
			system.DestroyBarrier(barrier);
			Xunit.Assert.Equal(50, Volatile.Read(ref counter));

			system.SetNumThreads(3);
			Xunit.Assert.Equal(4, system.GetMaxConcurrency());
			system.Dispose();
			Xunit.Assert.Equal(4 + 2 + 3, Volatile.Read(ref exits));
		});
	}
}
#endif
