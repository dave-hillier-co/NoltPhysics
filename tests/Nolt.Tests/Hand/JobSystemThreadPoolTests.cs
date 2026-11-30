// Compiled once the job system units it builds on are ported: see port/symbols.json.
#if NOLT_HAS_JobSystemThreadPool
// Tests for the hand-written JobSystemThreadPool (src/Nolt/Core/JobSystemThreadPool.cs).

using System.Collections.Concurrent;
using System.Threading.Tasks;

namespace Nolt.Tests.Hand;

public class JobSystemThreadPoolTests
{
	// A hang (a leaked job slot makes AllocateJob stall forever, a lost wake-up makes WaitForJobs block) fails the test instead of blocking the run
	private static void RunWithTimeout(Action action, int seconds = 60)
	{
		Task task = Task.Factory.StartNew(action, TaskCreationOptions.LongRunning);
		Xunit.Assert.True(task.Wait(TimeSpan.FromSeconds(seconds)), "Timed out");
	}

	[Fact]
	public void ManyJobsOnSeveralThreadsRunExactlyOnce()
	{
		RunWithTimeout(() =>
		{
			const int MaxJobs = 127;
			const int NumThreads = 8;
			using JobSystemThreadPool system = new(MaxJobs + 1, 10, NumThreads);
			Xunit.Assert.Equal(NumThreads + 1, system.GetMaxConcurrency());

			int[] values = new int[MaxJobs];
			ConcurrentDictionary<int, bool> threads = new();

			JobSystem.Barrier barrier = system.CreateBarrier();
			for (int i = 0; i < MaxJobs; ++i)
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

			for (int i = 0; i < MaxJobs; ++i)
				Xunit.Assert.Equal(1, values[i]);
			Xunit.Assert.True(threads.Count >= 1);
		});
	}

	[Fact]
	public void CreateJobsRunsEveryJobOnce()
	{
		RunWithTimeout(() =>
		{
			const int NumJobs = 100;
			using JobSystemThreadPool system = new(128, 4, 4);

			int counter = 0;
			JobSystem.JobHandle[] handles = new JobSystem.JobHandle[NumJobs];
			system.CreateJobs("Jobs", Color.sGreen, () => Interlocked.Increment(ref counter), handles);

			JobSystem.Barrier barrier = system.CreateBarrier();
			barrier.AddJobs(handles);
			system.WaitForJobs(barrier);
			system.DestroyBarrier(barrier);

			Xunit.Assert.Equal(NumJobs, Volatile.Read(ref counter));
			foreach (JobSystem.JobHandle h in handles)
				Xunit.Assert.True(h.IsDone());
		});
	}

	[Fact]
	public void ChainRunsInReverseOrder()
	{
		RunWithTimeout(() =>
		{
			const int MaxJobs = 127;
			using JobSystemThreadPool system = new(MaxJobs + 1, 10);

			JobSystem.Barrier barrier = system.CreateBarrier();
			int counter = 1;
			int[] values = new int[MaxJobs];
			JobSystem.JobHandle[] handles = new JobSystem.JobHandle[MaxJobs];
			for (int i = 0; i < MaxJobs; ++i)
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
			handles[MaxJobs - 1].RemoveDependency();

			system.WaitForJobs(barrier);
			system.DestroyBarrier(barrier);

			for (int i = MaxJobs - 1; i >= 0; --i)
				Xunit.Assert.Equal(MaxJobs - i, values[i]);
		});
	}

	[Fact]
	public void JobWithDependenciesRunsOnlyWhenTheyReachZero()
	{
		RunWithTimeout(() =>
		{
			const int NumDependencies = 5;
			using JobSystemThreadPool system = new(16, 4, 3);

			int ran = 0;
			JobSystem.JobHandle job = system.CreateJob("Dependent", Color.sRed, () => Interlocked.Increment(ref ran), NumDependencies);
			for (int i = 0; i < NumDependencies - 1; ++i)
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
			int batchRan = 0;
			for (int i = 0; i < batch.Length; ++i)
			{
				batch[i] = system.CreateJob("Batch", Color.sGreen, () => Interlocked.Increment(ref batchRan), 1);
				batch[i].AddDependency(2);
			}
			JobSystem.JobHandle.sRemoveDependencies(batch, 2);
			Thread.Sleep(5);
			Xunit.Assert.Equal(0, Volatile.Read(ref batchRan));

			JobSystem.Barrier barrier = system.CreateBarrier();
			barrier.AddJobs(batch);
			JobSystem.JobHandle.sRemoveDependencies(batch);
			system.WaitForJobs(barrier);
			system.DestroyBarrier(barrier);
			Xunit.Assert.Equal(batch.Length, Volatile.Read(ref batchRan));
		});
	}

	[Fact]
	public void BarrierWaitsForJobsAddedFromJobs()
	{
		RunWithTimeout(() =>
		{
			const int MaxJobs = 127;
			const int NumIterations = 50;
			const int NumAddedJobs = 4;
			using JobSystemThreadPool system = new(MaxJobs + 1, 10, 4);
			JobSystem.Barrier barrier = system.CreateBarrier();

			for (int iteration = 0; iteration < NumIterations; ++iteration)
			{
				int adderDone = 0;
				int addedJobsDone = 0;

				JobSystem.JobHandle adder = system.CreateJob("Adder", Color.sRed, () =>
				{
					JobSystem.JobHandle[] handles = new JobSystem.JobHandle[NumAddedJobs];
					for (int i = 0; i < NumAddedJobs; ++i)
						handles[i] = system.CreateJob("Added", Color.sGreen, () => Interlocked.Increment(ref addedJobsDone));
					barrier.AddJobs(handles);
					Volatile.Write(ref adderDone, 1);
				}, 1);
				barrier.AddJob(adder);

				Thread starter = new(() =>
				{
					Thread.Sleep(1);
					adder.RemoveDependency();
				});
				starter.Start();

				system.WaitForJobs(barrier);
				int adderFinished = Volatile.Read(ref adderDone);
				int addedFinished = Volatile.Read(ref addedJobsDone);
				starter.Join();

				Xunit.Assert.Equal(1, adderFinished);
				Xunit.Assert.Equal(NumAddedJobs, addedFinished);
			}

			system.DestroyBarrier(barrier);
		});
	}

	[Fact]
	public void BarrierFreesJobsWhenWorkersAreStalled()
	{
		RunWithTimeout(() =>
		{
			const int MaxJobs = 128;
			const int NumIterations = 10;
			const int NumJobs = MaxJobs - 1; // The job system reserves 1 job

			int releaseWorker = 0;
			using JobSystemThreadPool system = new();
			system.SetThreadInitFunction((int _) =>
			{
				while (Volatile.Read(ref releaseWorker) == 0)
					Thread.Sleep(1);
			});
			system.Init(MaxJobs, 10, 1);

			JobSystem.Barrier barrier = system.CreateBarrier();
			int counter = 0;
			for (int iteration = 0; iteration < NumIterations; ++iteration)
			{
				// Fill the job system with jobs, this will run out of jobs if the jobs of the previous iteration have not been freed
				JobSystem.JobHandle[] handles = new JobSystem.JobHandle[NumJobs];
				for (int i = 0; i < NumJobs; ++i)
					handles[i] = system.CreateJob("Job", Color.sRed, () => Interlocked.Increment(ref counter));
				barrier.AddJobs(handles);

				// The worker thread is stalled, so the main thread executes all jobs
				system.WaitForJobs(barrier);
			}

			Xunit.Assert.Equal(NumIterations * NumJobs, Volatile.Read(ref counter));
			system.DestroyBarrier(barrier);

			// Let the worker thread go so that the job system can shut down
			Volatile.Write(ref releaseWorker, 1);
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
			const uint MaxJobs = 32;
			const int NumIterations = 2000;
			const int NumChildren = 12;
			using JobSystemThreadPool system = new(MaxJobs, 4, 6);
			JobSystem.Barrier barrier = system.CreateBarrier();

			long totalJobs = 0;
			for (int iteration = 0; iteration < NumIterations; ++iteration)
			{
				int[] childRuns = new int[NumChildren];
				int finalRuns = 0;
				int finalSawChildren = 0;

				// The final job depends on all children, each child removes one dependency from a worker thread
				JobSystem.JobHandle finalJob = system.CreateJob("Final", Color.sBlue, () =>
				{
					int sum = 0;
					for (int i = 0; i < NumChildren; ++i)
						sum += Volatile.Read(ref childRuns[i]);
					Volatile.Write(ref finalSawChildren, sum);
					Interlocked.Increment(ref finalRuns);
				}, NumChildren);
				barrier.AddJob(finalJob);

				JobSystem.JobHandle[] children = new JobSystem.JobHandle[NumChildren];
				for (int i = 0; i < NumChildren; ++i)
				{
					int index = i;
					children[i] = system.CreateJob("Child", Color.sGreen, () =>
					{
						Interlocked.Increment(ref childRuns[index]);
						finalJob.RemoveDependency();
					});
				}
				barrier.AddJobs(children);

				system.WaitForJobs(barrier);
				totalJobs += NumChildren + 1;

				Xunit.Assert.Equal(1, Volatile.Read(ref finalRuns));
				Xunit.Assert.Equal(NumChildren, Volatile.Read(ref finalSawChildren));
				for (int i = 0; i < NumChildren; ++i)
					Xunit.Assert.Equal(1, Volatile.Read(ref childRuns[i]));
			}

			system.DestroyBarrier(barrier);
			Xunit.Assert.True(totalJobs > 100 * MaxJobs);
		}, 120);
	}

	// Jobs that are not added to a barrier are freed by the worker threads once they have run
	[Fact]
	public void StressFireAndForgetJobs()
	{
		RunWithTimeout(() =>
		{
			const uint MaxJobs = 16;
			const int NumJobs = 20000;
			using JobSystemThreadPool system = new(MaxJobs, 1, 4);

			int counter = 0;
			for (int i = 0; i < NumJobs; ++i)
				system.CreateJob("Fire", Color.sRed, () => Interlocked.Increment(ref counter));

			while (Volatile.Read(ref counter) != NumJobs)
				Thread.Sleep(1);
		}, 120);
	}

	// Without worker threads the barrier executes the jobs; the slots must still be returned
	[Fact]
	public void NoThreadsBarrierExecutesAndFreesJobs()
	{
		RunWithTimeout(() =>
		{
			const uint MaxJobs = 8;
			const int NumIterations = 500;
			using JobSystemThreadPool system = new(MaxJobs, 2, 0);
			Xunit.Assert.Equal(1, system.GetMaxConcurrency());
			JobSystem.Barrier barrier = system.CreateBarrier();

			int counter = 0;
			for (int iteration = 0; iteration < NumIterations; ++iteration)
			{
				JobSystem.JobHandle second = system.CreateJob("Second", Color.sRed, () => Interlocked.Increment(ref counter), 1);
				JobSystem.JobHandle first = system.CreateJob("First", Color.sRed, () => { Interlocked.Increment(ref counter); second.RemoveDependency(); });
				JobSystem.JobHandle[] more = new JobSystem.JobHandle[(int)MaxJobs - 2];
				system.CreateJobs("More", Color.sGreen, () => Interlocked.Increment(ref counter), more);
				barrier.AddJob(first);
				barrier.AddJob(second);
				barrier.AddJobs(more);
				system.WaitForJobs(barrier);
				Xunit.Assert.True(first.IsDone() && second.IsDone());
			}

			Xunit.Assert.Equal(NumIterations * (int)MaxJobs, Volatile.Read(ref counter));
			system.DestroyBarrier(barrier);
		});
	}

	[Fact]
	public void ThreadInitAndExitFunctionsAreCalled()
	{
		RunWithTimeout(() =>
		{
			const int NumThreads = 5;
			ConcurrentDictionary<int, int> initCalls = new();
			ConcurrentDictionary<int, int> exitCalls = new();
			ConcurrentDictionary<int, string> names = new();

			JobSystemThreadPool system = new();
			system.SetThreadInitFunction((int index) =>
			{
				initCalls.AddOrUpdate(index, 1, (int _, int v) => v + 1);
				names[index] = Thread.CurrentThread.Name;
			});
			system.SetThreadExitFunction((int index) => exitCalls.AddOrUpdate(index, 1, (int _, int v) => v + 1));
			system.Init(64, 2, NumThreads);

			while (initCalls.Count < NumThreads)
				Thread.Sleep(1);
			Xunit.Assert.Empty(exitCalls);

			system.Dispose();

			for (int i = 0; i < NumThreads; ++i)
			{
				Xunit.Assert.Equal(1, initCalls[i]);
				Xunit.Assert.Equal(1, exitCalls[i]);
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
			JobSystemThreadPool system = new();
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
