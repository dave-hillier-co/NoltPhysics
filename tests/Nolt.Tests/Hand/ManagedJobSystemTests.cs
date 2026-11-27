// SPDX-License-Identifier: MIT
using System.Collections.Concurrent;
using System.Threading.Tasks;

namespace Nolt.Tests.Hand;

public class ManagedJobSystemTests
{
	private static JobSystemManaged Create(int workers, uint barriers = 16) => new JobSystemManagedThreadPool(8, barriers, workers);

	private static void Timed(Action action)
	{
		Task task = Task.Factory.StartNew(action, TaskCreationOptions.LongRunning);
		Xunit.Assert.True(task.Wait(TimeSpan.FromSeconds(45)), "Scheduler contract timed out.");
	}

	[Theory]
	[InlineData(0)]
	[InlineData(1)]
	[InlineData(4)]
	public void DynamicGraphsPublishWritesAndRetainHandleIdentity(int workers)
	{
		Timed(() =>
		{
			using JobSystemManaged system = Create(workers);
			JobSystem.Barrier barrier = system.CreateBarrier();
			JobSystem.JobHandle retained = null;
			for (int round = 0; round < 200; ++round)
			{
				int[] writes = new int[24];
				int observed = 0;
				JobSystem.JobHandle end = system.CreateJob("End", Color.sBlue, () =>
				{
					for (int i = 0; i < writes.Length; ++i)
						observed += writes[i];
				}, (uint)writes.Length);
				barrier.AddJob(end);
				JobSystem.JobHandle parent = system.CreateJob("Parent", Color.sRed, () =>
				{
					for (int i = 0; i < writes.Length; ++i)
					{
						int index = i;
						barrier.AddJob(system.CreateJob("Child", Color.sGreen, () =>
						{
							Interlocked.Increment(ref writes[index]);
							end.RemoveDependency();
						}));
					}
				}, 1);
				barrier.AddJob(parent);
				parent.RemoveDependency();
				system.WaitForJobs(barrier);
				Xunit.Assert.Equal(writes.Length, observed);
				Xunit.Assert.All(writes, value => Xunit.Assert.Equal(1, value));
				Xunit.Assert.True(parent.IsDone() && end.IsDone());
				retained ??= new JobSystem.JobHandle(end);
				Xunit.Assert.True(retained.IsDone());
			}
			system.DestroyBarrier(barrier);
		});
	}

	[Fact]
	public void MultipleHelpingCallersRespectSystemConcurrency()
	{
		Timed(() =>
		{
			using JobSystemManaged system = Create(2);
			const int callers = 8;
			JobSystem.Barrier[] barriers = new JobSystem.Barrier[callers];
			JobSystem.JobHandle[][] handles = new JobSystem.JobHandle[callers][];
			int active = 0, maximum = 0, completed = 0;
			using ManualResetEventSlim start = new ManualResetEventSlim();
			Thread[] waiters = new Thread[callers];
			for (int i = 0; i < callers; ++i)
			{
				int index = i;
				barriers[i] = system.CreateBarrier();
				handles[i] = new JobSystem.JobHandle[40];
				system.CreateJobs("Bound", Color.sRed, () =>
				{
					int count = Interlocked.Increment(ref active);
					int old;
					do { old = Volatile.Read(ref maximum); }
					while (count > old && Interlocked.CompareExchange(ref maximum, count, old) != old);
					Thread.Sleep(1);
					Interlocked.Decrement(ref active);
					Interlocked.Increment(ref completed);
				}, handles[i], 1);
				barriers[i].AddJobs(handles[i]);
				waiters[i] = new Thread(() => { start.Wait(); system.WaitForJobs(barriers[index]); });
				waiters[i].Start();
			}
			foreach (JobSystem.JobHandle[] batch in handles)
				JobSystem.JobHandle.sRemoveDependencies(batch);
			start.Set();
			foreach (Thread waiter in waiters)
				Xunit.Assert.True(waiter.Join(TimeSpan.FromSeconds(20)));
			Xunit.Assert.InRange(maximum, 2, system.GetMaxConcurrency());
			Xunit.Assert.Equal(callers * 40, completed);
			foreach (JobSystem.Barrier barrier in barriers)
				system.DestroyBarrier(barrier);
		});
	}

	[Fact]
	public void CallerOnlyWaitDoesNotExecuteUnrelatedJobs()
	{
		Timed(() =>
		{
			using JobSystemManaged system = Create(0);
			int unrelated = 0, related = 0;
			JobSystem.JobHandle ignored = system.CreateJob("Unrelated", Color.sRed, () => ++unrelated);
			JobSystem.Barrier barrier = system.CreateBarrier();
			barrier.AddJob(system.CreateJob("Related", Color.sGreen, () => ++related));
			system.WaitForJobs(barrier);
			system.DestroyBarrier(barrier);
			Xunit.Assert.Equal(1, related);
			Xunit.Assert.Equal(0, unrelated);
			Xunit.Assert.False(ignored.IsDone());
		});
	}

	[Fact]
	public void CompletionBeforeRegistrationAndRepeatedBarrierUse()
	{
		Timed(() =>
		{
			using JobSystemManaged system = Create(4);
			JobSystem.Barrier barrier = system.CreateBarrier();
			for (int round = 0; round < 200; ++round)
			{
				JobSystem.JobHandle job = system.CreateJob("Quick", Color.sRed, () => { });
				Xunit.Assert.True(SpinWait.SpinUntil(job.IsDone, TimeSpan.FromSeconds(5)));
				barrier.AddJob(job);
				system.WaitForJobs(barrier);
			}
			system.DestroyBarrier(barrier);
		});
	}

	[Fact]
	public void ShutdownDrainsDispatchersAndRejectsUnresolvedJobs()
	{
		Timed(() =>
		{
			JobSystemManaged system = Create(3);
			int completed = 0;
			JobSystem.JobHandle pending = system.CreateJob("Unresolved", Color.sRed, () => ++completed, 1);
			for (int i = 0; i < 500; ++i)
				system.CreateJob("Queued", Color.sGreen, () =>
				{
					Interlocked.Increment(ref completed);
					system.CreateJob("Child", Color.sGreen, () => Interlocked.Increment(ref completed));
				});
			system.Dispose();
			Xunit.Assert.Equal(1000, completed);
			Xunit.Assert.False(pending.IsDone());
			Xunit.Assert.Throws<ObjectDisposedException>(() => pending.RemoveDependency());
			Xunit.Assert.Throws<ObjectDisposedException>(() => system.CreateJob("Late", Color.sRed, () => { }));
			system.Dispose();
		});
	}

	[Fact]
	public void WorkerDispatchDoesNotCaptureExecutionContext()
	{
		Timed(() =>
		{
			AsyncLocal<string> context = new AsyncLocal<string>();
			context.Value = "caller";
			using JobSystemManaged system = Create(1);
			string workerValue = "not-run";
			JobSystem.JobHandle job = system.CreateJob("Context", Color.sRed, () => workerValue = context.Value);
			Xunit.Assert.True(SpinWait.SpinUntil(job.IsDone, TimeSpan.FromSeconds(5)));
			Xunit.Assert.Null(workerValue);
			Xunit.Assert.Equal("caller", context.Value);
		});
	}

	[Fact]
	public void NestedCallerWaitCanReenterSingleSlotScheduler()
	{
		Timed(() =>
		{
			using JobSystemManaged system = Create(0);
			JobSystem.Barrier outer = system.CreateBarrier();
			int completed = 0;
			outer.AddJob(system.CreateJob("Outer", Color.sRed, () =>
			{
				JobSystem.Barrier inner = system.CreateBarrier();
				inner.AddJob(system.CreateJob("Inner", Color.sGreen, () => ++completed));
				system.WaitForJobs(inner);
				system.DestroyBarrier(inner);
			}));
			system.WaitForJobs(outer);
			system.DestroyBarrier(outer);
			Xunit.Assert.Equal(1, completed);
		});
	}
}
