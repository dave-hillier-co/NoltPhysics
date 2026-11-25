// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

#if JPH_PROFILE_ENABLED

// class ProfileSample;
// class ProfileThread;

/// <summary>Singleton class for managing profiling information</summary>
public class Profiler
{
	/// <summary>Constructor</summary>
	public Profiler()
	{
		UpdateReferenceTime();
	}

	/// <summary>Increments the frame counter to provide statistics per frame</summary>
	// This function assumes that none of the threads are active while we're dumping the profile,
	// otherwise there will be a race condition on mCurrentSample and the profile data.
	public void NextFrame()
	{
		using var @lock = mLock.EnterScope();

		if (mDump)
		{
			DumpInternal();
			mDump = false;
		}

		foreach (ProfileThread t in mThreads)
			t.mCurrentSample = 0;

		UpdateReferenceTime();
	}

	/// <summary>Dump profiling statistics at the start of the next frame</summary>
	/// <param name="inTag">If not empty, this overrides the auto incrementing number in the filename of the dump file</param>
	public void Dump(string inTag = "")
	{
		mDump = true;
		mDumpTag = inTag;
	}

	/// <summary>Add a thread to be instrumented</summary>
	public void AddThread(ProfileThread inThread)
	{
		using var @lock = mLock.EnterScope();

		mThreads.Add(inThread);
	}

	/// <summary>Remove a thread from being instrumented</summary>
	public void RemoveThread(ProfileThread inThread)
	{
		using var @lock = mLock.EnterScope();

		int i = mThreads.IndexOf(inThread);
		JPH.Assert(i != -1);
		mThreads.RemoveAt(i);
	}

	/// <summary>Get the amount of ticks per second, note that this number will never be fully accurate as the amount of ticks per second may vary with CPU load, so this number is only to be used to give an indication of time for profiling purposes</summary>
	public uint64 GetProcessorTicksPerSecond()
	{
		uint64 ticks = (uint64)System.Diagnostics.Stopwatch.GetTimestamp();
		uint64 micros = (uint64)(System.Diagnostics.Stopwatch.GetTimestamp() * 1000000L / System.Diagnostics.Stopwatch.Frequency);

		return (ticks - mReferenceTick) * 1000000UL / (micros - mReferenceTime);
	}

	/// <summary>Singleton instance</summary>
	public static Profiler? sInstance = null;

	/// <summary>Helper class to freeze ProfileSamples per thread while processing them</summary>
	private struct ThreadSamples
	{
		public string mThreadName;
		// PORT-TODO(type): ProfileSample pointers mSamplesBegin and mSamplesEnd become offsets into mSamples (added here), the owning array
		public ProfileSample[] mSamples;
		public int mSamplesBegin;
		public int mSamplesEnd;
	}

	/// <summary>Helper class to aggregate ProfileSamples</summary>
	private struct Aggregator
	{
		public Aggregator()
		{
		}

		/// <summary>Constructor</summary>
		public Aggregator(string inName)
		{
			mName = inName;
		}

		/// <summary>Accumulate results for a measurement</summary>
		public void AccumulateMeasurement(uint64 inCyclesInCallWithChildren)
		{
			mCallCounter++;
			mTotalCyclesInCallWithChildren += inCyclesInCallWithChildren;
			mMinCyclesInCallWithChildren = (mMinCyclesInCallWithChildren < inCyclesInCallWithChildren ? mMinCyclesInCallWithChildren : inCyclesInCallWithChildren);
			mMaxCyclesInCallWithChildren = (inCyclesInCallWithChildren < mMaxCyclesInCallWithChildren ? mMaxCyclesInCallWithChildren : inCyclesInCallWithChildren);
		}

		/// <summary>Sort descending by total cycles</summary>
		public static bool operator <(in Aggregator inLHS, in Aggregator inRHS)
		{
			return inLHS.mTotalCyclesInCallWithChildren > inRHS.mTotalCyclesInCallWithChildren;
		}

		// Required by C#: not in the source
		public static bool operator >(in Aggregator inLHS, in Aggregator inRHS)
		{
			return inRHS.mTotalCyclesInCallWithChildren > inLHS.mTotalCyclesInCallWithChildren;
		}

		/// <summary>Identification</summary>
		/// <remarks>User defined name of this item</remarks>
		public string mName;

		/// <summary>Statistics</summary>
		/// <remarks>Number of times AccumulateMeasurement was called</remarks>
		public uint32 mCallCounter = 0;
		/// <summary>Total amount of cycles spent in this scope</summary>
		public uint64 mTotalCyclesInCallWithChildren = 0;
		/// <summary>Minimum amount of cycles spent per call</summary>
		public uint64 mMinCyclesInCallWithChildren = 0xffffffffffffffffUL;
		/// <summary>Maximum amount of cycles spent per call</summary>
		public uint64 mMaxCyclesInCallWithChildren = 0;
	}

	// using Threads = Array<ThreadSamples>;
	// using Aggregators = Array<Aggregator>;
	// using KeyToAggregator = UnorderedMap<const char *, size_t>;

	/// <summary>Helper function to aggregate profile sample data</summary>
	// PORT-TODO(type): ProfileSample *&ioSample and inEnd become indices into inSamples (added here), the owning array
	private static void sAggregate(int inDepth, uint32 inColor, ProfileSample[] inSamples, ref int ioSample, int inEnd, List<Aggregator> ioAggregators, Dictionary<string, size_t> ioKeyToAggregator)
	{
		// Store depth
		inSamples[ioSample].mDepth = (uint8)(inDepth < 255 ? inDepth : 255);

		// Update color
		if (inSamples[ioSample].mColor == 0)
			inSamples[ioSample].mColor = inColor;
		else
			inColor = inSamples[ioSample].mColor;

		// Start accumulating totals
		uint64 cycles_this_with_children = inSamples[ioSample].mEndCycle - inSamples[ioSample].mStartCycle;

		// Loop over following samples until we find a sample that starts on or after our end
		int sample;
		for (sample = ioSample + 1; sample < inEnd && inSamples[sample].mStartCycle < inSamples[ioSample].mEndCycle; ++sample)
		{
			JPH.Assert(inSamples[sample - 1].mStartCycle <= inSamples[sample].mStartCycle);
			JPH.Assert(inSamples[sample].mStartCycle >= inSamples[ioSample].mStartCycle);
			JPH.Assert(inSamples[sample].mEndCycle <= inSamples[ioSample].mEndCycle);

			// Recurse and skip over the children of this child
			sAggregate(inDepth + 1, inColor, inSamples, ref sample, inEnd, ioAggregators, ioKeyToAggregator);
		}

		// Find the aggregator for this name / filename pair
		ref Aggregator aggregator = ref Unsafe.NullRef<Aggregator>();
		if (!ioKeyToAggregator.TryGetValue(inSamples[ioSample].mName, out size_t aggregator_idx))
		{
			// Not found, add to map and insert in array
			ioKeyToAggregator.TryAdd(inSamples[ioSample].mName, (size_t)ioAggregators.Count);
			ioAggregators.Add(new Aggregator(inSamples[ioSample].mName));
			aggregator = ref CollectionsMarshal.AsSpan(ioAggregators)[^1];
		}
		else
		{
			// Found
			aggregator = ref CollectionsMarshal.AsSpan(ioAggregators)[(int)aggregator_idx];
		}

		// Add the measurement to the aggregator
		aggregator.AccumulateMeasurement(cycles_this_with_children);

		// Update ioSample to the last child of ioSample
		JPH.Assert(inSamples[sample - 1].mStartCycle <= inSamples[ioSample].mEndCycle);
		JPH.Assert(sample >= inEnd || inSamples[sample].mStartCycle >= inSamples[ioSample].mEndCycle);
		ioSample = sample - 1;
	}

	/// <summary>We measure the amount of ticks per second, this function resets the reference time point</summary>
	private void UpdateReferenceTime()
	{
		mReferenceTick = (uint64)System.Diagnostics.Stopwatch.GetTimestamp();
		mReferenceTime = (uint64)(System.Diagnostics.Stopwatch.GetTimestamp() * 1000000L / System.Diagnostics.Stopwatch.Frequency);
	}

	/// <summary>Dump profiling statistics</summary>
	private static int DumpInternal_number = 0;
	private void DumpInternal()
	{
		// Freeze data from threads
		// Note that this is not completely thread safe: As a profile sample is added mCurrentSample is incremented
		// but the data is not written until the sample finishes. So if we dump the profile information while
		// some other thread is running, we may get some garbage information from the previous frame
		List<ThreadSamples> threads = new List<ThreadSamples>();
		foreach (ProfileThread t in mThreads)
			threads.Add(new ThreadSamples { mThreadName = t.mThreadName, mSamples = t.mSamples, mSamplesBegin = 0, mSamplesEnd = (int)t.mCurrentSample });

		// Shift all samples so that the first sample is at zero
		uint64 min_cycle = 0xffffffffffffffffUL;
		foreach (ThreadSamples t in threads)
			if (t.mSamplesBegin < t.mSamplesEnd)
				min_cycle = (t.mSamples[t.mSamplesBegin].mStartCycle < min_cycle ? t.mSamples[t.mSamplesBegin].mStartCycle : min_cycle);
		foreach (ThreadSamples t in threads)
			for (int s = t.mSamplesBegin, end = t.mSamplesEnd; s < end; ++s)
			{
				t.mSamples[s].mStartCycle -= min_cycle;
				t.mSamples[s].mEndCycle -= min_cycle;
			}

		// Determine tag of this profile
		string tag;
		if (mDumpTag.Length == 0)
		{
			// Next sequence number
			// static int number = 0;
			++DumpInternal_number;
			tag = ConvertToString(DumpInternal_number);
		}
		else
		{
			// Take provided tag
			tag = mDumpTag;
			mDumpTag = "";
		}

		// Aggregate data across threads
		List<Aggregator> aggregators = new List<Aggregator>();
		Dictionary<string, size_t> key_to_aggregators = new Dictionary<string, size_t>();
		foreach (ThreadSamples t in threads)
			for (int s = t.mSamplesBegin, end = t.mSamplesEnd; s < end; ++s)
				sAggregate(0, Color.sGetDistinctColor(0).GetUInt32(), t.mSamples, ref s, end, aggregators, key_to_aggregators);

		// Dump as chart
		DumpChart(tag, threads, key_to_aggregators, aggregators);
	}

	private static string sHTMLEncode(string inString)
	{
		string str = inString;
		StringReplace(str, "<", "&lt;");
		StringReplace(str, ">", "&gt;");
		return str;
	}

	private void DumpChart(string inTag, List<ThreadSamples> inThreads, Dictionary<string, size_t> inKeyToAggregators, List<Aggregator> inAggregators)
	{
		// Open file
		TextWriter? f = null;
		try
		{
			f = new StreamWriter(StringFormat("profile_chart_%s.html", inTag), false);
		}
		catch (Exception)
		{
			f = null;
		}
		if (f == null)
			return;

		// Write header
		f.Write("""
<!DOCTYPE html>
<html>
	<head>
		<title>Profile Chart</title>
		<style>
			html, body {
				padding: 0px;
				border: 0px;
				margin: 0px;
				width: 100%;
				height: 100%;
				overflow: hidden;
			}

			canvas {
				position: absolute;
				top: 10px;
				left: 10px;
				padding: 0px;
				border: 0px;
				margin: 0px;
			}

			#tooltip {
				font: Courier New;
				position: absolute;
				background-color: white;
				border: 1px;
				border-style: solid;
				border-color: black;
				pointer-events: none;
				padding: 5px;
				font: 14px Arial;
				visibility: hidden;
				height: auto;
			}

			.stat {
				color: blue;
				text-align: right;
			}
		</style>
		<script type="text/javascript">
			var canvas;
			var ctx;
			var tooltip;
			var min_scale;
			var scale;
			var offset_x = 0;
			var offset_y = 0;
			var size_y;
			var dragging = false;
			var previous_x = 0;
			var previous_y = 0;
			var bar_height = 15;
			var line_height = bar_height + 2;
			var thread_separation = 6;
			var thread_font_size = 12;
			var thread_font = thread_font_size + "px Arial";
			var bar_font_size = 10;
			var bar_font = bar_font_size + "px Arial";
			var end_cycle = 0;

			function drawChart()
			{
				ctx.clearRect(0, 0, canvas.width, canvas.height);

				ctx.lineWidth = 1;

				var y = offset_y;

				for (var t = 0; t < threads.length; t++)
				{
					// Check if thread has samples
					var thread = threads[t];
					if (thread.start.length == 0)
						continue;

					// Draw thread name
					y += thread_font_size;
					ctx.font = thread_font;
					ctx.fillStyle = "#000000";
					ctx.fillText(thread.thread_name, 0, y);
					y += thread_separation;

					// Draw outlines for each bar of samples
					ctx.fillStyle = "#c0c0c0";
					for (var d = 0; d <= thread.max_depth; d++)
						ctx.fillRect(0, y + d * line_height, canvas.width, bar_height);

					// Draw samples
					ctx.font = bar_font;
					for (var s = 0; s < thread.start.length; s++)
					{
						// Cull bar
						var rx = scale * (offset_x + thread.start[s]);
						if (rx > canvas.width) // right of canvas
							break;
						var rw = scale * thread.cycles[s];
						if (rw < 0.5) // less than half pixel, skip
							continue;
						if (rx + rw < 0) // left of canvas
							continue;

						// Draw bar
						var ry = y + line_height * thread.depth[s];
						ctx.fillStyle = thread.color[s];
						ctx.fillRect(rx, ry, rw, bar_height);
						ctx.strokeStyle = thread.darkened_color[s];
						ctx.strokeRect(rx, ry, rw, bar_height);

						// Get index in aggregated list
						var a = thread.aggregator[s];

						// Draw text
						if (rw > aggregated.name_width[a])
						{
							ctx.fillStyle = "#000000";
							ctx.fillText(aggregated.name[a], rx + (rw - aggregated.name_width[a]) / 2, ry + bar_height - 4);
						}
					}

					// Next line
					y += line_height * (1 + thread.max_depth) + thread_separation;
				}

				// Update size
				size_y = y - offset_y;
			}

			function drawTooltip(mouse_x, mouse_y)
			{
				var y = offset_y;

				for (var t = 0; t < threads.length; t++)
				{
					// Check if thread has samples
					var thread = threads[t];
					if (thread.start.length == 0)
						continue;

					// Thead name
					y += thread_font_size + thread_separation;

					// Draw samples
					for (var s = 0; s < thread.start.length; s++)
					{
						// Cull bar
						var rx = scale * (offset_x + thread.start[s]);
						if (rx > mouse_x)
							break;
						var rw = scale * thread.cycles[s];
						if (rx + rw < mouse_x)
							continue;

						var ry = y + line_height * thread.depth[s];
						if (mouse_y >= ry && mouse_y < ry + bar_height)
						{
							// Get index into aggregated list
							var a = thread.aggregator[s];

							// Found bar, fill in tooltip
							tooltip.style.left = (canvas.offsetLeft + mouse_x) + "px";
							tooltip.style.top = (canvas.offsetTop + mouse_y) + "px";
							tooltip.style.visibility = "visible";
							tooltip.innerHTML = aggregated.name[a] + "<br>"
								+ "<table>"
								+ "<tr><td>Time:</td><td class=\"stat\">" + (1000000 * thread.cycles[s] / cycles_per_second).toFixed(2) + " &micro;s</td></tr>"
								+ "<tr><td>Start:</td><td class=\"stat\">" + (1000000 * thread.start[s] / cycles_per_second).toFixed(2) + " &micro;s</td></tr>"
								+ "<tr><td>End:</td><td class=\"stat\">" + (1000000 * (thread.start[s] + thread.cycles[s]) / cycles_per_second).toFixed(2) + " &micro;s</td></tr>"
								+ "<tr><td>Avg. Time:</td><td class=\"stat\">" + (1000000 * aggregated.cycles_per_frame[a] / cycles_per_second / aggregated.calls[a]).toFixed(2) + " &micro;s</td></tr>"
								+ "<tr><td>Min Time:</td><td class=\"stat\">" + (1000000 * aggregated.min_cycles[a] / cycles_per_second).toFixed(2) + " &micro;s</td></tr>"
								+ "<tr><td>Max Time:</td><td class=\"stat\">" + (1000000 * aggregated.max_cycles[a] / cycles_per_second).toFixed(2) + " &micro;s</td></tr>"
								+ "<tr><td>Time / Frame:</td><td class=\"stat\">" + (1000000 * aggregated.cycles_per_frame[a] / cycles_per_second).toFixed(2) + " &micro;s</td></tr>"
								+ "<tr><td>Calls:</td><td class=\"stat\">" + aggregated.calls[a] + "</td></tr>"
								+ "</table>";
							return;
						}
					}

					// Next line
					y += line_height * (1 + thread.max_depth) + thread_separation;
				}

				// No bar found, hide tooltip
				tooltip.style.visibility = "hidden";
			}

			function onMouseDown(evt)
			{
				dragging = true;
				previous_x = evt.clientX, previous_y = evt.clientY;
				tooltip.style.visibility = "hidden";
			}

			function onMouseUp(evt)
			{
				dragging = false;
			}

			function clampMotion()
			{
				// Clamp horizontally
				var min_offset_x = canvas.width / scale - end_cycle;
				if (offset_x < min_offset_x)
					offset_x = min_offset_x;
				if (offset_x > 0)
					offset_x = 0;

				// Clamp vertically
				var min_offset_y = canvas.height - size_y;
				if (offset_y < min_offset_y)
					offset_y = min_offset_y;
				if (offset_y > 0)
					offset_y = 0;

				// Clamp scale
				if (scale < min_scale)
					scale = min_scale;
				var max_scale = 1000 * min_scale;
				if (scale > max_scale)
					scale = max_scale;
			}

			function onMouseMove(evt)
			{
				if (dragging)
				{
					// Calculate new offset
					offset_x += (evt.clientX - previous_x) / scale;
					offset_y += evt.clientY - previous_y;

					clampMotion();

					drawChart();
				}
				else
					drawTooltip(evt.clientX - canvas.offsetLeft, evt.clientY - canvas.offsetTop);

				previous_x = evt.clientX, previous_y = evt.clientY;
			}

			function onScroll(evt)
			{
				tooltip.style.visibility = "hidden";

				var old_scale = scale;
				if (evt.deltaY > 0)
					scale /= 1.1;
				else
					scale *= 1.1;

				clampMotion();

				// Ensure that event under mouse stays under mouse
				var x = previous_x - canvas.offsetLeft;
				offset_x += x / scale - x / old_scale;

				clampMotion();

				drawChart();
			}

			function darkenColor(color)
			{
				var i = parseInt(color.slice(1), 16);

				var r = i >> 16;
				var g = (i >> 8) & 0xff;
				var b = i & 0xff;

				r = Math.round(0.8 * r);
				g = Math.round(0.8 * g);
				b = Math.round(0.8 * b);

				i = (r << 16) + (g << 8) + b;

				return "#" + i.toString(16);
			}

			function startChart()
			{
				// Fetch elements
				canvas = document.getElementById('canvas');
				ctx = canvas.getContext("2d");
				tooltip = document.getElementById('tooltip');

				// Resize canvas to fill screen
				canvas.width = document.body.offsetWidth - 20;
				canvas.height = document.body.offsetHeight - 20;

				// Register mouse handlers
				canvas.onmousedown = onMouseDown;
				canvas.onmouseup = onMouseUp;
				canvas.onmouseout = onMouseUp;
				canvas.onmousemove = onMouseMove;
				canvas.onwheel	= onScroll;

				for (var t = 0; t < threads.length; t++)
				{
					var thread = threads[t];

					// Calculate darkened colors
					thread.darkened_color = new Array(thread.color.length);
					for (var s = 0; s < thread.color.length; s++)
						thread.darkened_color[s] = darkenColor(thread.color[s]);

					// Calculate max depth and end cycle
					thread.max_depth = 0;
					for (var s = 0; s < thread.start.length; s++)
					{
						thread.max_depth = Math.max(thread.max_depth, thread.depth[s]);
						end_cycle = Math.max(end_cycle, thread.start[s] + thread.cycles[s]);
					}
				}

				// Calculate width of name strings
				ctx.font = bar_font;
				aggregated.name_width = new Array(aggregated.name.length);
				for (var a = 0; a < aggregated.name.length; a++)
					aggregated.name_width[a] = ctx.measureText(aggregated.name[a]).width;

				// Store scale properties
				min_scale = canvas.width / end_cycle;
				scale = min_scale;

				drawChart();
			}
		</script>
	</head>
	<body onload="startChart();">
	<script type="text/javascript">

""");

		// Get cycles per second
		uint64 cycles_per_second = GetProcessorTicksPerSecond();
		f.Write("var cycles_per_second = " + cycles_per_second.ToString(System.Globalization.CultureInfo.InvariantCulture) + ";\n");

		// Dump samples
		f.Write("var threads = [\n");
		bool first_thread = true;
		foreach (ThreadSamples t in inThreads)
		{
			if (!first_thread)
				f.Write(",\n");
			first_thread = false;

			f.Write("{\nthread_name: \"" + t.mThreadName + "\",\naggregator: [");
			bool first = true;
			for (int s = t.mSamplesBegin, end = t.mSamplesEnd; s < end; ++s)
			{
				if (!first)
					f.Write(",");
				first = false;
				inKeyToAggregators.TryGetValue(t.mSamples[s].mName, out size_t aggregator_idx);
				f.Write(aggregator_idx.ToString(System.Globalization.CultureInfo.InvariantCulture));
			}
			f.Write("],\ncolor: [");
			first = true;
			for (int s = t.mSamplesBegin, end = t.mSamplesEnd; s < end; ++s)
			{
				if (!first)
					f.Write(",");
				first = false;
				Color c = new Color(t.mSamples[s].mColor);
				f.Write(StringFormat("\"#%02x%02x%02x\"", c.r, c.g, c.b));
			}
			f.Write("],\nstart: [");
			first = true;
			for (int s = t.mSamplesBegin, end = t.mSamplesEnd; s < end; ++s)
			{
				if (!first)
					f.Write(",");
				first = false;
				f.Write(t.mSamples[s].mStartCycle.ToString(System.Globalization.CultureInfo.InvariantCulture));
			}
			f.Write("],\ncycles: [");
			first = true;
			for (int s = t.mSamplesBegin, end = t.mSamplesEnd; s < end; ++s)
			{
				if (!first)
					f.Write(",");
				first = false;
				f.Write((t.mSamples[s].mEndCycle - t.mSamples[s].mStartCycle).ToString(System.Globalization.CultureInfo.InvariantCulture));
			}
			f.Write("],\ndepth: [");
			first = true;
			for (int s = t.mSamplesBegin, end = t.mSamplesEnd; s < end; ++s)
			{
				if (!first)
					f.Write(",");
				first = false;
				f.Write(((int)t.mSamples[s].mDepth).ToString(System.Globalization.CultureInfo.InvariantCulture));
			}
			f.Write("]\n}");
		}

		// Dump aggregated data
		f.Write("];\nvar aggregated = {\nname: [");
		// Renamed from first: C# forbids reusing the name of a local declared in a nested scope above
		bool first2 = true;
		foreach (Aggregator a in inAggregators)
		{
			if (!first2)
				f.Write(",");
			first2 = false;
			string name = "\"" + sHTMLEncode(a.mName) + "\"";
			f.Write(name);
		}
		f.Write("],\ncalls: [");
		first2 = true;
		foreach (Aggregator a in inAggregators)
		{
			if (!first2)
				f.Write(",");
			first2 = false;
			f.Write(a.mCallCounter.ToString(System.Globalization.CultureInfo.InvariantCulture));
		}
		f.Write("],\nmin_cycles: [");
		first2 = true;
		foreach (Aggregator a in inAggregators)
		{
			if (!first2)
				f.Write(",");
			first2 = false;
			f.Write(a.mMinCyclesInCallWithChildren.ToString(System.Globalization.CultureInfo.InvariantCulture));
		}
		f.Write("],\nmax_cycles: [");
		first2 = true;
		foreach (Aggregator a in inAggregators)
		{
			if (!first2)
				f.Write(",");
			first2 = false;
			f.Write(a.mMaxCyclesInCallWithChildren.ToString(System.Globalization.CultureInfo.InvariantCulture));
		}
		f.Write("],\ncycles_per_frame: [");
		first2 = true;
		foreach (Aggregator a in inAggregators)
		{
			if (!first2)
				f.Write(",");
			first2 = false;
			f.Write(a.mTotalCyclesInCallWithChildren.ToString(System.Globalization.CultureInfo.InvariantCulture));
		}

		// Write footer
		f.Write("""
]};
</script>

<canvas id="canvas"></canvas>
<div id="tooltip"></div>

</tbody></table></body></html>
""");

		// The ofstream closes when it goes out of scope
		f.Dispose();
	}

	/// <summary>Lock that protects mThreads</summary>
	private readonly Lock mLock = new Lock();
	/// <summary>Tick count at the start of the frame</summary>
	private uint64 mReferenceTick;
	/// <summary>Time at the start of the frame in microseconds</summary>
	private uint64 mReferenceTime;
	/// <summary>List of all active threads</summary>
	private List<ProfileThread> mThreads = new List<ProfileThread>();
	/// <summary>When true, the samples are dumped next frame</summary>
	private bool mDump = false;
	/// <summary>When not empty, this overrides the auto incrementing number of the dump filename</summary>
	private string mDumpTag = "";
}

// Class that contains the information of a single scoped measurement
public class ProfileSample
{
	/// <summary>User defined name of this item</summary>
	public string mName = "";
	/// <summary>Color to use for this sample</summary>
	public uint32 mColor;
	/// <summary>Calculated depth</summary>
	public uint8 mDepth;
	public uint8[] mUnused = new uint8[3];
	/// <summary>Cycle counter at start of measurement</summary>
	public uint64 mStartCycle;
	/// <summary>Cycle counter at end of measurement</summary>
	public uint64 mEndCycle;
}

/// <summary>Collects all samples of a single thread</summary>
public class ProfileThread : IDisposable
{
	/// <summary>Constructor</summary>
	public ProfileThread(string inThreadName)
	{
		mThreadName = inThreadName;
		Profiler.sInstance!.AddThread(this);
	}

	public static implicit operator ProfileThread(string v) => new ProfileThread(v);

	// PORT-TODO(destructor): destructor body translated as Dispose; callers must dispose where the source deletes
	public void Dispose()
	{
		Profiler.sInstance!.RemoveThread(this);
	}

	public const uint cMaxSamples = 65536;

	/// <summary>Name of the thread that we're collecting information for</summary>
	public string mThreadName;
	/// <summary>Buffer of samples</summary>
	// PORT-TODO(memory): ProfileSample is a class kind, so the elements of this array are null until constructed
	public ProfileSample[] mSamples = new ProfileSample[cMaxSamples];
	/// <summary>Next position to write a sample to</summary>
	public uint mCurrentSample = 0;

	public static void sSetInstance(ProfileThread? inInstance)
	{
		sInstance = inInstance;
	}

	public static ProfileThread? sGetInstance()
	{
		return sInstance;
	}

	[ThreadStatic]
	private static ProfileThread? sInstance;
}

/// <summary>Create this class on the stack to start sampling timing information of a particular scope</summary>
public class ProfileMeasurement : IDisposable
{
	/// <summary>Constructor</summary>
	public ProfileMeasurement([CallerMemberName] string inName = "", uint32 inColor = 0)
	{
		ProfileThread? current_thread = ProfileThread.sGetInstance();
		if (current_thread == null)
		{
			// Thread not instrumented
			mSample = null;
		}
		else if (current_thread.mCurrentSample < ProfileThread.cMaxSamples)
		{
			// Get pointer to write data to
			mSample = current_thread.mSamples[current_thread.mCurrentSample++];

			// Start constructing sample (will end up on stack)
			mTemp.mName = inName;
			mTemp.mColor = inColor;

			// Collect start sample last
			mTemp.mStartCycle = (uint64)System.Diagnostics.Stopwatch.GetTimestamp();
		}
		else
		{
			// Out of samples
			if (!sOutOfSamplesReported)
			{
				sOutOfSamplesReported = true;
				Trace("ProfileMeasurement: Too many samples, some data will be lost!");
			}
			mSample = null;
		}
	}

	// PORT-TODO(destructor): destructor body translated as Dispose; declare instances with using var
	public void Dispose()
	{
		if (mSample != null)
		{
			// Finalize sample
			mTemp.mEndCycle = (uint64)System.Diagnostics.Stopwatch.GetTimestamp();

			// Write it to the memory buffer bypassing the cache
			// static_assert(sizeof(ProfileSample) == 32, "Assume 32 bytes");
			// static_assert(alignof(ProfileSample) == 16, "Assume 16 byte alignment");
			if (Sse.IsSupported)
			{
				// PORT-TODO(cast): reinterpret_cast of ProfileSample to __m128i and _mm_stream_si128 have no counterpart for a class kind; fields are copied as in the scalar branch
				mSample.mName = mTemp.mName;
				mSample.mColor = mTemp.mColor;
				mSample.mDepth = mTemp.mDepth;
				mTemp.mUnused.CopyTo(mSample.mUnused, 0);
				mSample.mStartCycle = mTemp.mStartCycle;
				mSample.mEndCycle = mTemp.mEndCycle;
			}
			else if (AdvSimd.IsSupported)
			{
				// PORT-TODO(cast): reinterpret_cast of ProfileSample to int and vld1q_s32/vst1q_s32 have no counterpart for a class kind; fields are copied as in the scalar branch
				mSample.mName = mTemp.mName;
				mSample.mColor = mTemp.mColor;
				mSample.mDepth = mTemp.mDepth;
				mTemp.mUnused.CopyTo(mSample.mUnused, 0);
				mSample.mStartCycle = mTemp.mStartCycle;
				mSample.mEndCycle = mTemp.mEndCycle;
			}
			else
			{
				// PORT-TODO(memory): memcpy of a class kind object, fields are copied
				mSample.mName = mTemp.mName;
				mSample.mColor = mTemp.mColor;
				mSample.mDepth = mTemp.mDepth;
				mTemp.mUnused.CopyTo(mSample.mUnused, 0);
				mSample.mStartCycle = mTemp.mStartCycle;
				mSample.mEndCycle = mTemp.mEndCycle;
			}
			mSample = null;
		}
	}

	private ProfileSample? mSample;
	private ProfileSample mTemp = new ProfileSample();

	private static bool sOutOfSamplesReported = false;
}

#endif // JPH_PROFILE_ENABLED
