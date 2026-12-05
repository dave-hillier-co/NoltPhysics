// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Port: written by hand (dispositions: TestFramework/Window/ApplicationWindowMacOS). The source has one window class per platform
// (Cocoa, Win32, X11, ...); this one serves every desktop platform through Silk.NET.Windowing over GLFW, with a Vulkan surface.
// Sizes reported to the application are in framebuffer pixels, as the source's MTKView reports its drawable size.

using Silk.NET.Input;
using Silk.NET.Maths;
using Silk.NET.Windowing;

namespace Nolt;

/// <summary>Responsible for opening the main window</summary>
public class ApplicationWindowSilk : ApplicationWindow
{
	/// <summary>Initialize the window</summary>
	public override void Initialize(string inTitle)
	{
		// Silk.NET finds its platforms by reflection, which Native AOT removes: register GLFW explicitly
		Silk.NET.Windowing.Glfw.GlfwWindowing.RegisterPlatform();
		Silk.NET.Input.Glfw.GlfwInput.RegisterPlatform();

		WindowOptions options = WindowOptions.DefaultVulkan with
		{
			Size = new Vector2D<int>(mWindowWidth, mWindowHeight),
			Title = inTitle,
			IsEventDriven = false,
		};
		mWindow = Window.Create(options);
		mWindow.Initialize();
		if (mWindow.VkSurface == null)
			FatalError("The window has no Vulkan surface: is the Vulkan loader installed?");

		mWindow.FramebufferResize += size => OnWindowResized(size.X, size.Y);
		Vector2D<int> fb = mWindow.FramebufferSize;
		mWindowWidth = fb.X;
		mWindowHeight = fb.Y;

		mInput = mWindow.CreateInput();
	}

	/// <summary>Enter the main loop and keep rendering frames until the window is closed</summary>
	public override void MainLoop(RenderCallback inRenderCallback)
	{
		while (!mWindow.IsClosing)
		{
			mWindow.DoEvents();
			if (mWindow.IsClosing || !inRenderCallback())
				break;
		}
		mWindow.Reset();
	}

	/// <summary>The Silk.NET window</summary>
	public IWindow GetSilkWindow() => mWindow;

	/// <summary>The input context of the window, for the keyboard and mouse</summary>
	public IInputContext GetInput() => mInput;

	/// <summary>Ratio of framebuffer pixels to window coordinates (2 on a Retina display)</summary>
	public float GetContentScale() => mWindow.Size.X > 0 ? (float)mWindow.FramebufferSize.X / mWindow.Size.X : 1.0f;

	/// <summary>Instance extensions that the window's surface needs</summary>
	public unsafe List<string> GetRequiredInstanceExtensions()
	{
		byte** names = mWindow.VkSurface!.GetRequiredExtensions(out uint count);
		var result = new List<string>((int)count);
		for (uint i = 0; i < count; ++i)
			result.Add(SilkMarshal.PtrToString((nint)names[i])!);
		return result;
	}

	/// <summary>Create the Vulkan surface of the window</summary>
	public unsafe VkSurfaceKHR CreateSurface(VkInstance inInstance)
	{
		Silk.NET.Core.Native.VkNonDispatchableHandle surface = mWindow.VkSurface!.Create<Silk.NET.Vulkan.AllocationCallbacks>(new Silk.NET.Core.Native.VkHandle(inInstance.Handle), null);
		return new VkSurfaceKHR(surface.Handle);
	}

	private IWindow mWindow;
	private IInputContext mInput;
}
