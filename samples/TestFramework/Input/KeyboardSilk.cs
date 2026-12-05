// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Port: written by hand (dispositions: TestFramework/Input/MacOS/KeyboardMacOS). The same state machine as KeyboardMacOS (down,
// latched, pressed and a buffer of key presses), fed by Silk.NET.Input instead of the GameController framework.

using Silk.NET.Input;

namespace Nolt;

/// <summary>Keyboard interface class which keeps track on the status of all keys and keeps track of the list of keys pressed.</summary>
public class KeyboardSilk : Keyboard
{
	private const int cBufferCapacity = 128;

	/// <summary>Initialization / shutdown</summary>
	public override bool Initialize(ApplicationWindow inWindow)
	{
		mWindow = (ApplicationWindowSilk)inWindow;
		foreach (IKeyboard keyboard in mWindow.GetInput().Keyboards)
		{
			keyboard.KeyDown += OnKeyDown;
			keyboard.KeyUp += OnKeyUp;
		}
		return true;
	}

	public override void Shutdown()
	{
		if (mWindow != null)
		{
			foreach (IKeyboard keyboard in mWindow.GetInput().Keyboards)
			{
				keyboard.KeyDown -= OnKeyDown;
				keyboard.KeyUp -= OnKeyUp;
			}
			mWindow = null;
		}
	}

	/// <summary>Update the keyboard state</summary>
	public override void Poll()
	{
		// A key counts as pressed if it is currently pressed or if it was pressed since the last poll
		for (int i = 0; i < (int)EKey.NumKeys; ++i)
		{
			mKeyPressed[i] = mKeyDown[i] || mKeyPressedLatched[i];
			mKeyPressedLatched[i] = false;
		}

		// Make the pending buffer the active buffer
		(mKeyBuffer, mPendingKeyBuffer) = (mPendingKeyBuffer, mKeyBuffer);
		mPendingKeyBuffer.Clear();
	}

	/// <summary>Checks if a key is pressed or not</summary>
	public override bool IsKeyPressed(EKey inKey)
	{
		return mKeyPressed[(int)inKey];
	}

	/// <summary>Buffered keyboard input, returns EKey::Invalid for none</summary>
	public override EKey GetFirstKey()
	{
		mCurrentKey = 0;
		return GetNextKey();
	}

	public override EKey GetNextKey()
	{
		if (mCurrentKey < mKeyBuffer.Count)
			return mKeyBuffer[mCurrentKey++];
		return EKey.Invalid;
	}

	private void OnKeyDown(IKeyboard inKeyboard, Key inKey, int inScanCode) => OnKeyPressed(sToKey(inKey), true);

	private void OnKeyUp(IKeyboard inKeyboard, Key inKey, int inScanCode) => OnKeyPressed(sToKey(inKey), false);

	/// <summary>Handle a key press event</summary>
	private void OnKeyPressed(EKey inKey, bool inPressed)
	{
		if (inPressed && mPendingKeyBuffer.Count < cBufferCapacity)
			mPendingKeyBuffer.Add(inKey);

		mKeyDown[(int)inKey] = inPressed;
		mKeyPressedLatched[(int)inKey] |= inPressed;
	}

	private static EKey sToKey(Key inValue)
	{
		if (inValue >= Key.A && inValue <= Key.Z)
			return EKey.A + (inValue - Key.A);
		if (inValue >= Key.Number0 && inValue <= Key.Number9)
			return EKey.Num0 + (inValue - Key.Number0);
		return inValue switch
		{
			Key.Space => EKey.Space,
			Key.Comma => EKey.Comma,
			Key.Period => EKey.Period,
			Key.Escape => EKey.Escape,
			Key.ShiftLeft => EKey.LShift,
			Key.ShiftRight => EKey.RShift,
			Key.ControlLeft => EKey.LControl,
			Key.ControlRight => EKey.RControl,
			Key.AltLeft => EKey.LAlt,
			Key.AltRight => EKey.RAlt,
			Key.Left => EKey.Left,
			Key.Right => EKey.Right,
			Key.Up => EKey.Up,
			Key.Down => EKey.Down,
			Key.Enter or Key.KeypadEnter => EKey.Return,
			_ => EKey.Unknown,
		};
	}

	private ApplicationWindowSilk mWindow;
	private readonly bool[] mKeyPressed = new bool[(int)EKey.NumKeys];
	private readonly bool[] mKeyDown = new bool[(int)EKey.NumKeys];				///< Current state of the keys
	private readonly bool[] mKeyPressedLatched = new bool[(int)EKey.NumKeys];		///< If a key was pressed since the last Poll (so that short key presses are not lost)
	private List<EKey> mPendingKeyBuffer = new(cBufferCapacity);
	private List<EKey> mKeyBuffer = new(cBufferCapacity);
	private int mCurrentKey = 0;
}
