// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public enum EKey
{
	Invalid,
	Unknown,
	A,
	B,
	C,
	D,
	E,
	F,
	G,
	H,
	I,
	J,
	K,
	L,
	M,
	N,
	O,
	P,
	Q,
	R,
	S,
	T,
	U,
	V,
	W,
	X,
	Y,
	Z,
	Num0,
	Num1,
	Num2,
	Num3,
	Num4,
	Num5,
	Num6,
	Num7,
	Num8,
	Num9,
	Space,
	Comma,
	Period,
	Escape,
	LShift,
	RShift,
	LControl,
	RControl,
	LAlt,
	RAlt,
	Left,
	Right,
	Up,
	Down,
	Return,
	NumKeys,
}

/// <summary>
/// Keyboard interface class which keeps track on the status of all keys and keeps track of the list of keys pressed.
/// </summary>
public abstract class Keyboard
{
	// Constructor

	/// <summary>
	/// Initialization / shutdown
	/// </summary>
	public abstract bool Initialize(ApplicationWindow inWindow);
	public abstract void Shutdown();

	/// <summary>
	/// Update the keyboard state
	/// </summary>
	public abstract void Poll();

	/// <summary>
	/// Checks if a key is pressed or not
	/// </summary>
	public abstract bool IsKeyPressed(EKey inKey);

	/// <summary>
	/// Checks if a key is pressed and was not pressed the last time this function was called (state is stored in ioPrevState)
	/// </summary>
	public bool IsKeyPressedAndTriggered(EKey inKey, ref bool ioPrevState)
	{
		bool prev_state = ioPrevState;
		ioPrevState = IsKeyPressed(inKey);
		return ioPrevState && !prev_state;
	}

	/// <summary>
	/// Buffered keyboard input, returns EKey::Invalid for none
	/// </summary>
	public abstract EKey GetFirstKey();
	public abstract EKey GetNextKey();
}
