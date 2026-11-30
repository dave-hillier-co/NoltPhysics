// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;

namespace Nolt;

/// <summary>
/// Helper class that either contains a valid result or an error
/// </summary>
public struct Result<Type> : IDisposable
{
	/// <summary>
	/// Default constructor
	/// </summary>
	public Result()
	{
	}

	/// <summary>
	/// Copy constructor
	/// </summary>
	public Result(in Result<Type> rhs)
	{
		_state = rhs._state;

		switch (rhs._state)
		{
		case EState.Valid:
			_result = rhs._result;
			break;

		case EState.Error:
			_error = rhs._error;
			break;

		case EState.Invalid:
			break;
		}
	}

	/// <summary>
	/// Move constructor
	/// </summary>
	public Result(Result<Type> rhs)
	{
		_state = rhs._state;

		switch (rhs._state)
		{
		case EState.Valid:
			_result = rhs._result;
			break;

		case EState.Error:
			_error = rhs._error;
			break;

		case EState.Invalid:
			break;
		}

		// Don't reset the state of inRHS, the destructors still need to be called after a move operation
	}

	/// <summary>
	/// Destructor
	/// </summary>
	public void Dispose() => Clear();

	/// <summary>
	/// Copy assignment
	/// </summary>
	// C# has no assignment operator overload; struct assignment copies the fields. Source body kept as comment:
	// Result<Type> &operator = (const Result<Type> &inRHS)
	// {
	// 	Clear();
	//
	// 	mState = inRHS.mState;
	//
	// 	switch (inRHS.mState)
	// 	{
	// 	case EState::Valid:
	// 		// placement new (&mResult) Type (inRHS.mResult)
	// 		break;
	//
	// 	case EState::Error:
	// 		// placement new (&mError) String(inRHS.mError)
	// 		break;
	//
	// 	case EState::Invalid:
	// 		break;
	// 	}
	//
	// 	return *this;
	// }

	/// <summary>
	/// Move assignment
	/// </summary>
	// C# has no assignment operator overload; struct assignment copies the fields. Source body kept as comment:
	// Result<Type> &operator = (Result<Type> &&inRHS)
	// {
	// 	Clear();
	//
	// 	mState = inRHS.mState;
	//
	// 	switch (inRHS.mState)
	// 	{
	// 	case EState::Valid:
	// 		// placement new (&mResult) Type (std::move(inRHS.mResult))
	// 		break;
	//
	// 	case EState::Error:
	// 		// placement new (&mError) String(std::move(inRHS.mError))
	// 		break;
	//
	// 	case EState::Invalid:
	// 		break;
	// 	}
	//
	// 	// Don't reset the state of inRHS, the destructors still need to be called after a move operation
	//
	// 	return *this;
	// }

	/// <summary>
	/// Clear result or error
	/// </summary>
	public void Clear()
	{
		switch (_state)
		{
		case EState.Valid:
			// mResult.~Type(): the stored value is managed and has no destructor to call
			break;

		case EState.Error:
			// mError.~String(): System.String is managed and has no destructor to call
			break;

		case EState.Invalid:
			break;
		}

		_state = EState.Invalid;
	}

	/// <summary>
	/// Checks if the result is still uninitialized
	/// </summary>
	public readonly bool IsEmpty() => _state == EState.Invalid;

	/// <summary>
	/// Checks if the result is valid
	/// </summary>
	public readonly bool IsValid() => _state == EState.Valid;

	/// <summary>
	/// Get the result value
	/// </summary>
	public readonly Type Get()
	{
		JPH.Assert(IsValid());
		return _result;
	}

	/// <summary>
	/// Set the result value
	/// </summary>
	public void Set(in Type result)
	{
		Clear();
		_result = result;
		_state = EState.Valid;
	}

	/// <summary>
	/// Set the result value (move value)
	/// </summary>
	public void Set(Type result)
	{
		Clear();
		_result = result;
		_state = EState.Valid;
	}

	/// <summary>
	/// Check if we had an error
	/// </summary>
	public readonly bool HasError() => _state == EState.Error;

	/// <summary>
	/// Get the error value
	/// </summary>
	public readonly string GetError()
	{
		JPH.Assert(HasError());
		return _error;
	}

	/// <summary>
	/// Set an error value
	/// </summary>
	public void SetError(string error)
	{
		Clear();
		_error = error;
		_state = EState.Error;
	}

	// string_view and String&& both map to string, which duplicates SetError(string) above; kept as comments
	// public void SetError(string inError)
	// {
	// 	Clear();
	// 	// placement new (&mError) String(inError)
	// 	mState = EState.Error;
	// }
	//
	// public void SetError(string inError)
	// {
	// 	Clear();
	// 	// placement new (&mError) String(std::move(inError))
	// 	mState = EState.Error;
	// }

	/// <summary>
	/// The actual result object
	/// </summary>
	private Type _result;

	/// <summary>
	/// The error description if the result failed
	/// </summary>
	private string _error;

	/// <summary>
	/// State of the result
	/// </summary>
	private enum EState : uint8
	{
		Invalid,
		Valid,
		Error
	}

	private EState _state = EState.Invalid;
}
