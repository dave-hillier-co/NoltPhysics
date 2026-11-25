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
	public Result(in Result<Type> inRHS)
	{
		mState = inRHS.mState;

		switch (inRHS.mState)
		{
		case EState.Valid:
			// PORT-TODO(memory): placement new (&mResult) Type (inRHS.mResult)
			break;

		case EState.Error:
			// PORT-TODO(memory): placement new (&mError) String(inRHS.mError)
			break;

		case EState.Invalid:
			break;
		}
	}

	/// <summary>
	/// Move constructor
	/// </summary>
	// PORT-TODO(other): C# has no rvalue references; the move constructor takes its argument by value and std::move is dropped
	public Result(Result<Type> inRHS)
	{
		mState = inRHS.mState;

		switch (inRHS.mState)
		{
		case EState.Valid:
			// PORT-TODO(memory): placement new (&mResult) Type (std::move(inRHS.mResult))
			break;

		case EState.Error:
			// PORT-TODO(memory): placement new (&mError) String(std::move(inRHS.mError))
			break;

		case EState.Invalid:
			break;
		}

		// Don't reset the state of inRHS, the destructors still need to be called after a move operation
	}

	/// <summary>
	/// Destructor
	/// </summary>
	// PORT-TODO(destructor): destructor body Clear() is moved to Dispose() on IDisposable
	public void Dispose()
	{
		Clear();
	}

	/// <summary>
	/// Copy assignment
	/// </summary>
	// PORT-TODO(other): C# has no assignment operator overload; struct assignment copies the fields. Source body kept as comment:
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
	// PORT-TODO(other): C# has no assignment operator overload; struct assignment copies the fields. Source body kept as comment:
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
		switch (mState)
		{
		case EState.Valid:
			// PORT-TODO(memory): explicit destructor call mResult.~Type()
			break;

		case EState.Error:
			// PORT-TODO(memory): explicit destructor call mError.~String()
			break;

		case EState.Invalid:
			break;
		}

		mState = EState.Invalid;
	}

	/// <summary>
	/// Checks if the result is still uninitialized
	/// </summary>
	public readonly bool IsEmpty()
	{
		return mState == EState.Invalid;
	}

	/// <summary>
	/// Checks if the result is valid
	/// </summary>
	public readonly bool IsValid()
	{
		return mState == EState.Valid;
	}

	/// <summary>
	/// Get the result value
	/// </summary>
	public readonly Type Get()
	{
		JPH.Assert(IsValid());
		return mResult;
	}

	/// <summary>
	/// Set the result value
	/// </summary>
	public void Set(in Type inResult)
	{
		Clear();
		// PORT-TODO(memory): placement new (&mResult) Type(inResult)
		mState = EState.Valid;
	}

	/// <summary>
	/// Set the result value (move value)
	/// </summary>
	// PORT-TODO(other): C# has no rvalue references; the value parameter replaces Type&& and std::move is dropped
	public void Set(Type inResult)
	{
		Clear();
		// PORT-TODO(memory): placement new (&mResult) Type(std::move(inResult))
		mState = EState.Valid;
	}

	/// <summary>
	/// Check if we had an error
	/// </summary>
	public readonly bool HasError()
	{
		return mState == EState.Error;
	}

	/// <summary>
	/// Get the error value
	/// </summary>
	public readonly string GetError()
	{
		JPH.Assert(HasError());
		return mError;
	}

	/// <summary>
	/// Set an error value
	/// </summary>
	// PORT-TODO(memory): placement new (&mError) String(inError) is not translated; mError is not set
	public void SetError(string inError)
	{
		Clear();
		mState = EState.Error;
	}

	// PORT-TODO(type): string_view and String&& both map to string, which duplicates SetError(string) above; kept as comments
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

	// PORT-TODO(memory): C++ union overlaps mResult and mError in one storage; a C# struct with a reference-type field cannot overlap them, so they are two fields
	/// <summary>
	/// The actual result object
	/// </summary>
	private Type mResult;

	/// <summary>
	/// The error description if the result failed
	/// </summary>
	private string mError;

	/// <summary>
	/// State of the result
	/// </summary>
	private enum EState : uint8
	{
		Invalid,
		Valid,
		Error
	}

	private EState mState = EState.Invalid;
}
