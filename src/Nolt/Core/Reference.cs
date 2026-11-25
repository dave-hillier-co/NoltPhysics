// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Core/Reference.h is replaced by the garbage collector: Ref<T>, RefConst<T> and RefTarget<T> become plain
// references (see the type map). One type of that header is used as a type in its own right and so remains.

/// <summary>
/// Pure virtual version of RefTarget. In the source it declares AddRef and Release; here it is the common base of
/// objects that are held through a Ref&lt;RefTargetVirtual&gt;, and has no members because nothing is counted.
/// </summary>
public abstract class RefTargetVirtual
{
}
