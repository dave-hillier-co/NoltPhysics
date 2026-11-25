// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Enum used by constraints to specify how the spring is defined
/// </summary>
public enum ESpringMode : uint8
{
	/// <summary>
	/// Frequency and damping are specified.
	/// </summary>
	FrequencyAndDamping,

	/// <summary>
	/// Stiffness and damping are specified.
	/// </summary>
	StiffnessAndDamping,

	/// <summary>
	/// Stiffness and damping divided by mass / inertia are specified (also known as acceleration mode). This makes it easier to tune the spring and makes it mass independent.
	/// </summary>
	MassNormalizedStiffnessAndDamping,
}

/// <summary>
/// Settings for a linear or angular spring
/// </summary>
public struct SpringSettings
{
	/// <summary>
	/// Constructor
	/// </summary>
	public SpringSettings()
	{
	}

	// SpringSettings(const SpringSettings &) = default;
	// SpringSettings &operator = (const SpringSettings &) = default;

	public SpringSettings(ESpringMode inMode, float inFrequencyOrStiffness, float inDamping)
	{
		mMode = inMode;
		mFrequency = inFrequencyOrStiffness;
		mDamping = inDamping;
	}

	/// <summary>
	/// Saves the contents of the spring settings in binary form to inStream.
	/// </summary>
	public readonly void SaveBinaryState(StreamOut inStream)
	{
		inStream.Write(mMode);
		inStream.Write(mFrequency);
		inStream.Write(mDamping);
	}

	/// <summary>
	/// Restores contents from the binary stream inStream.
	/// </summary>
	public void RestoreBinaryState(StreamIn inStream)
	{
		inStream.Read(mMode);
		inStream.Read(mFrequency);
		inStream.Read(mDamping);
	}

	/// <summary>
	/// Check if the spring has a valid frequency / stiffness, if not the spring will be hard
	/// </summary>
	public readonly bool HasStiffness()
	{
		return mFrequency > 0.0f;
	}

	/// <summary>
	/// Check if this spring has stiffness or damping (making it active), if not the constraint will be hard
	/// </summary>
	public readonly bool HasStiffnessOrDamping()
	{
		return mFrequency > 0.0f || (mMode != ESpringMode.FrequencyAndDamping && mDamping > 0.0f);
	}

	/// <summary>
	/// Selects the way in which the spring is defined. See the descriptions of the mFrequency, mStiffness and mDamping properties.
	/// </summary>
	[Serialize(0)]
	public ESpringMode mMode = ESpringMode.FrequencyAndDamping;

	// PORT-TODO(other): anonymous union: mFrequency and mStiffness share storage in the source; C# has no anonymous union, so they are separate fields here and the aliasing is lost

	/// <summary>
	/// Valid when mMode = ESpringMode::FrequencyAndDamping.
	/// If &gt; 0 the constraint will be soft and this specifies the oscillation frequency in Hz.
	/// If &lt;= 0, mDamping is ignored and the constraint will have hard limits (as hard as the time step / the number of velocity / position solver steps allows).
	/// </summary>
	[Serialize(1)]
	public float mFrequency = 0.0f;

	/// <summary>
	/// When mMode = ESpringMode::StiffnessAndDamping:
	/// Specifies the stiffness (k) in the spring equation F = -k * x - c * v for a linear or T = -k * theta - c * w for an angular spring.
	/// Units are N / m for a linear spring and N m / rad for an angular spring.
	///
	/// Note that stiffness values are large numbers. To calculate a ballpark value for the needed stiffness you can use:
	/// force = stiffness * delta_spring_length = mass * gravity &lt;=&gt; stiffness = mass * gravity / delta_spring_length.
	/// So if your object weighs 1500 kg and the spring compresses by 2 meters, you need a stiffness in the order of 1500 * 9.81 / 2 ~ 7500 N/m.
	///
	/// When mMode = ESpringMode::MassNormalizedStiffnessAndDamping:
	/// Specifies the stiffness (k) in the spring equation F = m_eff * (-k * x - c * v) for a linear or T = i_eff * (-k * theta - c * w) for an angular spring.
	/// m_eff / i_eff is the effective mass / inertia of the constraint.
	/// Units are 1 / s^2 for a linear spring and 1 / rad s^2 for an angular spring.
	///
	/// Since the stiffness is multiplied by the effective mass / inertia of the constraint, you can use much smaller stiffness values and they will be mass independent.
	/// </summary>
	public float mStiffness;

	/// <summary>
	/// When mMode = ESpringMode::FrequencyAndDamping this is the damping ratio (0 = no damping, 1 = critical damping).
	///
	/// When mMode = ESpringMode::StiffnessAndDamping this is the damping (c) in the spring equation F = -k * x - c * v for a linear or T = -k * theta - c * w for an angular spring.
	/// Units are N s / m for a linear spring and N s m / rad for an angular spring.
	///
	/// When mMode = ESpringMode::MassNormalizedStiffnessAndDamping this is the damping (c) in the spring equation F = m_eff * (-k * x - c * v) for a linear or T = i_eff * (-k * theta - c * w) for an angular spring.
	/// m_eff / i_eff is the effective mass / inertia of the constraint.
	/// Units are 1 / s for a linear spring and 1 / rad s for an angular spring.
	///
	/// Note that if you set this to 0, you will not get an infinite oscillation. Because we integrate physics using an explicit Euler scheme, there is always energy loss.
	/// This is done to keep the simulation from exploding, because with a damping of 0 and even the slightest rounding error, the oscillation could become bigger and bigger until the simulation explodes.
	/// </summary>
	[Serialize(2)]
	public float mDamping = 0.0f;
}
