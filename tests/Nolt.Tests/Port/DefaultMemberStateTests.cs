namespace Nolt.Tests;

// A member whose type has a default constructor starts in that constructor's state in the source (an invalid ID, an empty
// box), not zeroed. These pin the members that once started zeroed: a zero BodyID is body 0, and a zero AABox contains the origin.
public class DefaultMemberStateTests
{
	[Fact]
	public void ShapeFilterStartsWithInvalidBody() => Xunit.Assert.True(new ShapeFilter().BodyID2.IsInvalid());

	[Fact]
	public void CollidePointResultStartsWithInvalidBody() => Xunit.Assert.True(new CollidePointResult().BodyID.IsInvalid());

	[Fact]
	public void AABoxCastStartsWithEmptyBox() => Xunit.Assert.False(new AABoxCast().Box.IsValid());

	[Fact]
	public void SimShapeFilterWrapperReinitializedStartsLikeNew()
	{
		Body body = Body.FixedToWorld;
		SimShapeFilterWrapper wrapper = new(null, body);
		wrapper.GetFilter().BodyID2 = new BodyID(5);
		wrapper.ClearReferences();

		wrapper.Reinitialize(null, body);
		Xunit.Assert.True(wrapper.GetFilter().BodyID2.IsInvalid());
		Xunit.Assert.IsNotType<SimShapeFilterWrapper>(wrapper.GetFilter());
	}
}
