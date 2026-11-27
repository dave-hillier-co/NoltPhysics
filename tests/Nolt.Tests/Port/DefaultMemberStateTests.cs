namespace Nolt.Tests;

// A member whose type has a default constructor starts in that constructor's state in the source (an invalid ID, an empty
// box), not zeroed. These pin the members that once started zeroed: a zero BodyID is body 0, and a zero AABox contains the origin.
public class DefaultMemberStateTests
{
	[Fact]
	public void ShapeFilterStartsWithInvalidBody()
	{
		Xunit.Assert.True(new ShapeFilter().mBodyID2.IsInvalid());
	}

	[Fact]
	public void CollidePointResultStartsWithInvalidBody()
	{
		Xunit.Assert.True(new CollidePointResult().mBodyID.IsInvalid());
	}

	[Fact]
	public void AABoxCastStartsWithEmptyBox()
	{
		Xunit.Assert.False(new AABoxCast().mBox.IsValid());
	}

	[Fact]
	public void SimShapeFilterWrapperReusedFromThreadStartsLikeNew()
	{
		Body body = Body.sFixedToWorld;
		SimShapeFilterWrapper first = SimShapeFilterWrapper.sAcquire(null, body);
		first.GetFilter().mBodyID2 = new BodyID(5);
		first.Release();

		SimShapeFilterWrapper reused = SimShapeFilterWrapper.sAcquire(null, body);
		Xunit.Assert.Same(first, reused);
		Xunit.Assert.True(reused.GetFilter().mBodyID2.IsInvalid());
		Xunit.Assert.IsNotType<SimShapeFilterWrapper>(reused.GetFilter());
		reused.Release();
	}
}
