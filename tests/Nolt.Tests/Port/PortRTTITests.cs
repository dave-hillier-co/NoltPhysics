using System;
using System.Linq;

namespace Nolt.Tests;

public class PortRTTITests
{
	public class Shape
	{
		[Serialize(1)] public int mSecond;
		[Serialize(0)] public float mFirst;
		public int mNotSerialized;
	}

	public class BoxShapeSettings : Shape
	{
		[Serialize(1, "Extent")] public float mHalfExtent;
		[Serialize(0, "mDerivedFirst")] private readonly int _derivedFirst = 0;

		public int DerivedFirst => _derivedFirst;
	}

	public class MoreDerived : BoxShapeSettings
	{
		[Serialize(0)] public int mLeaf;
	}

	public struct Spring
	{
		public int mMode;
		public float mFrequency;
		public double mDamping;
	}

	public class SpringBox
	{
		public int mMode;
		public float mFrequency;
	}

	public class StructOuter
	{
		[Serialize(0)] public int mFirst;
		[SerializeMember(1, nameof(Spring.mMode), "mSpringMode")]
		[SerializeMember(2, nameof(Spring.mFrequency), "mFrequency")]
		[SerializeMember(4, nameof(Spring.mDamping), "mDamping")]
		public Spring mSpring;
		[Serialize(3)] public int mThird;
	}

	public class ClassOuter
	{
		[SerializeMember(1, nameof(SpringBox.mFrequency), "mFrequency")]
		[SerializeMember(0, nameof(SpringBox.mMode), "mMode")]
		public SpringBox mBox = new();
		[Serialize(2)] public int mAfter;
	}

	static PortRTTITests()
	{
		PortRTTI.Declare<Shape>();
		PortRTTI.Declare<BoxShapeSettings>();
		PortRTTI.Declare<MoreDerived>();
		PortRTTI.Declare<Spring>();
		PortRTTI.Declare<SpringBox>();
		PortRTTI.Declare<StructOuter>();
		PortRTTI.Declare<ClassOuter>();
	}

	[Fact]
	public void MembersOfMembersAreOrderedAmongOwnAttributes()
	{
		var attrs = PortRTTI.GetAttributes(typeof(StructOuter));
		Xunit.Assert.Equal(new[] { "mFirst", "mSpringMode", "mFrequency", "mThird", "mDamping" }, attrs.Select(a => a.Name).ToArray());
		Xunit.Assert.Equal(new[] { 0, 1, 2, 3, 4 }, attrs.Select(a => a.Order).ToArray());
		Xunit.Assert.Equal(new[] { typeof(int), typeof(int), typeof(float), typeof(int), typeof(double) }, attrs.Select(a => a.FieldType).ToArray());
		Xunit.Assert.All(attrs, a => Xunit.Assert.Equal(typeof(StructOuter), a.DeclaringType));
		Xunit.Assert.Equal("mSpring", attrs[1].Field.Name);
		Xunit.Assert.Equal("mFrequency", attrs[2].Member!.Name);
		Xunit.Assert.Null(attrs[0].Member);
		Xunit.Assert.Equal(new[] { "mMode", "mFrequency", "mAfter" }, PortRTTI.GetAttributes(typeof(ClassOuter)).Select(a => a.Name).ToArray());
	}

	[Fact]
	public void SetValueChangesNestedValueOfStructOuter()
	{
		var attrs = PortRTTI.GetAttributes(typeof(StructOuter));
		var o = new StructOuter { mSpring = new Spring { mMode = 1, mFrequency = 2, mDamping = 3 } };
		attrs[1].SetValue(o, 9);
		attrs[2].SetValue(o, 8.5f);
		attrs[4].SetValue(o, 7.25);
		Xunit.Assert.Equal(9, o.mSpring.mMode);
		Xunit.Assert.Equal(8.5f, o.mSpring.mFrequency);
		Xunit.Assert.Equal(7.25, o.mSpring.mDamping);
		Xunit.Assert.Equal(9, attrs[1].GetValue(o));
		Xunit.Assert.Equal(8.5f, attrs[2].GetValue(o));
		Xunit.Assert.Equal(7.25, attrs[4].GetValue(o));
	}

	[Fact]
	public void SetValueChangesNestedValueOfClassOuter()
	{
		var attrs = PortRTTI.GetAttributes(typeof(ClassOuter));
		var o = new ClassOuter();
		SpringBox box = o.mBox;
		attrs[0].SetValue(o, 4);
		attrs[1].SetValue(o, 1.5f);
		Xunit.Assert.Same(box, o.mBox);
		Xunit.Assert.Equal(4, box.mMode);
		Xunit.Assert.Equal(1.5f, box.mFrequency);
		Xunit.Assert.Equal(1.5f, attrs[1].GetValue(o));
	}

	[Fact]
	public void HashMatchesFnv1aFoldedTo32Bits()
	{
		// FNV-1a 64 of the name, folded as (uint32)(hash ^ (hash >> 32)); values computed from the C++ algorithm
		// Shape: 3308291604520544166, BoxShapeSettings: 435283807728003138
		Xunit.Assert.Equal(2167655945u, PortRTTI.GetHash("Shape"));
		// The test types are nested in this class, and a nested type is named Outer::Inner as in the source's RTTI
		Xunit.Assert.Equal("PortRTTITests::Shape", PortRTTI.GetName(typeof(Shape)));
		Xunit.Assert.Equal(PortRTTI.GetHash("PortRTTITests::Shape"), PortRTTI.GetHash(typeof(Shape)));
		Xunit.Assert.Equal("String", PortRTTI.GetName(typeof(string)));
		Xunit.Assert.Equal(638654483u, PortRTTI.GetHash("BoxShapeSettings"));
	}

	[Fact]
	public void AttributesAreBaseFirstAndSortedByOrder()
	{
		var names = PortRTTI.GetAttributes(typeof(MoreDerived)).Select(a => a.Name).ToArray();
		Xunit.Assert.Equal(new[] { "mFirst", "mSecond", "mDerivedFirst", "Extent", "mLeaf" }, names);
		Xunit.Assert.Equal(new[] { "mFirst", "mSecond" }, PortRTTI.GetAttributes(typeof(Shape)).Select(a => a.Name).ToArray());
	}

	[Fact]
	public void AttributesExposeFieldAndAccessors()
	{
		var attrs = PortRTTI.GetAttributes(typeof(BoxShapeSettings));
		Xunit.Assert.Equal(4, attrs.Length);
		Xunit.Assert.Equal(typeof(Shape), attrs[0].DeclaringType);
		Xunit.Assert.Equal(typeof(float), attrs[0].FieldType);
		Xunit.Assert.Equal("mHalfExtent", attrs[3].Field.Name);

		var o = new BoxShapeSettings();
		attrs[3].SetValue(o, 2.5f);
		attrs[2].SetValue(o, 7);
		Xunit.Assert.Equal(2.5f, o.mHalfExtent);
		Xunit.Assert.Equal(7, o.DerivedFirst);
		Xunit.Assert.Equal(2.5f, attrs[3].GetValue(o));
		Xunit.Assert.Same(attrs, PortRTTI.GetAttributes(typeof(BoxShapeSettings)));
	}

	[Fact]
	public void BaseClassCount()
	{
		Xunit.Assert.Equal(0, PortRTTI.GetBaseClassCount(typeof(Shape)));
		Xunit.Assert.Equal(1, PortRTTI.GetBaseClassCount(typeof(BoxShapeSettings)));
	}

	[Fact]
	public void SerializeAttributeCarriesOrderAndAlias()
	{
		var a = new SerializeAttribute(3);
		var b = new SerializeAttribute(4, "x");
		Xunit.Assert.Equal(3, a.Order);
		Xunit.Assert.Null(a.Alias);
		Xunit.Assert.Equal(4, b.Order);
		Xunit.Assert.Equal("x", b.Alias);
	}
}
