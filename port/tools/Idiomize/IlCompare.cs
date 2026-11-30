using System.Reflection;
using System.Reflection.Emit;
using System.Reflection.Metadata;
using System.Reflection.PortableExecutable;

// Compares method bodies of two builds of the same assembly, row by row. Metadata rows are emitted in declaration order, which a
// rename does not change, so every token operand stays the same; only string literals (nameof, caller argument expressions) may
// differ, and their operands are masked.
static class IlCompare
{
	static readonly OpCode[] sOneByte = new OpCode[256];
	static readonly OpCode[] sTwoByte = new OpCode[256];

	static IlCompare()
	{
		foreach (FieldInfo f in typeof(OpCodes).GetFields(BindingFlags.Public | BindingFlags.Static))
		{
			var op = (OpCode)f.GetValue(null)!;
			ushort v = (ushort)op.Value;
			if (op.Size == 1)
				sOneByte[v] = op;
			else
				sTwoByte[v & 0xff] = op;
		}
	}

	public static int Run(string inBefore, string inAfter)
	{
		using var pa = new PEReader(File.OpenRead(inBefore));
		using var pb = new PEReader(File.OpenRead(inAfter));
		MetadataReader ma = pa.GetMetadataReader(), mb = pb.GetMetadataReader();

		int problems = 0;
		void Check(string what, int a, int b)
		{
			if (a != b)
			{
				Console.WriteLine($"{what}: {a} vs {b}");
				++problems;
			}
		}
		Check("types", ma.TypeDefinitions.Count, mb.TypeDefinitions.Count);
		Check("methods", ma.MethodDefinitions.Count, mb.MethodDefinitions.Count);
		Check("fields", ma.FieldDefinitions.Count, mb.FieldDefinitions.Count);
		Check("member refs", ma.MemberReferences.Count, mb.MemberReferences.Count);
		Check("type refs", ma.TypeReferences.Count, mb.TypeReferences.Count);
		if (ma.TypeReferences.Count != mb.TypeReferences.Count)
		{
			var na = ma.TypeReferences.Select(h => TypeRefName(ma, h)).ToHashSet();
			var nb = mb.TypeReferences.Select(h => TypeRefName(mb, h)).ToHashSet();
			foreach (string n in na.Except(nb))
				Console.WriteLine($"  type ref only before: {n}");
			foreach (string n in nb.Except(na))
				Console.WriteLine($"  type ref only after: {n}");
		}
		if (problems > 0)
			return 1;

		int compared = 0, differing = 0;
		var ha = ma.MethodDefinitions.ToArray();
		var hb = mb.MethodDefinitions.ToArray();
		for (int i = 0; i < ha.Length; ++i)
		{
			MethodDefinition da = ma.GetMethodDefinition(ha[i]), db = mb.GetMethodDefinition(hb[i]);
			if (da.RelativeVirtualAddress == 0 && db.RelativeVirtualAddress == 0)
				continue;
			string name = Name(ma, da);
			if ((da.RelativeVirtualAddress == 0) != (db.RelativeVirtualAddress == 0))
			{
				Console.WriteLine($"body presence differs: {name}");
				++differing;
				continue;
			}
			MethodBodyBlock ba = pa.GetMethodBody(da.RelativeVirtualAddress), bb = pb.GetMethodBody(db.RelativeVirtualAddress);
			++compared;
			string? why = null;
			if (ba.MaxStack != bb.MaxStack)
				why = "max stack";
			else if (!ba.LocalSignature.IsNil && !ma.GetBlobBytes(ma.GetStandaloneSignature(ba.LocalSignature).Signature).AsSpan().SequenceEqual(mb.GetBlobBytes(mb.GetStandaloneSignature(bb.LocalSignature).Signature)))
				why = "locals";
			else if (ba.ExceptionRegions.Length != bb.ExceptionRegions.Length)
				why = "exception regions";
			else
			{
				byte[] ia = Masked(ba.GetILBytes()!), ib = Masked(bb.GetILBytes()!);
				if (!ia.AsSpan().SequenceEqual(ib))
					why = "il";
			}
			if (why != null)
			{
				if (differing < 50)
					Console.WriteLine($"{why} differs: {name}");
				++differing;
			}
		}
		Console.WriteLine($"compared {compared} method bodies, {differing} differ");
		return differing == 0 ? 0 : 1;
	}

	static string TypeRefName(MetadataReader inReader, TypeReferenceHandle inHandle)
	{
		TypeReference t = inReader.GetTypeReference(inHandle);
		return $"{inReader.GetString(t.Namespace)}.{inReader.GetString(t.Name)}";
	}

	static string Name(MetadataReader inReader, MethodDefinition inMethod)
	{
		TypeDefinition t = inReader.GetTypeDefinition(inMethod.GetDeclaringType());
		return $"{inReader.GetString(t.Namespace)}.{inReader.GetString(t.Name)}::{inReader.GetString(inMethod.Name)}";
	}

	// Copy of the IL with the operands of ldstr zeroed
	static byte[] Masked(byte[] inIL)
	{
		byte[] il = (byte[])inIL.Clone();
		int p = 0;
		while (p < il.Length)
		{
			OpCode op;
			if (il[p] == 0xfe)
			{
				op = sTwoByte[il[p + 1]];
				p += 2;
			}
			else
			{
				op = sOneByte[il[p]];
				p += 1;
			}
			int size = op.OperandType switch
			{
				OperandType.InlineNone => 0,
				OperandType.ShortInlineBrTarget or OperandType.ShortInlineI or OperandType.ShortInlineVar => 1,
				OperandType.InlineVar => 2,
				OperandType.InlineI8 or OperandType.InlineR => 8,
				OperandType.InlineSwitch => 4 + 4 * BitConverter.ToInt32(il, p),
				_ => 4,
			};
			if (op.OperandType == OperandType.InlineString)
				Array.Clear(il, p, 4);
			p += size;
		}
		return il;
	}
}
