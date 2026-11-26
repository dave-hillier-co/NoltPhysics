// SPDX-License-Identifier: MIT
using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.CSharp;

internal static class SelfTest
{
    public static int Run()
    {
        string prefix = "using System; using System.Buffers; using Pool = System.Buffers.ArrayPool<object>; struct WithReference { public object Value; } class Example { ";
        string suffix = " }";
        var cases = new (string Source, int Changes, bool Reject)[]
        {
            ("void M(object[] a) { Pool.Shared.Return(a); }", 1, false),
            ("void M(WithReference[] a) { ArrayPool<WithReference>.Shared.Return(a); }", 1, false),
            ("void M(int[] a) { ArrayPool<int>.Shared.Return(a); }", 0, false),
            ("void Return(object[] a) {} void M(object[] a) { Return(a); }", 0, false),
            ("void M(object[] a) { Pool.Shared.Return(a, clearArray: true); }", 0, false),
            ("void M(object[] a) { Pool.Shared.Return(clearArray: false, array: a); }", 1, false),
            ("bool SideEffect() => false; void M(object[] a) { Pool.Shared.Return(a, SideEffect()); }", 0, true),
            ("Pool GetPool() => Pool.Shared; object[] GetArray() => new object[1]; void M() { GetPool().Return(GetArray()); }", 1, false),
            ("void M<T>(T[] a) { ArrayPool<T>.Shared.Return(a); }", 0, true),
            ("void M<T>(T[] a) where T : unmanaged { ArrayPool<T>.Shared.Return(a); }", 0, false),
        };
        var references = ((string)AppContext.GetData("TRUSTED_PLATFORM_ASSEMBLIES")!).Split(Path.PathSeparator).Select(p => MetadataReference.CreateFromFile(p));
        foreach (var test in cases)
        {
            var tree = CSharpSyntaxTree.ParseText(prefix + test.Source + suffix);
            var compilation = CSharpCompilation.Create("Test", [tree], references, new CSharpCompilationOptions(OutputKind.DynamicallyLinkedLibrary));
            Adapter.RequireValid(compilation);
            var rule = new ClearReferencesRule(compilation.GetSemanticModel(tree));
            try
            {
                string output = rule.Visit(tree.GetRoot())!.ToFullString();
                if (test.Reject) throw new Exception("Expected diagnostic: " + test.Source);
                if (rule.Changes != test.Changes) throw new Exception("Unexpected changes: " + test.Source);
                var next = CSharpSyntaxTree.ParseText(output);
                var rebound = compilation.RemoveAllSyntaxTrees().AddSyntaxTrees(next);
                Adapter.RequireValid(rebound);
                var again = new ClearReferencesRule(rebound.GetSemanticModel(next));
                if (again.Visit(next.GetRoot())!.ToFullString() != output || again.Changes != 0) throw new Exception("Non-idempotent rule");
                if (test.Source.Contains("GetPool().Return(GetArray())") && !output.Contains("GetPool().Return(GetArray()")) throw new Exception("Receiver or argument side effects lost");
            }
            catch (InvalidOperationException) when (test.Reject) { }
        }
        foreach (bool enabled in new[] { false, true })
        {
            string source = prefix + "\n#if ACTIVE\nvoid M(object[] a) { Pool.Shared.Return(a); }\n#else\nvoid M(int[] a) { ArrayPool<int>.Shared.Return(a); }\n#endif\n" + suffix;
            var tree = CSharpSyntaxTree.ParseText(source, new CSharpParseOptions(preprocessorSymbols: enabled ? ["ACTIVE"] : []));
            var compilation = CSharpCompilation.Create("Conditional", [tree], references, new CSharpCompilationOptions(OutputKind.DynamicallyLinkedLibrary));
            Adapter.RequireValid(compilation);
            var rule = new ClearReferencesRule(compilation.GetSemanticModel(tree));
            rule.Visit(tree.GetRoot());
            if (rule.Changes != (enabled ? 1 : 0)) throw new Exception("Conditional compilation mismatch");
        }
        Console.WriteLine("12 semantic adapter tests passed (aliases, reference structs, overloads, side effects, generic constraints, symbols, idempotence).");
        return 0;
    }
}
