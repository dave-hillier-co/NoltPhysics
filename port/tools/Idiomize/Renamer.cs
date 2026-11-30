using System.Text;
using System.Text.RegularExpressions;
using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.CSharp;
using Microsoft.CodeAnalysis.CSharp.Syntax;
using Microsoft.CodeAnalysis.MSBuild;

static class Renamer
{
	// Build configurations whose #if branches between them cover the code. Name, MSBuild properties, whether only the library is
	// loaded (tests and samples have no SIMD branches) and whether it targets x64 (restored with that runtime identifier first).
	static readonly (string Name, Dictionary<string, string> Props, bool LibraryOnly, bool X64)[] sConfigs =
	[
		("default", new(), false, false),
		("release", new() { ["Configuration"] = "Release", ["JoltAsserts"] = "false" }, false, false),
		("renderer", new() { ["JoltDebugRenderer"] = "true" }, false, false),
		("double", new() { ["JoltDoublePrecision"] = "true" }, false, false),
		("fma", new() { ["NoltFma"] = "true" }, false, false),
		("scalar", new() { ["NoltSimd"] = "none" }, false, false),
		("sse", new() { ["NoltSimd"] = "sse4.2", ["RuntimeIdentifier"] = "osx-x64" }, true, true),
		("avx2", new() { ["NoltSimd"] = "avx2", ["RuntimeIdentifier"] = "osx-x64" }, true, true),
		("avx512", new() { ["NoltSimd"] = "avx512", ["RuntimeIdentifier"] = "osx-x64" }, true, true),
		("avx2-fma", new() { ["NoltSimd"] = "avx2", ["NoltFma"] = "true", ["RuntimeIdentifier"] = "osx-x64" }, true, true),
		("avx512-fma", new() { ["NoltSimd"] = "avx512", ["NoltFma"] = "true", ["RuntimeIdentifier"] = "osx-x64" }, true, true),
		("scalar-fma", new() { ["NoltSimd"] = "none", ["NoltFma"] = "true" }, true, false),
		("scalar-double", new() { ["NoltSimd"] = "none", ["JoltDoublePrecision"] = "true" }, true, false),
		("sse-double", new() { ["NoltSimd"] = "sse4.2", ["JoltDoublePrecision"] = "true", ["RuntimeIdentifier"] = "osx-x64" }, true, true),
		("release-renderer", new() { ["Configuration"] = "Release", ["JoltAsserts"] = "false", ["JoltDebugRenderer"] = "true" }, false, false),
	];

	static readonly Dictionary<string, string> sAliases = new()
	{
		["uint8"] = "byte", ["uint16"] = "ushort", ["uint32"] = "uint", ["uint64"] = "ulong", ["int32"] = "int", ["int64"] = "long", ["size_t"] = "nuint",
		["BVec16Arg"] = "BVec16", ["ColorArg"] = "Color", ["DMat44Arg"] = "DMat44", ["DVec3Arg"] = "DVec3", ["Mat44Arg"] = "Mat44",
		["QuatArg"] = "Quat", ["UVec4Arg"] = "UVec4", ["Vec3Arg"] = "Vec3", ["Vec4Arg"] = "Vec4",
	};

	static readonly Regex sCandidate = new(@"^((m|s|c|E)[A-Z]|(in|io|out)[A-Z])|[a-z0-9]_[A-Za-z0-9]", RegexOptions.Compiled);

	// State unioned across configurations
	static readonly Dictionary<string, (string Old, string New, string Kind)> sRenames = [];
	static readonly Dictionary<string, string> sBlocked = []; // key -> reason
	static readonly Dictionary<string, string> sParent = []; // union-find over keys whose names must stay equal
	static readonly Dictionary<(string Path, int Start, int Length), (string? Key, string Text)> sEdits = [];
	static readonly List<string> sConflicts = [];
	static readonly Dictionary<string, HashSet<int>> sActiveLines = [];
	static HashSet<string> sKinds = [];
	static readonly HashSet<string> sGetters = []; // doc ids of methods that become properties
	// doc ids of SetX methods that become the setter of property X, with what the merge needs
	static readonly Dictionary<string, SetterPlan> sSetters = [];

	sealed record SetterPlan(string Field, bool AtSetter);
	static string sRepo = "";

	public static async Task<int> RunAsync(string[] inArgs)
	{
		sRepo = Path.GetFullPath(inArgs[1]).TrimEnd('/');
		bool dry_run = inArgs.Contains("--dry-run");
		int k = Array.IndexOf(inArgs, "--kinds");
		sKinds = k >= 0 ? inArgs[k + 1].Split(',').ToHashSet() : [];
		int r = Array.IndexOf(inArgs, "--report");
		string report = r >= 0 ? inArgs[r + 1] : Path.Combine(Path.GetTempPath(), "idiomize-report.txt");
		int c = Array.IndexOf(inArgs, "--configs");
		var configs = c >= 0 ? sConfigs.Where(x => inArgs[c + 1].Split(',').Contains(x.Name)).ToArray() : sConfigs;

		foreach (var config in configs)
		{
			var started = DateTime.Now;
			if (config.X64)
				Restore(Path.Combine(sRepo, "src/Nolt/Nolt.csproj"), "osx-x64");
			using MSBuildWorkspace ws = MSBuildWorkspace.Create(config.Props);
			var failures = new List<string>();
			ws.RegisterWorkspaceFailedHandler(e => { if (e.Diagnostic.Kind == WorkspaceDiagnosticKind.Failure) failures.Add(e.Diagnostic.Message); });
			if (config.LibraryOnly)
				await ws.OpenProjectAsync(Path.Combine(sRepo, "src/Nolt/Nolt.csproj"));
			else
			{
				await ws.OpenProjectAsync(Path.Combine(sRepo, "tests/Nolt.Tests/Nolt.Tests.csproj"));
				await ws.OpenProjectAsync(Path.Combine(sRepo, "samples/PerformanceTest/PerformanceTest.csproj"));
				await ws.OpenProjectAsync(Path.Combine(sRepo, "samples/HelloWorld/HelloWorld.csproj"));
				await ws.OpenProjectAsync(Path.Combine(sRepo, "samples/WrapperBenchmark/Nolt.WrapperBench/Nolt.WrapperBench.csproj"));
			}
			foreach (string f in failures.Distinct().Take(5))
				Console.WriteLine($"  [{config.Name}] workspace: {f}");

			var compilations = new List<Compilation>();
			foreach (Project p in ws.CurrentSolution.Projects)
			{
				Compilation comp = (await p.GetCompilationAsync())!;
				int errors = comp.GetDiagnostics().Count(d => d.Severity == DiagnosticSeverity.Error);
				Console.WriteLine($"  [{config.Name}] {p.Name}: {comp.SyntaxTrees.Count()} trees, {errors} errors");
				compilations.Add(comp);
			}
			Collect(compilations);
			Console.WriteLine($"[{config.Name}] done in {(DateTime.Now - started).TotalSeconds:F0} s: {sRenames.Count} renames, {sBlocked.Count} blocked, {sEdits.Count} edits");
		}
		if (configs.Any(x => x.X64))
			Restore(Path.Combine(sRepo, "src/Nolt/Nolt.csproj"), null);

		PropagateBlocks();
		WriteReport(report);
		if (!dry_run)
			Apply();
		Console.WriteLine($"renames {sRenames.Count}, blocked {sBlocked.Count(b => sRenames.ContainsKey(b.Key))}, conflicts {sConflicts.Count}; report {report}");
		return sConflicts.Count == 0 ? 0 : 1;
	}

	static void Restore(string inProject, string? inRid)
	{
		var psi = new System.Diagnostics.ProcessStartInfo("dotnet", inRid != null ? $"restore \"{inProject}\" -r {inRid}" : $"restore \"{inProject}\"") { RedirectStandardOutput = true };
		using var proc = System.Diagnostics.Process.Start(psi)!;
		proc.StandardOutput.ReadToEnd();
		proc.WaitForExit();
	}

	static bool Owned(string? inPath)
	{
		if (inPath == null || !inPath.StartsWith(sRepo + "/"))
			return false;
		string rel = inPath[(sRepo.Length + 1)..];
		return (rel.StartsWith("src/") || rel.StartsWith("tests/") || rel.StartsWith("samples/"))
			&& !rel.Contains("/obj/") && !rel.Contains("/bin/") && !rel.StartsWith("samples/WrapperBenchmark/JoltSharp");
	}

	// ---------------------------------------------------------------------------------------------------------------------------
	// Naming rules

	static bool Prefixed(string inName, string inPrefix) => inName.Length > inPrefix.Length && inName.StartsWith(inPrefix, StringComparison.Ordinal) && char.IsUpper(inName[inPrefix.Length]);

	static bool IsSnake(string inName) => inName.Contains('_') && !inName.StartsWith('_') && !inName.EndsWith('_') && !inName.Contains("__") && inName.Any(char.IsLower);

	public static string Camel(string inName)
	{
		int run = 0;
		while (run < inName.Length && char.IsUpper(inName[run]))
			++run;
		if (run == 0)
			return inName;
		if (run == 1 || run == inName.Length)
			return inName[..run].ToLowerInvariant() + inName[run..];
		if (char.IsLower(inName[run]))
			return inName[..(run - 1)].ToLowerInvariant() + inName[(run - 1)..];
		return inName[..run].ToLowerInvariant() + inName[run..];
	}

	static string SnakeToCamel(string inName)
	{
		string[] parts = inName.Split('_', StringSplitOptions.RemoveEmptyEntries);
		var sb = new StringBuilder(Camel(parts[0]));
		foreach (string p in parts.Skip(1))
			sb.Append(char.ToUpperInvariant(p[0])).Append(p.AsSpan(1));
		return sb.ToString();
	}

	static string Pascal(string inName) => char.ToUpperInvariant(inName[0]) + inName[1..];

	static bool Publicish(ISymbol inSymbol) => inSymbol.DeclaredAccessibility is Accessibility.Public or Accessibility.Protected or Accessibility.ProtectedOrInternal;

	// The new name of a symbol under the selected kinds, or null if it keeps its name. inSymbol is normalized.
	static (string New, string Kind)? Rule(ISymbol inSymbol)
	{
		string n = inSymbol.Name;
		if (inSymbol is IMethodSymbol sm && sSetters.ContainsKey(sm.GetDocumentationCommentId() ?? ""))
			return (n[3..], "setters");
		if (inSymbol is IMethodSymbol gm && sGetters.Contains(gm.GetDocumentationCommentId() ?? ""))
			return (n.StartsWith("Get", StringComparison.Ordinal) ? n[3..] : n, "getters");
		switch (inSymbol)
		{
			case IFieldSymbol f when f.ContainingType.TypeKind == TypeKind.Enum || f.IsImplicitlyDeclared:
				return null;
			case IFieldSymbol f when Prefixed(n, "c") && (f.IsConst || (f.IsStatic && f.IsReadOnly)):
				return ("consts", n[1..]).Swap();
			case IFieldSymbol f when Prefixed(n, "m") && !f.IsStatic:
				return Publicish(f) ? (n[1..], "pubfields") : ("_" + Camel(n[1..]), "fields");
			case IFieldSymbol f when Prefixed(n, "s") && f.IsStatic:
				bool thread_static = f.GetAttributes().Any(a => a.AttributeClass?.Name == "ThreadStaticAttribute");
				return (Publicish(f) ? n[1..] : (thread_static ? "t_" : "s_") + Camel(n[1..]), "statics");
			case IPropertySymbol p when p.ExplicitInterfaceImplementations.Length > 0:
				return Rule(p.ExplicitInterfaceImplementations[0].OriginalDefinition);
			case IPropertySymbol p when Prefixed(n, "m") && !p.IsIndexer:
				return (n[1..], "pubfields");
			case IMethodSymbol m when m.ExplicitInterfaceImplementations.Length > 0:
				return Rule(m.ExplicitInterfaceImplementations[0].OriginalDefinition);
			case IMethodSymbol m when m.MethodKind == MethodKind.Ordinary && m.IsStatic && Prefixed(n, "s"):
				return (n[1..], "methods");
			case IMethodSymbol m when m.MethodKind == MethodKind.LocalFunction && IsSnake(n):
				return (Pascal(SnakeToCamel(n)), "locals");
			case IParameterSymbol p when p.IsImplicitlyDeclared || p.IsThis:
				return null;
			case IParameterSymbol when Prefixed(n, "out"):
				return (Camel(n[3..]), "params");
			case IParameterSymbol when Prefixed(n, "in") || Prefixed(n, "io"):
				return (Camel(n[2..]), "params");
			case IParameterSymbol when IsSnake(n):
				return (SnakeToCamel(n), "params");
			// Only constants: a cX that is not constant may be camelCase already (c_to_b1 became cToB1)
			case ILocalSymbol { IsConst: true } when Prefixed(n, "c"):
				return (n[1..], "locals");
			case ILocalSymbol l when IsSnake(n):
				return (l.IsConst ? Pascal(SnakeToCamel(n)) : SnakeToCamel(n), "locals");
			case INamedTypeSymbol t when t.TypeKind == TypeKind.Enum && Prefixed(n, "E"):
				return (n[1..], "enums");
		}
		return null;
	}

	static (string, string) Swap(this (string Kind, string New) inValue) => (inValue.New, inValue.Kind);

	static readonly HashSet<string> sReservedContextual = ["var", "nameof", "dynamic", "await", "yield", "_", "args", "global"];

	// value and field are keywords only inside accessors (and indexer parameters are visible there)
	static bool BadIdentifier(string inName, ISymbol inSymbol) =>
		inName.Length == 0 || char.IsDigit(inName[0]) || SyntaxFacts.GetKeywordKind(inName) != SyntaxKind.None || sReservedContextual.Contains(inName)
		|| (inName is "value" or "field" && InAccessor(inSymbol));

	static bool InAccessor(ISymbol inSymbol)
	{
		for (ISymbol? s = inSymbol.ContainingSymbol; s != null; s = s.ContainingSymbol)
			if (s is IPropertySymbol or IEventSymbol or IMethodSymbol { MethodKind: MethodKind.PropertyGet or MethodKind.PropertySet or MethodKind.EventAdd or MethodKind.EventRemove })
				return true;
		return false;
	}

	// ---------------------------------------------------------------------------------------------------------------------------
	// Symbol keys

	static ISymbol Normalize(ISymbol inSymbol)
	{
		switch (inSymbol)
		{
			case IMethodSymbol m:
				return (m.ReducedFrom ?? m).OriginalDefinition;
			case IParameterSymbol p when p.ContainingSymbol is IMethodSymbol m:
			{
				int ordinal = p.Ordinal + (m.ReducedFrom != null ? 1 : 0);
				IMethodSymbol orig = (m.ReducedFrom ?? m).OriginalDefinition;
				return ordinal < orig.Parameters.Length ? orig.Parameters[ordinal] : p;
			}
			case IParameterSymbol p when p.ContainingSymbol is IPropertySymbol prop:
				return prop.OriginalDefinition.Parameters[p.Ordinal];
			default:
				return inSymbol.OriginalDefinition;
		}
	}

	static string? Key(ISymbol inSymbol)
	{
		switch (inSymbol)
		{
			case ILocalSymbol or IParameterSymbol or IMethodSymbol { MethodKind: MethodKind.LocalFunction }:
			{
				Location? loc = inSymbol.Locations.FirstOrDefault(l => l.IsInSource);
				if (loc == null || !Owned(loc.SourceTree!.FilePath))
					return null;
				return $"L|{loc.SourceTree.FilePath}|{loc.SourceSpan.Start}";
			}
			case INamedTypeSymbol t:
				return Owned(t.Locations.FirstOrDefault(l => l.IsInSource)?.SourceTree?.FilePath) ? "T|" + t.GetDocumentationCommentId() : null;
			case IMethodSymbol sm when sSetters.ContainsKey(sm.GetDocumentationCommentId() ?? ""):
				return "S|" + sm.GetDocumentationCommentId();
			case IMethodSymbol gm when sGetters.Contains(gm.GetDocumentationCommentId() ?? ""):
				return "G|" + gm.GetDocumentationCommentId();
			case IFieldSymbol or IPropertySymbol or IMethodSymbol or IEventSymbol:
			{
				if (!Owned(inSymbol.Locations.FirstOrDefault(l => l.IsInSource)?.SourceTree?.FilePath))
					return null;
				// Overloads share a key: they are renamed together, and the key does not depend on parameter types that differ between
				// configurations (RVec3)
				string category = inSymbol is IMethodSymbol ? "method" : "member";
				return $"M|{inSymbol.ContainingType.GetDocumentationCommentId()}|{inSymbol.Name}|{category}";
			}
		}
		return null;
	}

	static string Find(string inKey)
	{
		while (sParent.TryGetValue(inKey, out string? p) && p != inKey)
			inKey = p;
		return inKey;
	}

	static void Union(string? inA, string? inB)
	{
		if (inA == null || inB == null)
			return;
		string a = Find(inA), b = Find(inB);
		if (a != b)
			sParent[a] = b;
	}

	static void Block(string? inKey, string inReason)
	{
		if (inKey != null && sRenames.ContainsKey(inKey))
			sBlocked.TryAdd(inKey, inReason);
	}

	// Final name of a symbol under the current plan
	static string Final(ISymbol inSymbol)
	{
		string? key = Key(Normalize(inSymbol));
		if (key != null && sRenames.TryGetValue(key, out var r) && !sBlocked.ContainsKey(key))
			return r.New;
		return inSymbol.Name;
	}

	// ---------------------------------------------------------------------------------------------------------------------------
	// Collection, per configuration

	static void Collect(List<Compilation> inCompilations)
	{
		var global_type_names = new HashSet<string>(); // types reachable by simple name through global usings
		var simple_type_refs = new Dictionary<string, HashSet<INamedTypeSymbol>>(); // simple names that bind to types or namespaces -> innermost types they appear in

		var trees = new List<(SemanticModel Model, SyntaxTree Tree)>();
		var seen = new HashSet<string>();
		foreach (Compilation comp in inCompilations)
			foreach (SyntaxTree tree in comp.SyntaxTrees)
				if (Owned(tree.FilePath) && seen.Add(tree.FilePath))
					trees.Add((comp.GetSemanticModel(tree), tree));

		foreach (Compilation comp in inCompilations)
			foreach (SyntaxTree tree in comp.SyntaxTrees)
				foreach (UsingDirectiveSyntax u in tree.GetRoot().DescendantNodes().OfType<UsingDirectiveSyntax>())
					if (u.GlobalKeyword.IsKind(SyntaxKind.GlobalKeyword) && u.Alias == null && u.StaticKeyword.IsKind(SyntaxKind.None)
						&& comp.GetSemanticModel(tree).GetSymbolInfo(u.NamespaceOrType).Symbol is INamespaceSymbol ns)
						foreach (INamedTypeSymbol t in ns.GetTypeMembers())
							global_type_names.Add(t.Name);

		// 1. Declarations: planned renames
		var types = new List<INamedTypeSymbol>();
		foreach (var (model, tree) in trees)
		{
			foreach (SyntaxNode node in tree.GetRoot().DescendantNodes())
			{
				ISymbol? declared = node switch
				{
					VariableDeclaratorSyntax or ParameterSyntax or PropertyDeclarationSyntax or MethodDeclarationSyntax or EnumDeclarationSyntax
						or SingleVariableDesignationSyntax or ForEachStatementSyntax or CatchDeclarationSyntax or LocalFunctionStatementSyntax
						or BaseTypeDeclarationSyntax or EventDeclarationSyntax => model.GetDeclaredSymbol(node),
					_ => null,
				};
				if (declared is INamedTypeSymbol nt)
					types.Add(nt);
				if (declared == null)
					continue;
				if (sKinds.Contains("getters") && node is MethodDeclarationSyntax md && declared is IMethodSymbol dm && GetterCandidate(md, dm))
					sGetters.Add(dm.GetDocumentationCommentId()!);
				if (sKinds.Contains("setters") && node is MethodDeclarationSyntax smd && declared is IMethodSymbol sdm && SetterCandidate(smd, sdm, model) is SetterPlan plan)
					sSetters[sdm.GetDocumentationCommentId()!] = plan;
				Plan(Normalize(declared));
			}
		}

		// Families: overrides and interface implementations keep equal names
		foreach (INamedTypeSymbol t in types)
		{
			foreach (ISymbol m in t.GetMembers())
			{
				ISymbol? overridden = m switch
				{
					IMethodSymbol ms => ms.OverriddenMethod,
					IPropertySymbol ps => ps.OverriddenProperty,
					IEventSymbol es => es.OverriddenEvent,
					_ => null,
				};
				if (overridden != null)
					UnionMembers(m, overridden);
			}
			foreach (INamedTypeSymbol i in t.AllInterfaces)
				foreach (ISymbol im in i.GetMembers())
					if (t.FindImplementationForInterfaceMember(im) is ISymbol impl)
						UnionMembers(impl, im);
		}

		// 2. References: simple names that bind to types, for the member clash check
		foreach (var (model, tree) in trees)
		{
			foreach (IdentifierNameSyntax id in tree.GetRoot().DescendantNodes().OfType<IdentifierNameSyntax>())
			{
				if (id.Parent is MemberAccessExpressionSyntax ma && ma.Name == id || id.Parent is QualifiedNameSyntax qn && qn.Right == id)
					continue;
				if (model.GetSymbolInfo(id).Symbol is INamedTypeSymbol or INamespaceSymbol && model.GetEnclosingSymbol(id.SpanStart) is ISymbol enclosing)
				{
					INamedTypeSymbol? where = enclosing as INamedTypeSymbol ?? enclosing.ContainingType;
					if (where == null)
						continue;
					if (!simple_type_refs.TryGetValue(id.Identifier.ValueText, out var set))
						simple_type_refs[id.Identifier.ValueText] = set = new HashSet<INamedTypeSymbol>(SymbolEqualityComparer.Default);
					set.Add(where.OriginalDefinition);
				}
			}
		}

		// 3. Clashes. Two rounds: a blocked rename restores an old name, which could in principle clash again.
		var scopes = new List<LocalScope>();
		foreach (var (model, tree) in trees)
			GatherLocals(model, tree, scopes);
		for (int round = 0; round < 2; ++round)
		{
			foreach (INamedTypeSymbol t in types)
				CheckMembers(t, simple_type_refs);
			CheckTypes(types, global_type_names);
			foreach (LocalScope scope in scopes)
				CheckLocals(scope);
		}

		// 4. Occurrences: edits for every identifier token that names a renamed symbol, and Serialize aliases
		foreach (var (model, tree) in trees)
			Occurrences(model, tree);
	}

	static readonly HashSet<string> sPatternMethods = ["GetEnumerator", "GetAwaiter", "GetPinnableReference", "GetResult", "IsCompleted", "GetHashCode", "GetValueOrDefault"];

	static bool GetterCandidate(MethodDeclarationSyntax inDecl, IMethodSymbol inMethod)
	{
		string n = inMethod.Name;
		if (!(Prefixed(n, "Get") || Prefixed(n, "Is") || Prefixed(n, "Has")) || sPatternMethods.Contains(n))
			return false;
		if (inMethod.MethodKind != MethodKind.Ordinary || inMethod.IsStatic || inMethod.IsVirtual || inMethod.IsAbstract || inMethod.IsOverride || inMethod.IsExtern
			|| inMethod.IsGenericMethod || inMethod.Parameters.Length != 0 || inMethod.ReturnsVoid || inMethod.ExplicitInterfaceImplementations.Length != 0
			|| inMethod.PartialDefinitionPart != null || inMethod.PartialImplementationPart != null || inMethod.ContainingType.TypeKind == TypeKind.Interface)
			return false;
		foreach (INamedTypeSymbol i in inMethod.ContainingType.AllInterfaces)
			foreach (ISymbol im in i.GetMembers())
				if (SymbolEqualityComparer.Default.Equals(inMethod.ContainingType.FindImplementationForInterfaceMember(im), inMethod))
					return false;
		if (inDecl.ExpressionBody == null || inDecl.Body != null)
			return false;
		foreach (SyntaxNode node in inDecl.ExpressionBody.Expression.DescendantNodesAndSelf())
			if (node is InvocationExpressionSyntax or BaseObjectCreationExpressionSyntax or AssignmentExpressionSyntax or AnonymousFunctionExpressionSyntax
				or StackAllocArrayCreationExpressionSyntax or ImplicitStackAllocArrayCreationExpressionSyntax or ThrowExpressionSyntax or AwaitExpressionSyntax
				or ArrayCreationExpressionSyntax or ImplicitArrayCreationExpressionSyntax or SwitchExpressionSyntax
				|| node is PrefixUnaryExpressionSyntax pu && pu.Kind() is SyntaxKind.PreIncrementExpression or SyntaxKind.PreDecrementExpression
				|| node is PostfixUnaryExpressionSyntax po && po.Kind() is SyntaxKind.PostIncrementExpression or SyntaxKind.PostDecrementExpression)
				return false;
		return true;
	}

	static bool HasDoc(SyntaxNode inNode) => inNode.GetLeadingTrivia().Any(t => t.IsKind(SyntaxKind.SingleLineDocumentationCommentTrivia) || t.IsKind(SyntaxKind.MultiLineDocumentationCommentTrivia) || t.IsKind(SyntaxKind.SingleLineCommentTrivia));

	// The field a property's only accessor returns (T X => f; or T X { get => f; }), or null
	static IFieldSymbol? ReturnedField(PropertyDeclarationSyntax inDecl, SemanticModel inModel)
	{
		ExpressionSyntax? e = inDecl.ExpressionBody?.Expression;
		if (e == null && inDecl.AccessorList is { Accessors.Count: 1 } list && list.Accessors[0].Keyword.IsKind(SyntaxKind.GetKeyword))
			e = list.Accessors[0].ExpressionBody?.Expression;
		if (e is MemberAccessExpressionSyntax { Expression: ThisExpressionSyntax } tm)
			e = tm.Name;
		return e is IdentifierNameSyntax id ? inModel.GetSymbolInfo(id).Symbol as IFieldSymbol : null;
	}

	static readonly Dictionary<string, (PropertyDeclarationSyntax Decl, MethodDeclarationSyntax Setter)> sSetterSyntax = [];

	static SetterPlan? SetterCandidate(MethodDeclarationSyntax inDecl, IMethodSymbol inMethod, SemanticModel inModel)
	{
		string n = inMethod.Name;
		if (!Prefixed(n, "Set") || inMethod.MethodKind != MethodKind.Ordinary || inMethod.IsStatic || inMethod.IsVirtual || inMethod.IsAbstract || inMethod.IsOverride
			|| inMethod.IsGenericMethod || inMethod.Parameters.Length != 1 || !inMethod.ReturnsVoid || inMethod.ExplicitInterfaceImplementations.Length != 0
			|| inMethod.Parameters[0].RefKind is not (RefKind.None or RefKind.In) || inMethod.ContainingType.TypeKind == TypeKind.Interface)
			return null;
		foreach (INamedTypeSymbol i in inMethod.ContainingType.AllInterfaces)
			foreach (ISymbol im in i.GetMembers())
				if (SymbolEqualityComparer.Default.Equals(inMethod.ContainingType.FindImplementationForInterfaceMember(im), inMethod))
					return null;
		if (inDecl.ExpressionBody?.Expression is not AssignmentExpressionSyntax { RawKind: (int)SyntaxKind.SimpleAssignmentExpression } assign || inDecl.Body != null)
			return null;
		ExpressionSyntax left = assign.Left is MemberAccessExpressionSyntax { Expression: ThisExpressionSyntax } tm ? tm.Name : assign.Left;
		if (left is not IdentifierNameSyntax lid || inModel.GetSymbolInfo(lid).Symbol is not IFieldSymbol field || field.IsStatic
			|| !SymbolEqualityComparer.Default.Equals(field.ContainingType, inMethod.ContainingType))
			return null;
		if (assign.Right is not IdentifierNameSyntax rid || !SymbolEqualityComparer.Default.Equals(inModel.GetSymbolInfo(rid).Symbol, inMethod.Parameters[0]))
			return null;
		var props = inMethod.ContainingType.GetMembers(n[3..]).OfType<IPropertySymbol>().ToList();
		if (props.Count != 1)
			return null;
		IPropertySymbol prop = props[0];
		if (prop.IsStatic || prop.IsIndexer || prop.ReturnsByRef || prop.ReturnsByRefReadonly || prop.SetMethod != null || prop.IsVirtual || prop.IsAbstract || prop.IsOverride
			|| !SymbolEqualityComparer.Default.Equals(prop.Type, inMethod.Parameters[0].Type) || prop.DeclaringSyntaxReferences.Length != 1)
			return null;
		if (prop.DeclaringSyntaxReferences[0].GetSyntax() is not PropertyDeclarationSyntax pdecl || pdecl.SyntaxTree != inDecl.SyntaxTree)
			return null;
		if (!SymbolEqualityComparer.Default.Equals(ReturnedField(pdecl, inModel), field))
			return null;
		bool setter_doc = HasDoc(inDecl), getter_doc = HasDoc(pdecl);
		if (setter_doc && getter_doc)
			return null;
		sSetterSyntax[inMethod.GetDocumentationCommentId()!] = (pdecl, inDecl);
		return new SetterPlan(lid.Identifier.ValueText, setter_doc);
	}

	// The invocation that calls the method named by inName, if inName is the invoked expression
	static InvocationExpressionSyntax? InvocationOf(SimpleNameSyntax inName)
	{
		SyntaxNode target = inName;
		if (inName.Parent is MemberAccessExpressionSyntax ma && ma.Name == inName)
			target = ma;
		else if (inName.Parent is MemberBindingExpressionSyntax mb && mb.Name == inName)
			target = mb;
		return target.Parent is InvocationExpressionSyntax inv && inv.Expression == target ? inv : null;
	}

	static void Plan(ISymbol inSymbol)
	{
		string? key = Key(inSymbol);
		if (key == null)
			return;
		var rule = Rule(inSymbol);
		if (rule == null || !sKinds.Contains(rule.Value.Kind))
			return;
		string old = inSymbol is IMethodSymbol or IPropertySymbol && inSymbol.Name.Contains('.') ? inSymbol.Name[(inSymbol.Name.LastIndexOf('.') + 1)..] : inSymbol.Name;
		if (old == rule.Value.New && rule.Value.Kind != "getters")
			return;
		if (sRenames.TryGetValue(key, out var existing))
		{
			if (existing.New != rule.Value.New)
				Block(key, $"configurations disagree: {existing.New} / {rule.Value.New}");
			return;
		}
		sRenames[key] = (old, rule.Value.New, rule.Value.Kind);
		if (BadIdentifier(rule.Value.New, inSymbol))
			Block(key, $"'{rule.Value.New}' is a keyword or reserved");
	}

	// Overrides and interface implementations must keep one name. Parameter names may differ between them in C#, so parameters are
	// not joined.
	static void UnionMembers(ISymbol inA, ISymbol inB) => Union(Key(Normalize(inA)), Key(Normalize(inB)));

	static bool Renamed(ISymbol inSymbol, out string? outKey)
	{
		outKey = Key(Normalize(inSymbol));
		return outKey != null && sRenames.ContainsKey(outKey) && !sBlocked.ContainsKey(outKey);
	}

	// True if member lookup from code in inWhere can find members of inType: inWhere is inType, nested in it, or derived from it
	static bool SeesMembersOf(INamedTypeSymbol inWhere, INamedTypeSymbol inType)
	{
		for (INamedTypeSymbol? c = inWhere; c != null; c = c.ContainingType)
			for (INamedTypeSymbol? b = c; b != null; b = b.BaseType)
				if (SymbolEqualityComparer.Default.Equals(b.OriginalDefinition, inType.OriginalDefinition))
					return true;
		return false;
	}

	static void CheckMembers(INamedTypeSymbol inType, Dictionary<string, HashSet<INamedTypeSymbol>> inSimpleTypeRefs)
	{
		var entries = new List<(ISymbol Symbol, string Old, string Final)>();
		void Add(ISymbol s)
		{
			if (s.IsImplicitlyDeclared || s is IMethodSymbol { MethodKind: not MethodKind.Ordinary } || s.Name.Contains('.'))
				return;
			// A setter merged into its property disappears
			if (s is IMethodSymbol sm && sSetters.ContainsKey(sm.GetDocumentationCommentId() ?? ""))
				return;
			entries.Add((s, s.Name, Final(s)));
		}
		foreach (ISymbol m in inType.GetMembers())
			Add(m);
		// Type parameters, and members of containing types: a nested type's member hides them from code inside it
		for (INamedTypeSymbol? c = inType; c != null; c = c.ContainingType)
			foreach (ITypeParameterSymbol tp in c.TypeParameters)
				entries.Add((tp, tp.Name, tp.Name));
		for (INamedTypeSymbol? c = inType.ContainingType; c != null; c = c.ContainingType)
			foreach (ISymbol m in c.GetMembers())
				Add(m);
		for (INamedTypeSymbol? b = inType.BaseType; b != null; b = b.BaseType)
			foreach (ISymbol m in b.GetMembers())
				if (m.DeclaredAccessibility != Accessibility.Private)
					Add(m);
		if (inType.TypeKind == TypeKind.Interface)
			foreach (INamedTypeSymbol i in inType.AllInterfaces)
				foreach (ISymbol m in i.GetMembers())
					Add(m);

		string type_final = Final(inType);
		foreach (var group in entries.GroupBy(e => e.Final))
		{
			bool clash = group.Select(e => e.Old).Distinct().Count() > 1;
			foreach (var e in group)
			{
				if (!Renamed(e.Symbol, out string? key))
					continue;
				if (clash)
					Block(key, $"member clash in {inType.Name}: {string.Join(", ", group.Select(x => x.Old).Distinct())} -> {group.Key}");
				else if (e.Final == type_final)
					Block(key, $"same name as enclosing type {type_final}");
				else if (inSimpleTypeRefs.TryGetValue(e.Final, out var where) && where.Any(w => SeesMembersOf(w, inType)))
				{
					// A member named like a type hides the type inside its type, unless the member is of that type (Color Color)
					ITypeSymbol? member_type = e.Symbol switch { IFieldSymbol f => f.Type, IPropertySymbol p => p.Type, _ => null };
					if (member_type == null || Final(member_type) != e.Final)
						Block(key, $"'{e.Final}' is also used as a type name");
				}
			}
		}
	}

	static void CheckTypes(List<INamedTypeSymbol> inTypes, HashSet<string> inGlobalTypeNames)
	{
		foreach (var group in inTypes.Distinct<INamedTypeSymbol>(SymbolEqualityComparer.Default).GroupBy(t => (Container: t.ContainingSymbol.ToDisplayString(), Name: Final(t), t.Arity)))
		{
			bool clash = group.Select(t => t.Name).Distinct().Count() > 1;
			foreach (INamedTypeSymbol t in group)
			{
				if (!Renamed(t, out string? key))
					continue;
				if (clash)
					Block(key, $"type clash: {string.Join(", ", group.Select(x => x.Name).Distinct())}");
				else if (inGlobalTypeNames.Contains(Final(t)))
					Block(key, $"'{Final(t)}' is a type in a globally imported namespace");
			}
		}
	}

	sealed record LocalScope(List<ISymbol> Decls, List<ISymbol> Refs, string Where);

	static void GatherLocals(SemanticModel inModel, SyntaxTree inTree, List<LocalScope> ioScopes)
	{
		SyntaxNode root = inTree.GetRoot();
		var members = new List<SyntaxNode>();
		foreach (SyntaxNode node in root.DescendantNodes(n => n is not MemberDeclarationSyntax || n is BaseNamespaceDeclarationSyntax or TypeDeclarationSyntax))
			if (node is MemberDeclarationSyntax and not BaseNamespaceDeclarationSyntax and not BaseTypeDeclarationSyntax and not GlobalStatementSyntax)
				members.Add(node);
		var globals = root.ChildNodes().OfType<GlobalStatementSyntax>().Cast<SyntaxNode>().ToList();

		void Gather(IEnumerable<SyntaxNode> inNodes, string inWhere)
		{
			var decls = new List<ISymbol>();
			var refs = new List<ISymbol>();
			var seen_refs = new HashSet<ISymbol>(SymbolEqualityComparer.Default);
			foreach (SyntaxNode scope in inNodes)
			{
				foreach (SyntaxNode node in scope.DescendantNodesAndSelf())
				{
					if (node is ParameterSyntax or VariableDeclaratorSyntax or SingleVariableDesignationSyntax or ForEachStatementSyntax or CatchDeclarationSyntax or LocalFunctionStatementSyntax)
					{
						if (inModel.GetDeclaredSymbol(node) is ISymbol s && s is ILocalSymbol or IParameterSymbol or IMethodSymbol { MethodKind: MethodKind.LocalFunction })
							decls.Add(s);
					}
					else if (node is IdentifierNameSyntax id && !(id.Parent is MemberAccessExpressionSyntax ma && ma.Name == id) && !(id.Parent is QualifiedNameSyntax qn && qn.Right == id))
					{
						ISymbol? s = inModel.GetSymbolInfo(id).Symbol;
						if (s is IFieldSymbol or IPropertySymbol or IEventSymbol or INamedTypeSymbol or INamespaceSymbol or IMethodSymbol { MethodKind: not MethodKind.LocalFunction } && seen_refs.Add(s))
							refs.Add(s);
					}
				}
			}
			if (decls.Count > 0)
				ioScopes.Add(new LocalScope(decls, refs, inWhere));
		}

		foreach (SyntaxNode member in members)
			Gather([member], $"{Path.GetFileName(inTree.FilePath)}:{member.GetLocation().GetLineSpan().StartLinePosition.Line + 1}");
		if (globals.Count > 0)
			Gather(globals, $"{Path.GetFileName(inTree.FilePath)} top level");
	}

	static void CheckLocals(LocalScope inScope)
	{
		var refs = inScope.Refs.Select(Final).ToHashSet();
		foreach (var group in inScope.Decls.Select(s => (Symbol: s, Old: s.Name, Final: Final(s))).GroupBy(d => d.Final))
		{
			bool clash = group.Select(d => d.Old).Distinct().Count() > 1;
			foreach (var d in group)
			{
				if (!Renamed(d.Symbol, out string? key))
					continue;
				if (clash)
					Block(key, $"local clash in {inScope.Where}: {string.Join(", ", group.Select(x => x.Old).Distinct())} -> {group.Key}");
				else if (refs.Contains(d.Final))
					Block(key, $"'{d.Final}' would hide a member or type used in {inScope.Where}");
			}
		}
	}

	static void Occurrences(SemanticModel inModel, SyntaxTree inTree)
	{
		SyntaxNode root = inTree.GetRoot();
		string path = inTree.FilePath;
		if (!sActiveLines.TryGetValue(path, out HashSet<int>? lines))
			sActiveLines[path] = lines = [];

		foreach (SyntaxToken token in root.DescendantTokens(descendIntoTrivia: true))
		{
			if (!token.IsKind(SyntaxKind.IdentifierToken))
				continue;
			lines.Add(token.GetLocation().GetLineSpan().StartLinePosition.Line);
			string text = token.ValueText;
			bool alias = sKinds.Contains("aliases") && sAliases.ContainsKey(text);
			bool getter = sKinds.Contains("getters") && (Prefixed(text, "Get") || Prefixed(text, "Is") || Prefixed(text, "Has")) || sKinds.Contains("setters") && Prefixed(text, "Set");
			if (!alias && !getter && !sCandidate.IsMatch(text))
				continue;

			SyntaxNode? parent = token.Parent;
			ISymbol? symbol = null;
			if (parent != null && DeclaresToken(parent, token))
				symbol = inModel.GetDeclaredSymbol(parent);
			else if (parent is SimpleNameSyntax name)
			{
				if (alias && inModel.GetAliasInfo(name) is IAliasSymbol a && a.Name == text)
				{
					AddEdit(path, token.Span.Start, token.Span.Length, null, sAliases[text]);
					continue;
				}
				SymbolInfo info = inModel.GetSymbolInfo(name);
				symbol = info.Symbol ?? info.CandidateSymbols.FirstOrDefault();
				if (symbol == null && name.Parent is CrefSyntax or QualifiedCrefSyntax or NameMemberCrefSyntax)
					symbol = inModel.GetSymbolInfo(name.Parent).Symbol;
			}
			if (symbol == null)
				continue;
			symbol = Normalize(symbol);
			string? key = Key(symbol);
			if (key == null || !sRenames.TryGetValue(key, out var r))
				continue;
			if (text != r.Old)
				continue;
			if (r.Kind == "getters")
			{
				GetterEdits(path, token, key, r.New);
				continue;
			}
			if (r.Kind == "setters")
			{
				SetterEdits(path, token, symbol, key, r.New);
				continue;
			}
			AddEdit(path, token.Span.Start, token.Span.Length, key, r.New);

			// A serialized field keeps its name in the stream
			if (symbol is IFieldSymbol && parent is VariableDeclaratorSyntax { Parent: VariableDeclarationSyntax { Parent: FieldDeclarationSyntax field } decl })
			{
				foreach (AttributeSyntax attr in field.AttributeLists.SelectMany(l => l.Attributes))
				{
					string an = attr.Name.ToString();
					if (an is not ("Serialize" or "SerializeAttribute"))
						continue;
					if (attr.ArgumentList?.Arguments.Count != 1)
						continue;
					if (decl.Variables.Count > 1)
					{
						Block(key, "serialized field in a declaration of several variables");
						continue;
					}
					AddEdit(path, attr.ArgumentList.Arguments[0].Span.End, 0, key, $", \"{r.Old}\"");
				}
			}
		}
	}

	static void GetterEdits(string inPath, SyntaxToken inToken, string inKey, string inNew)
	{
		SyntaxNode? parent = inToken.Parent;
		if (parent is MethodDeclarationSyntax decl && decl.Identifier == inToken)
		{
			if (decl.AttributeLists.Count == 0)
			{
				// T GetX() => e;  ->  T X => e;
				AddEdit(inPath, decl.Identifier.Span.Start, decl.ParameterList.Span.End - decl.Identifier.Span.Start, inKey, inNew);
				return;
			}
			// Attributes of the method go on the get accessor
			string modifiers = decl.Modifiers.ToString();
			string attrs = string.Join(" ", decl.AttributeLists.Select(a => a.ToString()));
			string text = $"{modifiers} {decl.ReturnType} {inNew} {{ {attrs} get {decl.ExpressionBody!}; }}";
			int start = decl.AttributeLists[0].Span.Start;
			AddEdit(inPath, start, decl.SemicolonToken.Span.End - start, inKey, text);
			return;
		}
		if (parent is SimpleNameSyntax name)
		{
			if (InvocationOf(name) is InvocationExpressionSyntax inv)
			{
				if (inv.ArgumentList.Arguments.Count != 0)
				{
					Block(inKey, "called with arguments");
					return;
				}
				AddEdit(inPath, inToken.Span.Start, inToken.Span.Length, inKey, inNew);
				AddEdit(inPath, inv.ArgumentList.Span.Start, inv.ArgumentList.Span.Length, inKey, "");
				return;
			}
			bool in_nameof = name.Ancestors().OfType<InvocationExpressionSyntax>().Any(i => i.Expression is IdentifierNameSyntax { Identifier.ValueText: "nameof" });
			if (in_nameof)
			{
				AddEdit(inPath, inToken.Span.Start, inToken.Span.Length, inKey, inNew);
				return;
			}
			if (name.Parent is NameMemberCrefSyntax cref)
			{
				AddEdit(inPath, inToken.Span.Start, inToken.Span.Length, inKey, inNew);
				if (cref.Parameters != null)
					AddEdit(inPath, cref.Parameters.Span.Start, cref.Parameters.Span.Length, inKey, "");
				return;
			}
			if (name.Parent is QualifiedCrefSyntax || name.Ancestors().Any(a => a is CrefSyntax))
			{
				AddEdit(inPath, inToken.Span.Start, inToken.Span.Length, inKey, inNew);
				return;
			}
		}
		Block(inKey, $"used other than as a call at {Path.GetFileName(inPath)}:{inToken.GetLocation().GetLineSpan().StartLinePosition.Line + 1}");
	}

	// Whole lines from the first line of inNode (attributes included) to its last line
	static (int Start, int Length) LineSpan(SyntaxNode inNode)
	{
		var text = inNode.SyntaxTree.GetText();
		int start = text.Lines.GetLineFromPosition(inNode.SpanStart).Start;
		var last = text.Lines.GetLineFromPosition(inNode.Span.End);
		int end = last.EndIncludingLineBreak;
		// Between two blank lines, take one of them too
		int first = text.Lines.GetLineFromPosition(inNode.SpanStart).LineNumber;
		if (first > 0 && last.LineNumber + 1 < text.Lines.Count
			&& string.IsNullOrWhiteSpace(text.Lines[first - 1].ToString()) && string.IsNullOrWhiteSpace(text.Lines[last.LineNumber + 1].ToString()))
			end = text.Lines[last.LineNumber + 1].EndIncludingLineBreak;
		return (start, end - start);
	}

	static void SetterEdits(string inPath, SyntaxToken inToken, ISymbol inSymbol, string inKey, string inNew)
	{
		string id = ((IMethodSymbol)inSymbol).GetDocumentationCommentId()!;
		SyntaxNode? parent = inToken.Parent;
		if (parent is MethodDeclarationSyntax decl && decl.Identifier == inToken)
		{
			var (pdecl, setter) = sSetterSyntax[id];
			SetterPlan plan = sSetters[id];
			bool readonly_prop = pdecl.Modifiers.Any(m => m.IsKind(SyntaxKind.ReadOnlyKeyword));
			string modifiers = string.Join(" ", pdecl.Modifiers.Where(m => !m.IsKind(SyntaxKind.ReadOnlyKeyword)).Select(m => m.Text));
			string get_attrs = pdecl.AttributeLists.Count > 0 ? string.Join(" ", pdecl.AttributeLists.Select(a => a.ToString())) + " " : "";
			if (pdecl.AccessorList is { } al && al.Accessors[0].AttributeLists.Count > 0)
				get_attrs += string.Join(" ", al.Accessors[0].AttributeLists.Select(a => a.ToString())) + " ";
			string set_attrs = setter.AttributeLists.Count > 0 ? string.Join(" ", setter.AttributeLists.Select(a => a.ToString())) + " " : "";
			string merged = $"{modifiers} {pdecl.Type} {pdecl.Identifier.ValueText} {{ {get_attrs}{(readonly_prop ? "readonly " : "")}get => {plan.Field}; {set_attrs}set => {plan.Field} = value; }}";
			SyntaxNode keep = plan.AtSetter ? setter : pdecl;
			SyntaxNode drop = plan.AtSetter ? pdecl : setter;
			int start = keep is MemberDeclarationSyntax mk && mk.AttributeLists.Count > 0 ? mk.AttributeLists[0].SpanStart : ((MemberDeclarationSyntax)keep).Modifiers.First().SpanStart;
			AddEdit(inPath, start, keep.Span.End - start, inKey, merged);
			var (ds, dl) = LineSpan(drop);
			AddEdit(inPath, ds, dl, inKey, "");
			return;
		}
		if (parent is SimpleNameSyntax name && InvocationOf(name) is InvocationExpressionSyntax inv && inv.ArgumentList.Arguments.Count == 1
			&& (inv.Parent is ExpressionStatementSyntax || inv.Parent is LambdaExpressionSyntax lam && lam.Body == inv))
		{
			string arg = inv.ArgumentList.Arguments[0].Expression.ToString();
			string receiver = inv.Expression switch
			{
				MemberAccessExpressionSyntax ma => ma.Expression + ma.OperatorToken.Text,
				MemberBindingExpressionSyntax mb => mb.OperatorToken.Text,
				_ => "",
			};
			AddEdit(inPath, inv.SpanStart, inv.Span.Length, inKey, $"{receiver}{inNew} = {arg}");
			return;
		}
		Block(inKey, $"setter used other than as a statement call at {Path.GetFileName(inPath)}:{inToken.GetLocation().GetLineSpan().StartLinePosition.Line + 1}");
	}

	static bool DeclaresToken(SyntaxNode inNode, SyntaxToken inToken) => inNode switch
	{
		VariableDeclaratorSyntax v => v.Identifier == inToken,
		ParameterSyntax p => p.Identifier == inToken,
		PropertyDeclarationSyntax p => p.Identifier == inToken,
		MethodDeclarationSyntax m => m.Identifier == inToken,
		BaseTypeDeclarationSyntax t => t.Identifier == inToken,
		SingleVariableDesignationSyntax d => d.Identifier == inToken,
		ForEachStatementSyntax f => f.Identifier == inToken,
		CatchDeclarationSyntax c => c.Identifier == inToken,
		LocalFunctionStatementSyntax l => l.Identifier == inToken,
		EventDeclarationSyntax e => e.Identifier == inToken,
		_ => false,
	};

	static void AddEdit(string inPath, int inStart, int inLength, string? inKey, string inText)
	{
		var at = (inPath, inStart, inLength);
		if (sEdits.TryGetValue(at, out var existing))
		{
			if (existing.Text != inText)
				sConflicts.Add($"{inPath}@{inStart}: '{existing.Text}' vs '{inText}'");
			return;
		}
		sEdits[at] = (inKey, inText);
	}

	// ---------------------------------------------------------------------------------------------------------------------------
	// Results

	static void PropagateBlocks()
	{
		var groups = sRenames.Keys.Concat(sParent.Keys).Distinct().GroupBy(Find).ToList();
		foreach (var g in groups)
		{
			string? reason = g.Select(k => sBlocked.TryGetValue(k, out string? why) ? why : null).FirstOrDefault(x => x != null);
			if (reason != null)
				foreach (string k in g)
					Block(k, "family: " + reason);
			// Members of one family must get one new name
			var news = g.Where(sRenames.ContainsKey).Select(k => sRenames[k].New).Distinct().ToList();
			if (news.Count > 1)
				foreach (string k in g)
					Block(k, "family members would get different names: " + string.Join(", ", news));
			// A renamed member whose family has a member that keeps its name (not renamed by these kinds)
			if (g.Any(k => sRenames.ContainsKey(k)) && g.Any(k => !sRenames.ContainsKey(k) && k.StartsWith("M|")))
				foreach (string k in g)
					Block(k, "family has a member that is not renamed");
		}
	}

	static void WriteReport(string inPath)
	{
		var sb = new StringBuilder();
		foreach (var kind in sRenames.GroupBy(r => r.Value.Kind).OrderBy(g => g.Key))
			sb.AppendLine($"{kind.Key}: {kind.Count()} planned, {kind.Count(r => sBlocked.ContainsKey(r.Key))} blocked");
		sb.AppendLine();
		sb.AppendLine("Blocked:");
		foreach (var b in sBlocked.Where(b => sRenames.ContainsKey(b.Key)).OrderBy(b => b.Value).ThenBy(b => b.Key))
			sb.AppendLine($"  {sRenames[b.Key].Old} -> {sRenames[b.Key].New}  [{b.Key}]  {b.Value}");
		sb.AppendLine();
		sb.AppendLine("Conflicting edits:");
		foreach (string c in sConflicts)
			sb.AppendLine("  " + c);

		// Lines no configuration compiles that still contain candidate names
		sb.AppendLine();
		sb.AppendLine("Lines active in no configuration with candidate names (left unchanged):");
		int shown = 0;
		foreach (var (path, active) in sActiveLines.OrderBy(x => x.Key))
		{
			string[] lines = File.ReadAllLines(path);
			bool in_comment = false;
			for (int i = 0; i < lines.Length; ++i)
			{
				string l = lines[i].Trim();
				if (l.StartsWith("/*")) in_comment = true;
				if (in_comment) { if (l.Contains("*/")) in_comment = false; continue; }
				if (active.Contains(i) || l.StartsWith("//") || l.StartsWith('#') || l.Length == 0)
					continue;
				if (Regex.IsMatch(l, @"\b((m|s|c)[A-Z]\w*|(in|io|out)[A-Z]\w*|[a-z0-9]+_[a-z0-9]\w*)\b") && shown++ < 200)
					sb.AppendLine($"  {Path.GetRelativePath(sRepo, path)}:{i + 1}: {l}");
			}
		}
		File.WriteAllText(inPath, sb.ToString());
	}

	static void Apply()
	{
		foreach (var file in sEdits.Where(e => e.Value.Key == null || !sBlocked.ContainsKey(e.Value.Key)).GroupBy(e => e.Key.Path))
		{
			byte[] bytes = File.ReadAllBytes(file.Key);
			bool bom = bytes.Length >= 3 && bytes[0] == 0xef && bytes[1] == 0xbb && bytes[2] == 0xbf;
			var sb = new StringBuilder(new UTF8Encoding(false).GetString(bytes, bom ? 3 : 0, bytes.Length - (bom ? 3 : 0)));
			foreach (var e in file.OrderByDescending(e => e.Key.Start).ThenByDescending(e => e.Key.Length))
				sb.Remove(e.Key.Start, e.Key.Length).Insert(e.Key.Start, e.Value.Text);
			File.WriteAllText(file.Key, sb.ToString(), new UTF8Encoding(bom));
		}
	}
}
