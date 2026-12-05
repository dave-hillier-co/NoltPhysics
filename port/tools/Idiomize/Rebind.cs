using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.CSharp;
using Microsoft.CodeAnalysis.CSharp.Syntax;
using Microsoft.CodeAnalysis.MSBuild;
using Microsoft.CodeAnalysis.Text;

// Rebind: newly translated code keeps the source's names (conventions), but the library it calls was renamed to .NET conventions
// (port/idioms.md). This resolves each reference from the given projects to a symbol outside them that no longer binds, by applying
// the rename rules forward to the old name and keeping the one candidate that exists:
//   mX -> X or _x          sX -> X or s_x          cX -> X          EX -> X (types)
//   a.GetX() -> a.X        a.IsX() -> a.IsX        a.SetX(v); -> a.X = v;   (getters and setters that became properties)
// The edits are applied in memory and the compilation is repeated until nothing changes, because a fixed receiver can expose the
// next unbound member in a chain. Code that still does not bind is listed for the gate.
static class Rebind
{
	sealed record Edit(int Start, int Length, string Text);

	static readonly string[] sCodes = ["CS0103", "CS0117", "CS1061", "CS0246", "CS0234", "CS0426", "CS1955", "CS0122"];

	public static async Task<int> RunAsync(string[] inArgs)
	{
		string repo = Path.GetFullPath(inArgs[1]).TrimEnd('/');
		bool dry_run = inArgs.Contains("--dry-run");
		int p = Array.IndexOf(inArgs, "--projects");
		if (p < 0)
		{
			Console.Error.WriteLine("usage: Idiomize rebind <repo> --projects <a.csproj,b.csproj> [--property Name=Value]... [--dry-run]");
			return 2;
		}
		string[] projects = inArgs[p + 1].Split(',').Select(x => Path.GetFullPath(Path.Combine(repo, x))).ToArray();

		// Global build properties: the workspace loads each referenced project once, ignoring a reference's
		// AdditionalProperties, so a switch the reference sets (JoltDebugRenderer=true) must be given here
		var properties = new Dictionary<string, string>();
		for (int i = 0; i < inArgs.Length - 1; ++i)
			if (inArgs[i] == "--property")
			{
				string[] kv = inArgs[i + 1].Split('=', 2);
				properties[kv[0]] = kv[1];
			}

		using MSBuildWorkspace ws = MSBuildWorkspace.Create(properties);
		foreach (string project in projects)
			if (!ws.CurrentSolution.Projects.Any(x => x.FilePath == project))	// already loaded as a reference of an earlier one
				await ws.OpenProjectAsync(project);
		Solution solution = ws.CurrentSolution;
		var targets = solution.Projects.Where(x => projects.Contains(x.FilePath)).Select(x => x.Id).ToList();
		var changed = new HashSet<DocumentId>();

		int total = 0;
		for (int round = 1; round <= 30; ++round)
		{
			int edits_this_round = 0;
			foreach (ProjectId id in targets)
			{
				Project project = solution.GetProject(id)!;
				Compilation comp = (await project.GetCompilationAsync())!;
				var by_tree = comp.GetDiagnostics()
					.Where(d => d.Severity == DiagnosticSeverity.Error && sCodes.Contains(d.Id) && d.Location.IsInSource)
					.GroupBy(d => d.Location.SourceTree!);
				foreach (var group in by_tree)
				{
					Document? doc = project.GetDocument(group.Key);
					if (doc == null)
						continue;
					SemanticModel model = comp.GetSemanticModel(group.Key);
					SyntaxNode root = await group.Key.GetRootAsync();
					var edits = new List<Edit>();
					foreach (Diagnostic d in group)
						if (Fix(d, model, root, projects) is Edit e && !edits.Any(x => Overlaps(x, e)))
							edits.Add(e);
					if (edits.Count == 0)
						continue;
					SourceText text = await doc.GetTextAsync();
					text = text.WithChanges(edits.Select(e => new TextChange(new TextSpan(e.Start, e.Length), e.Text)));
					solution = solution.WithDocumentText(doc.Id, text);
					changed.Add(doc.Id);
					edits_this_round += edits.Count;
				}
			}
			total += edits_this_round;
			Console.WriteLine($"round {round}: {edits_this_round} edits");
			if (edits_this_round == 0)
				break;
		}

		// What still does not bind
		var remaining = new Dictionary<string, int>();
		foreach (ProjectId id in targets)
		{
			Compilation comp = (await solution.GetProject(id)!.GetCompilationAsync())!;
			foreach (Diagnostic d in comp.GetDiagnostics().Where(d => d.Severity == DiagnosticSeverity.Error))
			{
				string key = $"{d.Id}: {d.GetMessage()}";
				remaining[key] = remaining.GetValueOrDefault(key) + 1;
			}
		}
		Console.WriteLine($"{total} edits in {changed.Count} files; {remaining.Values.Sum()} errors remain");
		foreach (var kv in remaining.OrderByDescending(x => x.Value).Take(40))
			Console.WriteLine($"  {kv.Value,4}  {kv.Key}");

		if (!dry_run)
			foreach (DocumentId id in changed)
			{
				Document doc = solution.GetDocument(id)!;
				File.WriteAllText(doc.FilePath!, (await doc.GetTextAsync()).ToString());
			}
		return 0;
	}

	static bool Overlaps(Edit inA, Edit inB) => inA.Start < inB.Start + inB.Length && inB.Start < inA.Start + inA.Length;

	static bool Prefixed(string inName, string inPrefix) => inName.Length > inPrefix.Length && inName.StartsWith(inPrefix, StringComparison.Ordinal) && char.IsUpper(inName[inPrefix.Length]);

	// Names the old name may have become, most likely first
	static IEnumerable<string> Candidates(string inName)
	{
		foreach (string prefix in new[] { "m", "s", "c" })
			if (Prefixed(inName, prefix))
			{
				string rest = inName[1..];
				yield return rest;
				yield return (prefix == "s" ? "s_" : "_") + Renamer.Camel(rest);
			}
		if (Prefixed(inName, "E"))
			yield return inName[1..];
	}

	static Edit? Fix(Diagnostic inDiagnostic, SemanticModel inModel, SyntaxNode inRoot, string[] inProjects)
	{
		SyntaxNode node = inRoot.FindNode(inDiagnostic.Location.SourceSpan, getInnermostNodeForTie: true);
		SimpleNameSyntax? name = node as SimpleNameSyntax ?? node.DescendantNodesAndSelf().OfType<SimpleNameSyntax>().FirstOrDefault();
		if (name == null)
			return null;
		string old = name.Identifier.ValueText;
		int position = name.SpanStart;

		// The receiver of a member access or qualified name, if any
		ExpressionSyntax? receiver = name.Parent switch
		{
			MemberAccessExpressionSyntax ma when ma.Name == name => ma.Expression,
			MemberBindingExpressionSyntax => null,
			_ => null,
		};
		NameSyntax? qualifier = name.Parent is QualifiedNameSyntax qn && qn.Right == name ? qn.Left : null;

		ITypeSymbol? container = null;
		bool is_static = false;
		if (receiver != null || qualifier != null)
		{
			SyntaxNode r = (SyntaxNode?)receiver ?? qualifier!;
			ISymbol? sym = inModel.GetSymbolInfo(r).Symbol;
			if (sym is INamedTypeSymbol t)
			{
				container = t;
				is_static = true;
			}
			else
				container = inModel.GetTypeInfo(r).Type;
			if (container == null || container.TypeKind == TypeKind.Error)
				return null;
		}

		// Non-invocable member used like a method: a getter that became a property, a.IsX() -> a.IsX
		if (inDiagnostic.Id == "CS1955")
		{
			if (Outermost(name).Parent is InvocationExpressionSyntax inv && inv.ArgumentList.Arguments.Count == 0)
				return new Edit(inv.ArgumentList.SpanStart, inv.ArgumentList.Span.Length, "");
			return null;
		}

		bool Exists(string inCandidate, out ISymbol? outSymbol)
		{
			outSymbol = null;
			IEnumerable<ISymbol> found = container != null
				? AllMembers(container, inCandidate)
				: inModel.LookupSymbols(position, name: inCandidate).Concat(inModel.LookupNamespacesAndTypes(position, name: inCandidate));
			outSymbol = found.FirstOrDefault(s => inModel.IsAccessible(position, s) && !Declared(s, inProjects) && (!is_static || s.IsStatic || s is ITypeSymbol));
			return outSymbol != null;
		}

		// Getter or setter that became a property
		if (Outermost(name).Parent is InvocationExpressionSyntax call && call.Expression == Outermost(name))
		{
			int args = call.ArgumentList.Arguments.Count;
			if (Prefixed(old, "Get") && args == 0 && Exists(old[3..], out ISymbol? g) && g is IPropertySymbol)
				return Replace(call, Outermost(name), old[3..], "");
			if (Prefixed(old, "Set") && args == 1 && call.Parent is ExpressionStatementSyntax && Exists(old[3..], out ISymbol? s) && s is IPropertySymbol { SetMethod: not null })
				return Replace(call, Outermost(name), old[3..], " = " + call.ArgumentList.Arguments[0].ToString());
		}

		foreach (string candidate in Candidates(old))
			if (Exists(candidate, out _))
				return new Edit(name.Identifier.SpanStart, name.Identifier.Span.Length, candidate);
		return null;
	}

	// The expression that is invoked when this name is called: the member access it ends, or the name itself
	static ExpressionSyntax Outermost(SimpleNameSyntax inName) =>
		inName.Parent is MemberAccessExpressionSyntax ma && ma.Name == inName ? ma : inName;

	// Replace an invocation of the old member with the property, keeping the receiver
	static Edit Replace(InvocationExpressionSyntax inCall, ExpressionSyntax inCallee, string inProperty, string inTail)
	{
		string head = inCallee is MemberAccessExpressionSyntax ma ? ma.Expression.ToString() + ma.OperatorToken.Text + inProperty : inProperty;
		return new Edit(inCall.SpanStart, inCall.Span.Length, head + inTail);
	}

	static IEnumerable<ISymbol> AllMembers(ITypeSymbol inType, string inName)
	{
		for (ITypeSymbol? t = inType; t != null; t = t.BaseType)
		{
			foreach (ISymbol s in t.GetMembers(inName))
				yield return s;
			if (t is INamedTypeSymbol nt)
				foreach (ISymbol s in nt.GetTypeMembers(inName))
					yield return s;
		}
		foreach (INamedTypeSymbol i in inType.AllInterfaces)
			foreach (ISymbol s in i.GetMembers(inName))
				yield return s;
	}

	// Symbols declared in the projects being rebound keep their source names until those projects are renamed as a whole
	static bool Declared(ISymbol inSymbol, string[] inProjects) =>
		inSymbol.Locations.Any(l => l.IsInSource && inProjects.Any(p => l.SourceTree!.FilePath.StartsWith(Path.GetDirectoryName(p)! + "/", StringComparison.Ordinal)));
}
