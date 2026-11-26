// SPDX-License-Identifier: MIT
using System.Diagnostics;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.CSharp;
using Microsoft.CodeAnalysis.CSharp.Syntax;

return Adapter.Run(args);

internal static class Adapter
{
    internal static readonly JsonSerializerOptions Json = new() { WriteIndented = true };
    internal const string Rule = "DN001-clear-reference-array-returns-v1";

    public static int Run(string[] args)
    {
        try
        {
            if (args.Length == 1 && args[0] == "self-test") return SelfTest.Run();
            if (args.Length == 0 || !new[] { "audit", "check", "apply" }.Contains(args[0]))
                throw new ArgumentException("Usage: DotNetAdapt audit|check|apply --root PATH --profile Ported|Managed --manifest FILE [--output DIRECTORY] [--asserts true|false] [--double true|false]. audit explicitly accepts the current snapshot; check/apply reject drift. Or: self-test");
            var options = new Dictionary<string, string>(StringComparer.Ordinal);
            for (int i = 1; i < args.Length; i += 2)
            {
                if (i + 1 == args.Length || !args[i].StartsWith("--")) throw new ArgumentException("Expected --option value");
                if (!new[] { "--root", "--profile", "--manifest", "--output", "--asserts", "--double" }.Contains(args[i])) throw new ArgumentException($"Unknown option {args[i]}");
                options.Add(args[i], args[i + 1]);
            }
            string Required(string key) => options.TryGetValue(key, out var value) ? value : throw new ArgumentException($"Missing {key}");
            string root = Path.GetFullPath(Required("--root"));
            string profile = Required("--profile");
            if (profile is not ("Ported" or "Managed")) throw new ArgumentException("Invalid profile");
            string manifestPath = Path.GetFullPath(Required("--manifest"));
            string asserts = options.GetValueOrDefault("--asserts", "true");
            string precision = options.GetValueOrDefault("--double", "false");
            if (!bool.TryParse(asserts, out _) || !bool.TryParse(precision, out _)) throw new ArgumentException("Expected boolean configuration");
            string project = Path.Combine(root, "src/Nolt/Nolt.csproj");
            string[] properties = [$"-p:NoltJobBackend={profile}", "-p:Configuration=Release", $"-p:JoltAsserts={asserts}", $"-p:JoltDoublePrecision={precision}"];
            // MSBuild resolves the project's real references, imported properties and compile inventory.
            Execute(root, "dotnet", ["restore", project, .. properties]);
            string evaluation = Execute(root, "dotnet", ["msbuild", project, "-t:ResolveReferences", "-getItem:Compile,ReferencePath", "-getProperty:DefineConstants,LangVersion,TargetFramework,AllowUnsafeBlocks,CheckForOverflowUnderflow,Nullable", .. properties]);
            using var document = JsonDocument.Parse(evaluation[evaluation.IndexOf('{')..]);
            var props = document.RootElement.GetProperty("Properties");
            var items = document.RootElement.GetProperty("Items");
            string Property(string key) => props.GetProperty(key).GetString()!;
            string Relative(string path)
            {
                string relative = Path.GetRelativePath(root, path).Replace('\\', '/');
                if (relative.StartsWith("../") || Path.IsPathRooted(relative)) throw new InvalidOperationException($"Input outside snapshot: {path}");
                return relative;
            }
            var sources = items.GetProperty("Compile").EnumerateArray()
                .Select(e => e.GetProperty("FullPath").GetString()!).Order(StringComparer.Ordinal)
                .ToDictionary(Relative, File.ReadAllText, StringComparer.Ordinal);
            var references = items.GetProperty("ReferencePath").EnumerateArray()
                .Select(e => e.GetProperty("FullPath").GetString()!).Order(StringComparer.Ordinal).ToArray();
            if (!LanguageVersionFacts.TryParse(Property("LangVersion"), out var language)) throw new InvalidOperationException("Unsupported language version");
            var parse = new CSharpParseOptions(language, preprocessorSymbols: Property("DefineConstants").Split(';', StringSplitOptions.RemoveEmptyEntries));
            var trees = sources.Select(kv => CSharpSyntaxTree.ParseText(kv.Value, parse, kv.Key, Encoding.UTF8)).ToArray();
            var compilation = CSharpCompilation.Create("Nolt", trees, references.Select(p => MetadataReference.CreateFromFile(p)),
                new CSharpCompilationOptions(OutputKind.DynamicallyLinkedLibrary, allowUnsafe: bool.Parse(Property("AllowUnsafeBlocks")), checkOverflow: bool.Parse(Property("CheckForOverflowUnderflow")), nullableContextOptions: Enum.Parse<NullableContextOptions>(Property("Nullable"), true), optimizationLevel: OptimizationLevel.Release));
            RequireValid(compilation);
            ValidateProfile(compilation, profile);
            var configuration = new SortedDictionary<string, string>(StringComparer.Ordinal);
            foreach (string path in new[] { "global.json", "Directory.Build.props", "Directory.Build.targets", "Port.Symbols.props", "src/Nolt/Nolt.csproj", "port/port.json", "port/types.json", "port/contracts.json", "port/dispositions.json", "port/conventions.md", "port/aliases.json", "port/symbols.json", "port/macros.json", "port/kinds.json", "port/dotnet-adaptations.json" })
                if (File.Exists(Path.Combine(root, path))) configuration[path] = Hash(File.ReadAllBytes(Path.Combine(root, path)));
            var ruleInputs = Directory.GetFiles(Path.Combine(root, "port/tools/DotNetAdapt"), "*", SearchOption.TopDirectoryOnly)
                .Where(p => p.EndsWith(".cs") || p.EndsWith(".csproj")).Order(StringComparer.Ordinal).ToDictionary(Relative, p => Hash(File.ReadAllBytes(p)));
            var inputs = sources.ToDictionary(kv => kv.Key, kv => Hash(Encoding.UTF8.GetBytes(kv.Value)));
            var output = new SortedDictionary<string, string>(sources, StringComparer.Ordinal);
            int changed = 0, matches = 0;
            foreach (var tree in trees)
            {
                var rule = new ClearReferencesRule(compilation.GetSemanticModel(tree));
                var rewritten = rule.Visit(tree.GetRoot())!;
                matches += rule.Matches;
                changed += rule.Changes;
                output[tree.FilePath] = rewritten.ToFullString();
            }
            var transformed = compilation.RemoveAllSyntaxTrees().AddSyntaxTrees(output.Select(kv => CSharpSyntaxTree.ParseText(kv.Value, parse, kv.Key, Encoding.UTF8)));
            RequireValid(transformed);
            ValidateProfile(transformed, profile);
            // A second semantic pass must be a no-op, including aliases and named arguments.
            foreach (var tree in transformed.SyntaxTrees)
            {
                var rule = new ClearReferencesRule(transformed.GetSemanticModel(tree));
                rule.Visit(tree.GetRoot());
                if (rule.Changes != 0) throw new InvalidOperationException("Rule is not idempotent");
            }
            var manifest = new
            {
                Schema = 1, Rules = new[] { Rule, "DN002-managed-lifetime-contract-v1" }, Profile = profile,
                PortRevision = Execute(root, "git", ["rev-parse", "HEAD"]).Trim(),
                // Hash of local input patch identifies reviewed local changes without embedding paths or timestamps.
                InputPatchHash = Hash(Encoding.UTF8.GetBytes(Execute(root, "git", ["diff", "--binary", "--", "src/Nolt", "Directory.Build.props", "Directory.Build.targets", "Port.Symbols.props"]))),
                Sdk = Execute(root, "dotnet", ["--version"]).Trim(), Roslyn = typeof(CSharpCompilation).Assembly.GetName().Version!.ToString(),
                TargetFramework = Property("TargetFramework"), LanguageVersion = Property("LangVersion"), Symbols = parse.PreprocessorSymbolNames.Order(StringComparer.Ordinal).ToArray(),
                Configuration = configuration, AdapterSources = ruleInputs,
                References = references.Select(p => new { Name = Path.GetFileName(p), Sha256 = Hash(File.ReadAllBytes(p)) }).ToArray(),
                Inputs = inputs, Outputs = output.ToDictionary(kv => kv.Key, kv => Hash(Encoding.UTF8.GetBytes(kv.Value))),
                Matches = matches, Changes = changed,
                Validation = new[] { "Roslyn input/output compilations: no errors", "Semantic second pass: no changes", "Managed lifetime contract when selected", "dotnet test tests/Nolt.Tests -c Release -p:NoltJobBackend=" + profile }
            };
            string serialized = JsonSerializer.Serialize(manifest, Json) + "\n";
            if (args[0] == "audit")
            {
                Directory.CreateDirectory(Path.GetDirectoryName(manifestPath)!);
                File.WriteAllText(manifestPath, serialized, new UTF8Encoding(false));
            }
            else
            {
                if (!File.Exists(manifestPath) || File.ReadAllText(manifestPath) != serialized)
                    throw new InvalidOperationException("Snapshot/configuration/rule drift: review changes and run audit to accept a new manifest.");
                if (args[0] == "apply")
                {
                    string destination = Path.GetFullPath(Required("--output"));
                    if (destination == root || destination.StartsWith(root + Path.DirectorySeparatorChar, StringComparison.Ordinal)) throw new InvalidOperationException("Output must be outside the input tree");
                    if (Directory.Exists(destination) || File.Exists(destination)) throw new InvalidOperationException("Output already exists; use a new candidate directory");
                    string staging = destination + ".staging-" + Guid.NewGuid().ToString("N");
                    Directory.CreateDirectory(staging);
                    // Publish only a fully validated candidate. Failed staging is left for diagnostics.
                    foreach (var kv in output)
                    {
                        string path = Path.Combine(staging, kv.Key);
                        Directory.CreateDirectory(Path.GetDirectoryName(path)!);
                        File.WriteAllText(path, kv.Value, new UTF8Encoding(false));
                    }
                    foreach (string path in configuration.Keys)
                    {
                        string target = Path.Combine(staging, path);
                        Directory.CreateDirectory(Path.GetDirectoryName(target)!);
                        File.Copy(Path.Combine(root, path), target, true);
                    }
                    File.WriteAllText(Path.Combine(staging, "adaptation-manifest.json"), serialized, new UTF8Encoding(false));
                    Execute(staging, "dotnet", ["build", "src/Nolt/Nolt.csproj", .. properties]);
                    Directory.Move(staging, destination);
                }
            }
            Console.WriteLine($"{args[0]}: {profile}, {sources.Count} sources, {matches} reference-containing returns, {changed} changes; compilation and idempotence passed.");
            return 0;
        }
        catch (Exception error) { Console.Error.WriteLine(error.Message); return 1; }
    }

    internal static void RequireValid(CSharpCompilation compilation)
    {
        var errors = compilation.GetDiagnostics().Where(d => d.Severity == DiagnosticSeverity.Error).Take(20).ToArray();
        if (errors.Length > 0) throw new InvalidOperationException(string.Join("\n", errors.Select(d => d.ToString())));
    }

    static void ValidateProfile(CSharpCompilation compilation, string profile)
    {
        var job = compilation.GetTypeByMetadataName("Nolt.JobSystem+Job") ?? throw new InvalidOperationException("Job symbol missing");
        if (profile != "Managed") return;
        if (job.GetMembers().Any(m => m.Name is "mReferenceCount" or "mFreeListObjectIndex") || job.AllInterfaces.Any(i => i.Name == "IFreeListObjectIndex"))
            throw new InvalidOperationException("Managed Job still contains native lifetime storage");
        foreach (var tree in compilation.SyntaxTrees)
        {
            var semantic = compilation.GetSemanticModel(tree);
            foreach (var invocation in tree.GetRoot().DescendantNodes().OfType<InvocationExpressionSyntax>())
            {
                if (semantic.GetSymbolInfo(invocation).Symbol is IMethodSymbol method && SymbolEqualityComparer.Default.Equals(method.ContainingType, job) && method.Name is "AddRef" or "Release")
                    throw new InvalidOperationException($"Managed profile calls job lifetime bookkeeping: {invocation.GetLocation()}");
            }
        }
    }

    static string Hash(byte[] bytes) => Convert.ToHexStringLower(SHA256.HashData(bytes));

    static string Execute(string directory, string executable, string[] arguments)
    {
        var start = new ProcessStartInfo(executable) { WorkingDirectory = directory, RedirectStandardOutput = true, RedirectStandardError = true };
        foreach (string argument in arguments) start.ArgumentList.Add(argument);
        using var process = Process.Start(start)!;
        var stdout = process.StandardOutput.ReadToEndAsync();
        var stderr = process.StandardError.ReadToEndAsync();
        process.WaitForExit();
        string result = stdout.GetAwaiter().GetResult();
        if (process.ExitCode != 0) throw new InvalidOperationException($"{executable} {string.Join(' ', arguments)} failed:\n{result}\n{stderr.GetAwaiter().GetResult()}");
        return result;
    }
}

internal sealed class ClearReferencesRule(SemanticModel semantic) : CSharpSyntaxRewriter
{
    public int Matches { get; private set; }
    public int Changes { get; private set; }

    public override SyntaxNode? VisitInvocationExpression(InvocationExpressionSyntax node)
    {
        if (semantic.GetSymbolInfo(node).Symbol is not IMethodSymbol method || method.Name != "Return" || method.Parameters.Length != 2 || method.ContainingType.OriginalDefinition.ToDisplayString() != "System.Buffers.ArrayPool<T>")
            return base.VisitInvocationExpression(node);
        var argument = node.ArgumentList.Arguments.FirstOrDefault(a => a.NameColon?.Name.Identifier.ValueText == "clearArray")
            ?? (node.ArgumentList.Arguments.Count == 2 && node.ArgumentList.Arguments[1].NameColon == null ? node.ArgumentList.Arguments[1] : null);
        if (argument?.Expression is InvocationExpressionSyntax policy && semantic.GetSymbolInfo(policy).Symbol is IMethodSymbol policyMethod
            && policyMethod.ContainingType.ToDisplayString() == "System.Runtime.CompilerServices.RuntimeHelpers"
            && policyMethod.Name == "IsReferenceOrContainsReferences" && policyMethod.TypeArguments.Length == 1
            && SymbolEqualityComparer.Default.Equals(policyMethod.TypeArguments[0], method.ContainingType.TypeArguments[0])) return node;
        if (argument?.Expression.IsKind(SyntaxKind.TrueLiteralExpression) == true) { Matches++; return node; }
        if (!ContainsReferences(method.ContainingType.TypeArguments[0], new HashSet<ITypeSymbol>(SymbolEqualityComparer.Default))) return node;
        Matches++;
        if (argument != null)
        {
            if (argument.Expression.IsKind(SyntaxKind.TrueLiteralExpression)) return node;
            // Never erase evaluation/side effects or infer arbitrary ownership policies.
            if (!argument.Expression.IsKind(SyntaxKind.FalseLiteralExpression))
                throw new InvalidOperationException($"{Adapter.Rule}: unsupported clearArray expression at {node.GetLocation()}");
            Changes++;
            return node.ReplaceNode(argument.Expression, SyntaxFactory.LiteralExpression(SyntaxKind.TrueLiteralExpression).WithTriviaFrom(argument.Expression));
        }
        Changes++;
        return node.WithArgumentList(node.ArgumentList.AddArguments(SyntaxFactory.Argument(SyntaxFactory.LiteralExpression(SyntaxKind.TrueLiteralExpression)).WithNameColon(SyntaxFactory.NameColon("clearArray")).WithLeadingTrivia(SyntaxFactory.Space)));
    }

    static bool ContainsReferences(ITypeSymbol type, HashSet<ITypeSymbol> seen)
    {
        if (type.IsReferenceType) return true;
        if (type.IsUnmanagedType || type is IPointerTypeSymbol) return false;
        if (type is ITypeParameterSymbol) throw new InvalidOperationException($"{Adapter.Rule}: unconstrained generic element {type} requires an explicit ownership policy");
        if (!seen.Add(type)) return false;
        return type.GetMembers().OfType<IFieldSymbol>().Where(f => !f.IsStatic).Any(f => ContainsReferences(f.Type, seen));
    }
}
